// Copyright Epic Games, Inc. All Rights Reserved.

#include "Level/RammsLevelPlant.h"

#include "Curb/RammsCurbLibrary.h"
#include "GameFramework/Actor.h"
#include "Ramms4BarKinematics.h"
#include "Ramms5BarKinematics.h"
#include "Ramms5BarLinkageController.h"
#include "RammsActuationBackend.h"
#include "RammsControlIds.h"
#include "RammsCurbNegotiationController.h"
#include "RammsDriveModeSelector.h"
#include "RammsDriveStance.h"
#include "RammsMotorSpec.h"
#include "RammsRobotBaseComponent.h"
#include "UObject/WeakObjectPtr.h"

/**
 * The plant of the Gen2 kind of robot (RammsLevelPlant.h): corner wheels on
 * crank-driven 4-bars, centre wheels on 5-bars. Every length and limit is read
 * from the sibling curb controller's legs and from the motor registry; there
 * is no number of any robot in this file.
 *
 * A leg's height is its wheel centre's z in the chassis frame, by the leg's
 * own kinematics: a 4-bar's from its crank angle, a 5-bar's from its two hip
 * angles. "Baseline" heights come from the motors' baseline commands
 * (URammsRobotBaseComponent::GetMotorCommand), "measured" ones from the joints.
 * An offset of dz on a leg becomes, on its motors, the difference between the
 * angles that put the wheel at (baseline height + dz) and at the baseline
 * height, both solved the same way, so that dz = 0 is exactly no offset.
 *
 * WHO STANDS. The lowest wheels in the chassis' own frame are the ground only
 * in a stance that stands level. A robot on its centre and rear wheels whose
 * centre linkage is jogged up or down still stands on those four (its weight
 * is between them): it pitches, and the wheels it stands on are then
 * centimetres apart in the chassis' frame. So each tick the flat ground the
 * baselines would rest on is worked out from the robot's centre of mass and
 * given with the legs (FLegReach::stance_ground_z, rammp::level::stance_ground); in
 * a level stance that is the lowest wheel bottoms, as before. The centre of
 * mass is the curb controller's model of it WHERE THE ROBOT STANDS
 * (rammp::curb::RobotModel::center_of_mass_at): Tuning.CenterOfMass is the robot
 * with every leg and the seat at their zero poses, and the mass that moves
 * with the legs and with the seat (the rider on it) is carried from there to
 * where the legs' baselines and the seat's commands have them. That is not a
 * detail: a seat that rides well aft of its zero pose takes the weight from
 * ahead of the centre wheels to behind them, and with it the wheels the robot
 * stands on from the front and centre pairs to the centre and rear ones.
 *
 * THE SEAT. Where the curb controller describes a seat with a tilt motor (a
 * position motor of the registry), that motor is levelled too: the law's seat
 * trim goes on it as an offset over the seat's own tilt command, which the
 * seat's controller, a drive stance and a crossing go on writing. The trim is
 * a platform pitch; the tilt motor's angle for it is the difference between
 * the angles that hold the platform at the rider's own pitch with and without
 * the trim (rammp::curb::seat_tilt_for), both at the same link angle, so that no
 * trim is exactly no offset. (The link is taken as commanded for both: what
 * the seat's loaded linkage sags by is the seat controller's to make up, as
 * it does, and not something to step the seat by when the switch is thrown.)
 * A fold of the legs leaves the trim on the seat: whoever takes the legs has
 * not thereby taken the seat. The trim goes into the tilt's own command when
 * something takes the seat itself (FoldSeatTrim: a crossing about to hold the
 * rider's pitch with commands of its own), and how much of it is in that
 * command still is kept for that taker (FoldedSeatTrimDeg). One that then
 * never wrote the tilt after all leaves it there, and a hand-back takes it
 * back out (UnfoldSeatTrim).
 */
DEFINE_LOG_CATEGORY_STATIC(LogRammsLevelPlant, Log, All);

namespace RammsLevel
{
	namespace
	{
		/** A 5-bar's reach is found by walking its endpoint up and down in
		 *  steps of this (cm), this far at most. */
		constexpr double FiveBarScanStepCm = 0.25;
		constexpr double FiveBarScanMaxCm = 60.0;
		/** The reach is found again once the baseline has moved this far (cm)
		 *  fore or aft from where it was last found. */
		constexpr double FiveBarRescanCm = 0.05;
		/** How far either side of the baseline a leg's rate is measured over
		 *  (rad for a crank, cm for a 5-bar). */
		constexpr float	 CrankProbeRad = 0.01f;
		constexpr double FiveBarProbeCm = 0.5;
		/** The log says where the centre of mass is again once it has moved
		 *  this far (cm). */
		constexpr double CentreLogCm = 8.0;

		bool SameBits(float A, float B)
		{
			return FMemory::Memcmp(&A, &B, sizeof(float)) == 0;
		}

		/** One levelled motor, and what is remembered of its baseline. */
		struct FPlantMotor
		{
			FName Id;
			/** Its ControlRange where its registry row sets one (X < Y). */
			FVector2D Range = FVector2D::ZeroVector;
			/** How fast its row lets it turn (rad/s); 0: no limit. */
			double MaxVelocity = 0.0;
			/** Its baseline at the last MeasureLegs and at the one before, and
			 *  whether it had one. */
			float NowBaseline = 0.0f;
			float PrevBaseline = 0.0f;
			bool  bNow = false;
			bool  bPrev = false;
			/** A fold: the baseline before it and the one it left. */
			float PreFoldBaseline = 0.0f;
			float FoldedBaseline = 0.0f;
			bool  bFolded = false;
			/** The offset this plant last left on it, as the base read it
			 *  back: what OffsetsLost compares with. */
			float LeftOffset = 0.0f;
		};

		struct FPlantLeg
		{
			/** Which of the curb controller's legs it is. */
			int32 CurbIndex = INDEX_NONE;
			bool  bFourBar = true;
			/** Its motors (indices into the plant's motors): a crank, or hips
			 *  A and B. */
			int32 Motors[2] = { INDEX_NONE, INDEX_NONE };
			int32 NumMotors = 0;
			/** A 5-bar leg's controller. */
			TWeakObjectPtr<URamms5BarLinkageController> FiveBar;
			/** A 4-bar's travel (cm), found once. */
			FVector2D HeightRange = FVector2D::ZeroVector;

			// ---- as the last MeasureLegs found it ----
			/** Every motor of it has a baseline: an offset can be worked out. */
			bool bHasBaseline = false;
			/** ApplyOffsets has put the law's offset on it since it last had
			 *  no baseline. */
			bool bOffsetOn = false;
			/** The baseline height, and for a 5-bar the baseline endpoint in
			 *  the linkage's own frame. */
			double	  BaseZ = 0.0;
			FVector2D BaseEndpoint = FVector2D::ZeroVector;
			double	  MinZ = 0.0;
			double	  MaxZ = 0.0;
			/** A 5-bar's reach as last scanned, and where (its own frame's x). */
			bool	  bScanned = false;
			double	  ScannedAtX = 0.0;
			FVector2D ScannedRange = FVector2D::ZeroVector;
		};

		class FLegPlant final : public IPlant
		{
		public:
			FLegPlant(URammsRobotBaseComponent& InBase, const URammsCurbNegotiationController& InCurb, const UObject* InLayer)
				: Base(&InBase)
				, Curb(&InCurb)
				, Layer(InLayer)
			{
			}

			virtual bool   Resolve(FString& OutWhy) override;
			virtual void   LevelledMotorIds(TArray<FName>& OutIds) const override;
			virtual bool   HasSeat() const override;
			virtual FName  SeatMotorId() const override;
			virtual bool   SeatTrimRange(double& OutOwnDeg, double& OutLowDeg, double& OutHighDeg) override;
			virtual void   ApplySeatTrim(double TrimDeg) override;
			virtual double FoldedSeatTrimDeg() const override;
			virtual double SeatTrimOnDeg() const override;
			virtual bool   UnfoldSeatTrim() override;
			virtual bool   MeasureLegs(FPlantLegs& OutLegs) override;
			virtual void   RestLegsAt(TConstArrayView<double> Z, TArrayView<FLegReach> InOutLegs) const override;
			virtual bool   StanceCentre(FVector2D& OutXY) const override;
			virtual void   ClearancePoints(const FTuning& Tuning, FPlantPoints& OutPoints) const override;
			virtual void   ApplyOffsets(TConstArrayView<double> Dz) override;
			virtual bool   OffsetsLost() override;
			virtual void   ZeroOffsets() override;
			virtual void   ZeroLegOffsets() override;
			virtual void   Fold() override;
			virtual void   FoldSeatTrim() override;
			virtual bool   Unfold() override;
			virtual void   ForgetFold() override;
			virtual bool   StanceHeights(const FRammsDriveStance& Stance, FLegValues& OutZ) const override;
			virtual bool   FoldedHeights(FLegValues& OutZ) const override;
			virtual bool   RebaseLegs(TConstArrayView<double> BaseZ, FLegValues& OutDz) override;
			virtual void   FoldOrZero(int32& OutFolded, int32& OutZeroed) override;
			virtual void   SyncBaselineHolders() override;

		private:
			int32 AddMotor(FName Id, FString& OutWhy);
			void  ZeroMotorOffsets(bool bSeatToo);
			bool  WithinRange(const FPlantMotor& Motor, double Angle) const;
			/** A 5-bar's hips for an endpoint (its own frame), within their
			 *  motors' ranges. */
			bool	  SolveHips(const FPlantLeg& Leg, const FRamms5BarLinkageSpec& Spec, const FVector2D& Endpoint, FVector2D& OutHips) const;
			FVector2D ScanFiveBar(const FPlantLeg& Leg, const FRamms5BarLinkageSpec& Spec, const FVector2D& Endpoint) const;
			/** Note every motor's offset as it now stands (after this plant
			 *  changed them), for OffsetsLost. */
			void RememberOffsets();
			/** A leg's wheel-centre height (cm) with its motors at Angles (a
			 *  crank in X; hips A and B). False when its linkage does not close
			 *  there. */
			bool HeightAt(const FPlantLeg& Leg, const FVector2D& Angles, double& OutZ) const;

			TWeakObjectPtr<URammsRobotBaseComponent>			  Base;
			TWeakObjectPtr<const URammsCurbNegotiationController> Curb;
			TWeakObjectPtr<const UObject>						  Layer;
			TArray<FPlantMotor>									  Motors;
			TArray<FPlantLeg>									  Legs;
			/** The robot's centre of mass on the chassis as the last MeasureLegs took it (cm). */
			FVector2D CentreOfMassXY = FVector2D::ZeroVector;
			/** What the centre of mass is reckoned from (Resolve): the curb
			 *  controller's centre of mass at the zero poses, the robot's mass,
			 *  each leg's moving mass and zero pose, the seat's lumps. No 4-bar
			 *  tables: only RobotModel::center_of_mass_at is asked of it. */
			rammp::curb::RobotModel MassModel;
			/** Where the centre of mass was when the log last said it. */
			FVector2D CentreLoggedXY = FVector2D::ZeroVector;
			bool	  bCentreLogged = false;
			/** The centre of mass with the legs' wheels at WheelXZ (chassis x-z,
			 *  cm, in the legs' order) and the seat as it is commanded. */
			FVector2D CentreOfMassAt(TConstArrayView<FVector2D> WheelXZ) const;
			bool	  bFoldRemembered = false;

			// ---- the seat ----
			/** The seat's tilt motor among Motors; INDEX_NONE: no seat. */
			int32 SeatMotor = INDEX_NONE;
			/** The link angle the platform is level at (the seat's zero pose). */
			double SeatLinkAngle0 = 0.0;
			/** As the last SeatTrimRange found it: the link angle at the seat's
			 *  commands and the rider's own pitch (rad), and that it can take a
			 *  trim. */
			double SeatLinkAngle = 0.0;
			double SeatOwnRad = 0.0;
			bool   bSeatReady = false;
			/** The trim folds have put into the tilt's own command (rad of
			 *  platform pitch), and that command as the last fold left it: the
			 *  trim is in it for as long as it is still that. */
			double SeatFoldedRad = 0.0;
			float  SeatFoldedCommand = 0.0f;
			bool   bSeatFolded = false;
			/** The tilt motor's sense as a platform pitch: +1 or -1. */
			double SeatSign() const;
			/** The trim that is in the seat tilt's command now (rad): what folds
			 *  put there, for as long as nothing has commanded the tilt since. */
			double SeatFoldedNowRad() const;
			/** Note what a fold put into the seat tilt's command: the offset it
			 *  carried before (OffsetBefore), on top of what was in the command
			 *  already (InCommandRad). */
			void NoteSeatFold(double InCommandRad, float OffsetBefore);
		};

		int32 FLegPlant::AddMotor(FName Id, FString& OutWhy)
		{
			FRammsMotorSpec Spec;
			if (Id.IsNone() || !Base->GetMotorSpec(Id, Spec))
			{
				OutWhy = FString::Printf(TEXT("the leg motor '%s' is not in the robot's motor table"), *Id.ToString());
				return INDEX_NONE;
			}
			if (Spec.Type != ERammsActuatorType::Position)
			{
				OutWhy = FString::Printf(TEXT("the leg motor '%s' is not a position motor"), *Id.ToString());
				return INDEX_NONE;
			}
			FPlantMotor& Motor = Motors.AddDefaulted_GetRef();
			Motor.Id = Id;
			Motor.Range = Spec.ControlRange;
			Motor.MaxVelocity = FMath::Max(0.0f, Spec.MaxVelocity);
			return Motors.Num() - 1;
		}

		bool FLegPlant::Resolve(FString& OutWhy)
		{
			Motors.Reset();
			Legs.Reset();
			bFoldRemembered = false;
			const URammsCurbNegotiationController* CurbPtr = Curb.Get();
			if (!Base.IsValid() || !CurbPtr)
			{
				OutWhy = TEXT("no robot description");
				return false;
			}
			if (CurbPtr->Legs.IsEmpty())
			{
				OutWhy = TEXT("the robot's description names no legs");
				return false;
			}
			if (CurbPtr->Legs.Num() > rammp::level::kMaxLegs)
			{
				OutWhy = FString::Printf(TEXT("the robot has %d legs, more than the %d levelling is made for"), CurbPtr->Legs.Num(), rammp::level::kMaxLegs);
				return false;
			}
			const AActor* Owner = CurbPtr->GetOwner();
			for (int32 Index = 0; Index < CurbPtr->Legs.Num(); ++Index)
			{
				const FRammsCurbLeg& CurbLeg = CurbPtr->Legs[Index];
				FPlantLeg			 Leg;
				Leg.CurbIndex = Index;
				Leg.bFourBar = CurbLeg.Kind == ERammsCurbLegKind::FourBar;
				if (Leg.bFourBar)
				{
					Leg.Motors[0] = AddMotor(CurbLeg.FourBar.CrankMotor, OutWhy);
					Leg.NumMotors = 1;
					if (Leg.Motors[0] == INDEX_NONE)
					{
						return false;
					}
					Leg.HeightRange = URamms4BarKinematics::GetHeightRange(CurbLeg.FourBar);
					if (!(Leg.HeightRange.X < Leg.HeightRange.Y))
					{
						OutWhy = FString::Printf(TEXT("the leg '%s' has no travel"), *CurbLeg.Name.ToString());
						return false;
					}
				}
				else
				{
					URamms5BarLinkageController* Found = nullptr;
					if (Owner)
					{
						for (UActorComponent* Component : Owner->GetComponents())
						{
							URamms5BarLinkageController* FiveBar = Cast<URamms5BarLinkageController>(Component);
							if (FiveBar && FiveBar->GetFName() == CurbLeg.FiveBarComponent)
							{
								Found = FiveBar;
								break;
							}
						}
					}
					if (!Found)
					{
						OutWhy = FString::Printf(TEXT("the leg '%s' names a linkage, '%s', that is not on the robot"), *CurbLeg.Name.ToString(),
							*CurbLeg.FiveBarComponent.ToString());
						return false;
					}
					Leg.FiveBar = Found;
					const FRamms5BarLinkageSpec& Spec = Found->GetResolvedLinkage();
					Leg.Motors[0] = AddMotor(Spec.ProximalMotorA, OutWhy);
					Leg.Motors[1] = Leg.Motors[0] != INDEX_NONE ? AddMotor(Spec.ProximalMotorB, OutWhy) : INDEX_NONE;
					Leg.NumMotors = 2;
					if (Leg.Motors[0] == INDEX_NONE || Leg.Motors[1] == INDEX_NONE)
					{
						return false;
					}
				}
				Legs.Add(Leg);
			}
			// What the centre of mass is reckoned from. A leg or a seat with no
			// zero pose to reckon its mass from, or masses that do not add up,
			// leave that mass where the tuning's centre of mass has it.
			MassModel = rammp::curb::RobotModel();
			bCentreLogged = false;
			MassModel.center_of_mass = rammp::curb::tuned_center_of_mass(RammsCurb::ToLib(CurbPtr->Tuning));
			MassModel.mass_kg = FMath::IsFinite(CurbPtr->Tuning.RobotMassKg) ? FMath::Max(0.0, static_cast<double>(CurbPtr->Tuning.RobotMassKg)) : 0.0;
			double MovingKg = 0.0;
			for (const FPlantLeg& Leg : Legs)
			{
				const FRammsCurbLeg&  CurbLeg = CurbPtr->Legs[Leg.CurbIndex];
				rammp::curb::ModelLeg& ModelLeg = MassModel.legs.emplace_back();
				bool				  bZero = false;
				if (Leg.bFourBar)
				{
					ModelLeg.zero_pose = RammsCurb::ToLib(URamms4BarKinematics::ComputeWheelCenter(CurbLeg.FourBar, 0.0f, bZero));
				}
				else if (const URamms5BarLinkageController* FiveBar = Leg.FiveBar.Get())
				{
					FVector2D ZeroPose = FVector2D::ZeroVector;
					bZero = RammsCurb::FiveBarZeroPose(*FiveBar, ZeroPose);
					ModelLeg.zero_pose = RammsCurb::ToLib(ZeroPose);
				}
				ModelLeg.moving_mass_kg = bZero && FMath::IsFinite(CurbLeg.MovingMassKg) ? FMath::Max(0.0, static_cast<double>(CurbLeg.MovingMassKg)) : 0.0;
				MovingKg += ModelLeg.moving_mass_kg;
			}
			if (CurbPtr->Seat.IsSet())
			{
				const rammp::curb::SeatPose Zero = rammp::curb::seat_forward(RammsCurb::ToLib(CurbPtr->Seat), rammp::Vec2d{});
				const double			   Mechanism = CurbPtr->Seat.MechanismMassKg;
				const double			   Payload = CurbPtr->Seat.PayloadMassKg;
				if (Zero.valid && FMath::IsFinite(Mechanism) && FMath::IsFinite(Payload) && Mechanism >= 0.0 && Payload >= 0.0)
				{
					MassModel.seat.has = true;
					MassModel.seat.zero_pivot = Zero.pivot;
					MassModel.seat.mechanism_mass_kg = Mechanism;
					MassModel.seat.payload_mass_kg = Payload;
					MassModel.seat.payload_offset = RammsCurb::ToLib(FVector2D(CurbPtr->Seat.PayloadOffsetCm));
					MovingKg += Mechanism + Payload;
				}
			}
			if (!(MovingKg < MassModel.mass_kg))
			{
				MassModel.mass_kg = 0.0; // the centre of mass stays where the tuning has it
			}
			// The seat's tilt, where the robot has one that an offset can go
			// on. One that cannot be levelled is no reason not to level the
			// legs: the robot then simply has no seat trim.
			SeatMotor = INDEX_NONE;
			bSeatReady = false;
			bSeatFolded = false;
			if (CurbPtr->Seat.IsSet() && !CurbPtr->Seat.TiltMotor.IsNone())
			{
				FString					   SeatWhy;
				const rammp::curb::SeatPose Zero = rammp::curb::seat_forward(RammsCurb::ToLib(CurbPtr->Seat), rammp::Vec2d{});
				if (Zero.valid)
				{
					SeatMotor = AddMotor(CurbPtr->Seat.TiltMotor, SeatWhy);
					SeatLinkAngle0 = Zero.link_angle;
				}
			}
			return true;
		}

		void FLegPlant::LevelledMotorIds(TArray<FName>& OutIds) const
		{
			for (const FPlantMotor& Motor : Motors)
			{
				OutIds.AddUnique(Motor.Id);
			}
		}

		bool FLegPlant::HasSeat() const
		{
			return SeatMotor != INDEX_NONE && Curb.IsValid();
		}

		FName FLegPlant::SeatMotorId() const
		{
			return Motors.IsValidIndex(SeatMotor) ? Motors[SeatMotor].Id : FName();
		}

		double FLegPlant::SeatSign() const
		{
			const URammsCurbNegotiationController* CurbPtr = Curb.Get();
			return CurbPtr && CurbPtr->Seat.TiltAngleSign < 0.0f ? -1.0 : 1.0;
		}

		bool FLegPlant::SeatTrimRange(double& OutOwnDeg, double& OutLowDeg, double& OutHighDeg)
		{
			OutOwnDeg = OutLowDeg = OutHighDeg = 0.0;
			bSeatReady = false;
			URammsRobotBaseComponent*			   BasePtr = Base.Get();
			const URammsCurbNegotiationController* CurbPtr = Curb.Get();
			const UObject*						   LayerPtr = Layer.Get();
			if (!BasePtr || !CurbPtr || !Motors.IsValidIndex(SeatMotor))
			{
				return false;
			}
			const FRammsCurbSeat& Seat = CurbPtr->Seat;
			const FPlantMotor&	  Tilt = Motors[SeatMotor];
			// The link as the seat's 5-bar is commanded (where nothing has
			// commanded it, as it stands).
			const auto Commanded = [BasePtr](FName Motor) {
				float Value = 0.0f;
				return static_cast<double>(BasePtr->GetMotorCommand(Motor, Value) ? Value : BasePtr->GetMotorValue(Motor));
			};
			const rammp::curb::SeatPose Pose = rammp::curb::seat_forward(RammsCurb::GeometryToLib(Seat), rammp::Vec2d(Commanded(Seat.Linkage.ProximalMotorA), Commanded(Seat.Linkage.ProximalMotorB)));
			if (!Tilt.bNow || !Pose.valid)
			{
				// Nothing commands the tilt (an offset left waiting would be
				// added to whatever next does), or the linkage does not close.
				if (LayerPtr && BasePtr->GetMotorCommandOffset(Tilt.Id) != 0.0f)
				{
					BasePtr->SetMotorCommandOffset(Tilt.Id, 0.0f, LayerPtr);
					RememberOffsets();
				}
				return false;
			}
			SeatLinkAngle = Pose.link_angle;
			SeatOwnRad = rammp::curb::seat_platform_pitch(RammsCurb::GeometryToLib(Seat), SeatLinkAngle, SeatLinkAngle0, Tilt.NowBaseline);
			// The platform's own range about the chassis ...
			const double MaxRad = FMath::DegreesToRadians(FMath::Max(0.0, static_cast<double>(Seat.MaxPitchDeg)));
			double		 LowRad = -MaxRad - SeatOwnRad;
			double		 HighRad = MaxRad - SeatOwnRad;
			// ... and its motor's, where its row sets one.
			if (Tilt.Range.X < Tilt.Range.Y)
			{
				const double Sign = SeatSign();
				const double ToLow = (Tilt.Range.X - Tilt.NowBaseline) * Sign;
				const double ToHigh = (Tilt.Range.Y - Tilt.NowBaseline) * Sign;
				LowRad = FMath::Max(LowRad, FMath::Min(ToLow, ToHigh));
				HighRad = FMath::Min(HighRad, FMath::Max(ToLow, ToHigh));
			}
			OutOwnDeg = FMath::RadiansToDegrees(SeatOwnRad);
			OutLowDeg = FMath::RadiansToDegrees(FMath::Min(0.0, LowRad));
			OutHighDeg = FMath::RadiansToDegrees(FMath::Max(0.0, HighRad));
			bSeatReady = true;
			return true;
		}

		void FLegPlant::ApplySeatTrim(double TrimDeg)
		{
			URammsRobotBaseComponent*			   BasePtr = Base.Get();
			const URammsCurbNegotiationController* CurbPtr = Curb.Get();
			const UObject*						   LayerPtr = Layer.Get();
			if (!BasePtr || !CurbPtr || !LayerPtr || !Motors.IsValidIndex(SeatMotor) || !bSeatReady || !FMath::IsFinite(TrimDeg))
			{
				return;
			}
			// Both solved the same way, at the same link angle: no trim asked
			// is exactly no offset given.
			const FRammsCurbSeat& Seat = CurbPtr->Seat;
			const double		  With = rammp::curb::seat_tilt_for(RammsCurb::GeometryToLib(Seat), SeatLinkAngle, SeatLinkAngle0, SeatOwnRad + FMath::DegreesToRadians(TrimDeg));
			const double		  Without = rammp::curb::seat_tilt_for(RammsCurb::GeometryToLib(Seat), SeatLinkAngle, SeatLinkAngle0, SeatOwnRad);
			BasePtr->SetMotorCommandOffset(Motors[SeatMotor].Id, static_cast<float>(With - Without), LayerPtr);
			RememberOffsets();
		}

		void FLegPlant::NoteSeatFold(double InCommandRad, float OffsetBefore)
		{
			const URammsRobotBaseComponent* BasePtr = Base.Get();
			if (!BasePtr || !Motors.IsValidIndex(SeatMotor))
			{
				return;
			}
			// (A fold on top of one whose trim is in the command still adds to it.)
			SeatFoldedRad = InCommandRad + static_cast<double>(OffsetBefore) * SeatSign();
			bSeatFolded = BasePtr->GetMotorCommand(Motors[SeatMotor].Id, SeatFoldedCommand);
		}

		double FLegPlant::SeatFoldedNowRad() const
		{
			const URammsRobotBaseComponent* BasePtr = Base.Get();
			float							Command = 0.0f;
			// In the command for as long as the command is, to the bit, the one
			// the fold left: anything that has commanded the tilt since (a
			// crossing, the seat's own controls, a stance) has written its own.
			if (!bSeatFolded || !BasePtr || !Motors.IsValidIndex(SeatMotor) || !BasePtr->GetMotorCommand(Motors[SeatMotor].Id, Command) || !SameBits(Command, SeatFoldedCommand))
			{
				return 0.0;
			}
			return SeatFoldedRad;
		}

		double FLegPlant::FoldedSeatTrimDeg() const
		{
			return FMath::RadiansToDegrees(SeatFoldedNowRad());
		}

		double FLegPlant::SeatTrimOnDeg() const
		{
			const URammsRobotBaseComponent* BasePtr = Base.Get();
			if (!BasePtr || !Motors.IsValidIndex(SeatMotor))
			{
				return 0.0;
			}
			// (The tilt motor's angle is the platform's pitch, one sense or the
			// other: an offset on it is that much trim, as a fold takes it.)
			return FMath::RadiansToDegrees(static_cast<double>(BasePtr->GetMotorCommandOffset(Motors[SeatMotor].Id)) * SeatSign());
		}

		bool FLegPlant::UnfoldSeatTrim()
		{
			URammsRobotBaseComponent* BasePtr = Base.Get();
			const UObject*			  LayerPtr = Layer.Get();
			const double			  InCommandRad = SeatFoldedNowRad();
			float					  Command = 0.0f;
			if (!BasePtr || !LayerPtr || InCommandRad == 0.0 || !Motors.IsValidIndex(SeatMotor) || !BasePtr->GetMotorCommand(Motors[SeatMotor].Id, Command))
			{
				return false;
			}
			// The command without the trim; what the motor is told stays, so the
			// trim is its offset again. (The base refuses when the layer is no
			// longer held: then the trim stays where it is.)
			if (!BasePtr->RebaseMotorCommand(Motors[SeatMotor].Id, static_cast<float>(static_cast<double>(Command) - InCommandRad * SeatSign()), LayerPtr))
			{
				return false;
			}
			SeatFoldedRad = 0.0;
			bSeatFolded = false;
			Motors[SeatMotor].bFolded = false;
			// The baseline the next tick compares with is this one.
			Motors[SeatMotor].bNow = BasePtr->GetMotorCommand(Motors[SeatMotor].Id, Motors[SeatMotor].NowBaseline);
			RememberOffsets();
			return true;
		}

		bool FLegPlant::WithinRange(const FPlantMotor& Motor, double Angle) const
		{
			// A row with no range (zero width) leaves the limit to the backend.
			return !(Motor.Range.X < Motor.Range.Y) || (Angle >= Motor.Range.X && Angle <= Motor.Range.Y);
		}

		bool FLegPlant::SolveHips(const FPlantLeg& Leg, const FRamms5BarLinkageSpec& Spec, const FVector2D& Endpoint, FVector2D& OutHips) const
		{
			bool			bReachable = false;
			const FVector2D Hips = URamms5BarKinematics::SolveIK(Spec, Endpoint, bReachable);
			if (!bReachable || !WithinRange(Motors[Leg.Motors[0]], Hips.X) || !WithinRange(Motors[Leg.Motors[1]], Hips.Y))
			{
				return false;
			}
			OutHips = Hips;
			return true;
		}

		FVector2D FLegPlant::ScanFiveBar(const FPlantLeg& Leg, const FRamms5BarLinkageSpec& Spec, const FVector2D& Endpoint) const
		{
			// Walk out from where the endpoint is until the linkage, or a hip's
			// range, stops it: the reach at this fore/aft position. An endpoint
			// that is itself out of reach has none.
			FVector2D Range(Endpoint.Y, Endpoint.Y);
			FVector2D Hips;
			if (!SolveHips(Leg, Spec, Endpoint, Hips))
			{
				return Range;
			}
			const int32 MaxSteps = FMath::CeilToInt32(FiveBarScanMaxCm / FiveBarScanStepCm);
			for (int32 Step = 1; Step <= MaxSteps; ++Step)
			{
				const double Z = Endpoint.Y - Step * FiveBarScanStepCm;
				if (!SolveHips(Leg, Spec, FVector2D(Endpoint.X, Z), Hips))
				{
					break;
				}
				Range.X = Z;
			}
			for (int32 Step = 1; Step <= MaxSteps; ++Step)
			{
				const double Z = Endpoint.Y + Step * FiveBarScanStepCm;
				if (!SolveHips(Leg, Spec, FVector2D(Endpoint.X, Z), Hips))
				{
					break;
				}
				Range.Y = Z;
			}
			return Range;
		}

		bool FLegPlant::MeasureLegs(FPlantLegs& OutLegs)
		{
			OutLegs.Reset();
			URammsRobotBaseComponent*			   BasePtr = Base.Get();
			const URammsCurbNegotiationController* CurbPtr = Curb.Get();
			if (!BasePtr || !CurbPtr)
			{
				return false;
			}
			// The baselines as they stand, and as they stood a tick ago: what
			// FoldOrZero tells a rewritten motor from an untouched one by.
			for (FPlantMotor& Motor : Motors)
			{
				Motor.PrevBaseline = Motor.NowBaseline;
				Motor.bPrev = Motor.bNow;
				Motor.bNow = BasePtr->GetMotorCommand(Motor.Id, Motor.NowBaseline);
			}
			const double						   LegSpeed = FMath::Max(0.0f, CurbPtr->Tuning.LegSpeed);
			bool								   bAll = true;
			TArray<FVector2D, TInlineAllocator<8>> WheelXZ;
			for (FPlantLeg& Leg : Legs)
			{
				if (!CurbPtr->Legs.IsValidIndex(Leg.CurbIndex))
				{
					return false;
				}
				const FRammsCurbLeg& CurbLeg = CurbPtr->Legs[Leg.CurbIndex];
				FLegReach			 Reach;
				Reach.radius_cm = CurbLeg.WheelRadiusCm;
				// The fastest the leg's height may be asked to move: what the
				// curb's own leg moves are made at, and what the motors' rows
				// let their joints turn at, whichever is less.
				double RateCmS = LegSpeed;
				auto   LimitRate = [&RateCmS](double Limit) {
					  if (Limit > 0.0)
					  {
						  RateCmS = RateCmS > 0.0 ? FMath::Min(RateCmS, Limit) : Limit;
					  }
				};
				if (Leg.bFourBar)
				{
					const FRamms4BarLegSpec& Spec = CurbLeg.FourBar;
					const FPlantMotor&		 Crank = Motors[Leg.Motors[0]];
					const float				 Lo = FMath::Min(Spec.CrankRange.X, Spec.CrankRange.Y);
					const float				 Hi = FMath::Max(Spec.CrankRange.X, Spec.CrankRange.Y);
					const float				 Read = BasePtr->GetMotorValue(Crank.Id);
					if (!FMath::IsFinite(Read))
					{
						bAll = false; // (clamped, no number is the end of the travel)
						continue;
					}
					const float Joint = FMath::Clamp(Read, Lo, Hi);
					Leg.bHasBaseline = Crank.bNow;
					// A crank nothing has commanded stands where its joint is.
					const float		BaseCrank = Crank.bNow ? FMath::Clamp(Crank.NowBaseline, Lo, Hi) : Joint;
					bool			bBase = false, bJoint = false;
					const FVector2D BaseCentre = URamms4BarKinematics::ComputeWheelCenter(Spec, BaseCrank, bBase);
					const FVector2D JointCentre = URamms4BarKinematics::ComputeWheelCenter(Spec, Joint, bJoint);
					if (!bBase || !bJoint)
					{
						bAll = false;
						continue;
					}
					Leg.BaseZ = BaseCentre.Y;
					Leg.MinZ = FMath::Min(Leg.HeightRange.X, Leg.BaseZ);
					Leg.MaxZ = FMath::Max(Leg.HeightRange.Y, Leg.BaseZ);
					Reach.xy = rammp::Vec2(BaseCentre.X, CurbLeg.Wheel.Position.Y);
					WheelXZ.Add(BaseCentre);
					Reach.base_z = Leg.BaseZ;
					Reach.measured_z = JointCentre.Y;
					const double CrankRate = Crank.MaxVelocity > 0.0 ? Crank.MaxVelocity : static_cast<double>(CurbLeg.MaxCrankRateRadS);
					if (CrankRate > 0.0)
					{
						// How far the wheel rises per radian of crank, here.
						const float		A = FMath::Clamp(BaseCrank - CrankProbeRad, Lo, Hi);
						const float		B = FMath::Clamp(BaseCrank + CrankProbeRad, Lo, Hi);
						bool			bA = false, bB = false;
						const FVector2D CentreA = URamms4BarKinematics::ComputeWheelCenter(Spec, A, bA);
						const FVector2D CentreB = URamms4BarKinematics::ComputeWheelCenter(Spec, B, bB);
						if (bA && bB && B > A)
						{
							LimitRate(CrankRate * FMath::Abs(CentreB.Y - CentreA.Y) / static_cast<double>(B - A));
						}
					}
				}
				else
				{
					URamms5BarLinkageController* FiveBar = Leg.FiveBar.Get();
					if (!FiveBar)
					{
						return false;
					}
					const FRamms5BarLinkageSpec& Spec = FiveBar->GetResolvedLinkage();
					const double				 Hand = Spec.TranslationSign < 0.0f ? -1.0 : 1.0;
					const FPlantMotor&			 HipA = Motors[Leg.Motors[0]];
					const FPlantMotor&			 HipB = Motors[Leg.Motors[1]];
					bool						 bJoint = false;
					// The controller's endpoints are in the robot's frame.
					const FVector2D JointRobot = FiveBar->GetCurrentEndpointChecked(bJoint);
					const FVector2D JointEndpoint(JointRobot.X * Hand, JointRobot.Y);
					Leg.bHasBaseline = HipA.bNow && HipB.bNow;
					bool	  bBase = bJoint;
					FVector2D BaseEndpoint = JointEndpoint;
					if (Leg.bHasBaseline)
					{
						BaseEndpoint = URamms5BarKinematics::ComputeEndpoint(Spec, FVector2D(HipA.NowBaseline, HipB.NowBaseline), bBase);
					}
					if (!bBase || !bJoint)
					{
						bAll = false;
						continue;
					}
					Leg.BaseEndpoint = BaseEndpoint;
					Leg.BaseZ = BaseEndpoint.Y;
					if (!Leg.bScanned || FMath::Abs(BaseEndpoint.X - Leg.ScannedAtX) > FiveBarRescanCm)
					{
						Leg.ScannedRange = ScanFiveBar(Leg, Spec, BaseEndpoint);
						Leg.ScannedAtX = BaseEndpoint.X;
						Leg.bScanned = true;
					}
					Leg.MinZ = FMath::Min(Leg.ScannedRange.X, Leg.BaseZ);
					Leg.MaxZ = FMath::Max(Leg.ScannedRange.Y, Leg.BaseZ);
					Reach.xy = rammp::Vec2(BaseEndpoint.X * Hand, CurbLeg.Wheel.Position.Y);
					WheelXZ.Add(FVector2D(BaseEndpoint.X * Hand, BaseEndpoint.Y));
					Reach.base_z = Leg.BaseZ;
					Reach.measured_z = JointEndpoint.Y;
					if (HipA.MaxVelocity > 0.0 || HipB.MaxVelocity > 0.0)
					{
						// How far each hip turns per cm of height, here.
						FVector2D Below, Above;
						if (SolveHips(Leg, Spec, BaseEndpoint - FVector2D(0.0, FiveBarProbeCm), Below)
							&& SolveHips(Leg, Spec, BaseEndpoint + FVector2D(0.0, FiveBarProbeCm), Above))
						{
							const FVector2D PerCm = (Above - Below) / (2.0 * FiveBarProbeCm);
							if (HipA.MaxVelocity > 0.0 && FMath::Abs(PerCm.X) > UE_DOUBLE_SMALL_NUMBER)
							{
								LimitRate(HipA.MaxVelocity / FMath::Abs(PerCm.X));
							}
							if (HipB.MaxVelocity > 0.0 && FMath::Abs(PerCm.Y) > UE_DOUBLE_SMALL_NUMBER)
							{
								LimitRate(HipB.MaxVelocity / FMath::Abs(PerCm.Y));
							}
						}
					}
				}
				Reach.min_z = Leg.MinZ;
				Reach.max_z = Leg.MaxZ;
				Reach.max_rate_cm_s = RateCmS;
				Reach.has_baseline = Leg.bHasBaseline;
				OutLegs.Add(Reach);
			}
			if (!bAll)
			{
				OutLegs.Reset();
				return false;
			}
			// What the ground bears on each leg's wheel, where the backend says
			// what the robot stands on: a wheel the stance carries that bears
			// has come down on the ground, whatever the heights above say.
			{
				TArray<FName, TInlineAllocator<8>> WheelMotors;
				for (const FPlantLeg& Leg : Legs)
				{
					WheelMotors.Add(CurbPtr->Legs[Leg.CurbIndex].Wheel.MotorId);
				}
				FRammsGroundSupport Support;
				if (!WheelMotors.Contains(FName()) && BasePtr->GetGroundSupport(WheelMotors, LegLoadWindowSeconds, Support) && Support.Wheels.Num() == OutLegs.Num())
				{
					for (int32 Index = 0; Index < OutLegs.Num(); ++Index)
					{
						const FRammsWheelGround& Wheel = Support.Wheels[Index];
						// (What the ground carries of it: GroundLoadN.)
						OutLegs[Index].load_n = GroundLoadN(Wheel);
					}
				}
			}
			// The flat ground the baselines rest on: who stands is judged from it
			// (a stance one linkage has been jogged out of does not stand level
			// in the chassis' frame, and the robot stands on those wheels still).
			// By the centre of mass where the robot stands, not at its zero poses.
			CentreOfMassXY = CentreOfMassAt(WheelXZ);
			if (!bCentreLogged || FVector2D::Distance(CentreOfMassXY, CentreLoggedXY) > CentreLogCm)
			{
				// (Once, and again when it has moved a hand's breadth: who
				// stands follows from it, so a run's log should say where it was.)
				bCentreLogged = true;
				CentreLoggedXY = CentreOfMassXY;
				UE_LOG(LogRammsLevelPlant, Log, TEXT("[Level] '%s': centre of mass where the robot stands (%+.1f, %+.1f) cm on the chassis; (%+.1f, %+.1f) at the zero poses"),
					*GetNameSafe(CurbPtr->GetOwner()), CentreOfMassXY.X, CentreOfMassXY.Y, MassModel.center_of_mass.x(), MassModel.center_of_mass.y());
			}
			rammp::level::stance_ground(ToLaw(OutLegs), {}, ToLaw(CentreOfMassXY));
			return true;
		}

		FVector2D FLegPlant::CentreOfMassAt(TConstArrayView<FVector2D> WheelXZ) const
		{
			const URammsRobotBaseComponent*		   BasePtr = Base.Get();
			const URammsCurbNegotiationController* CurbPtr = Curb.Get();
			const std::vector<rammp::Vec2d>		   Wheels = RammsCurb::ToLib(WheelXZ);
			FVector								   Centre = RammsCurb::FromLib(MassModel.center_of_mass_at(Wheels));
			if (BasePtr && CurbPtr && MassModel.seat.has)
			{
				// The seat as it is commanded (where nothing has commanded it,
				// as it stands): its own commands, under any trim of ours.
				const FRammsCurbSeat& Seat = CurbPtr->Seat;
				const auto			  Commanded = [BasePtr](FName Motor) {
					   float Value = 0.0f;
					   return static_cast<double>(BasePtr->GetMotorCommand(Motor, Value) ? Value : BasePtr->GetMotorValue(Motor));
				};
				const rammp::curb::SeatPose Zero = rammp::curb::seat_forward(RammsCurb::GeometryToLib(Seat), rammp::Vec2d{});
				const rammp::curb::SeatPose Pose = rammp::curb::seat_forward(RammsCurb::GeometryToLib(Seat), rammp::Vec2d(Commanded(Seat.Linkage.ProximalMotorA), Commanded(Seat.Linkage.ProximalMotorB)));
				if (Zero.valid && Pose.valid)
				{
					const double PitchRad = rammp::curb::seat_platform_pitch(RammsCurb::GeometryToLib(Seat), Pose.link_angle, Zero.link_angle, Seat.TiltMotor.IsNone() ? 0.0 : Commanded(Seat.TiltMotor));
					Centre = RammsCurb::FromLib(MassModel.center_of_mass_at(Wheels, Pose.pivot, PitchRad));
				}
			}
			return FMath::IsFinite(Centre.X) && FMath::IsFinite(Centre.Y) ? FVector2D(Centre.X, Centre.Y) : FVector2D(MassModel.center_of_mass.x(), MassModel.center_of_mass.y());
		}

		void FLegPlant::RestLegsAt(TConstArrayView<double> Z, TArrayView<FLegReach> InOutLegs) const
		{
			if (Z.Num() != InOutLegs.Num())
			{
				return;
			}
			FPlantLegs At;
			At.Append(InOutLegs.GetData(), InOutLegs.Num());
			for (int32 Index = 0; Index < At.Num(); ++Index)
			{
				At[Index].base_z = Z[Index];
			}
			rammp::level::stance_ground(ToLaw(At), {}, ToLaw(CentreOfMassXY));
			for (int32 Index = 0; Index < At.Num(); ++Index)
			{
				InOutLegs[Index].stance_ground_z = At[Index].stance_ground_z;
			}
		}

		bool FLegPlant::StanceCentre(FVector2D& OutXY) const
		{
			// (Where MeasureLegs last worked the legs' stance_ground_z out from.)
			OutXY = CentreOfMassXY;
			return true;
		}

		void FLegPlant::ClearancePoints(const FTuning& Tuning, FPlantPoints& OutPoints) const
		{
			OutPoints.Reset();
			const URammsCurbNegotiationController* CurbPtr = Curb.Get();
			if (!CurbPtr)
			{
				return;
			}
			// The belly plate, as the curb controller takes it: the authored
			// half extent, or, for an axis left 0, what the corner crank pivots
			// (fore and aft) and the corner wheels (across) span.
			FVector2D Half = CurbPtr->Tuning.ChassisHalfExtent;
			FVector2D Spanned = FVector2D::ZeroVector;
			for (const FRammsCurbLeg& CurbLeg : CurbPtr->Legs)
			{
				if (CurbLeg.Kind == ERammsCurbLegKind::FourBar && CurbLeg.Axle != ERammsCurbAxle::Center)
				{
					Spanned.X = FMath::Max(Spanned.X, FMath::Abs(CurbLeg.FourBar.CrankPivot.X));
					Spanned.Y = FMath::Max(Spanned.Y, FMath::Abs(CurbLeg.Wheel.Position.Y));
				}
			}
			Half.X = Half.X > 0.0 ? Half.X : Spanned.X;
			Half.Y = Half.Y > 0.0 ? Half.Y : Spanned.Y;
			if (!(Half.X > 0.0) || !(Half.Y > 0.0))
			{
				return;
			}
			for (const double SignX : { -1.0, 1.0 })
			{
				for (const double SignY : { -1.0, 1.0 })
				{
					FClearancePoint& Point = OutPoints.AddDefaulted_GetRef();
					Point.xy = rammp::Vec2(SignX * Half.X, SignY * Half.Y);
					Point.underside_z = CurbPtr->Tuning.ChassisUnderside;
					Point.min_cm = Tuning.min_belly_clearance_cm;
				}
			}
		}

		void FLegPlant::ApplyOffsets(TConstArrayView<double> Dz)
		{
			URammsRobotBaseComponent*			   BasePtr = Base.Get();
			const URammsCurbNegotiationController* CurbPtr = Curb.Get();
			const UObject*						   LayerPtr = Layer.Get();
			if (!BasePtr || !CurbPtr || !LayerPtr || Dz.Num() != Legs.Num())
			{
				return;
			}
			for (int32 Index = 0; Index < Legs.Num(); ++Index)
			{
				FPlantLeg& Leg = Legs[Index];
				// (A leg that keeps the offset it had, below, counts as carrying
				// the law's: asking again each tick would change nothing.)
				Leg.bOffsetOn = Leg.bHasBaseline;
				if (!Leg.bHasBaseline)
				{
					// Nothing commands this leg (let go for driving by hand):
					// an offset left waiting would be added to whatever next
					// commands it.
					for (int32 Motor = 0; Motor < Leg.NumMotors; ++Motor)
					{
						if (BasePtr->GetMotorCommandOffset(Motors[Leg.Motors[Motor]].Id) != 0.0f)
						{
							BasePtr->SetMotorCommandOffset(Motors[Leg.Motors[Motor]].Id, 0.0f, LayerPtr);
						}
					}
					continue;
				}
				if (!FMath::IsFinite(Dz[Index]) || !CurbPtr->Legs.IsValidIndex(Leg.CurbIndex))
				{
					continue;
				}
				const double Z = FMath::Clamp(Leg.BaseZ + Dz[Index], Leg.MinZ, Leg.MaxZ);
				if (Leg.bFourBar)
				{
					const FRamms4BarLegSpec& Spec = CurbPtr->Legs[Leg.CurbIndex].FourBar;
					// Both solved the same way, so that the solver's own error
					// cancels and no offset asked is exactly no offset given. (A
					// height at the very end of the travel solves to that end.)
					bool		bReachable = false;
					float		WheelX = 0.0f;
					const float At = URamms4BarKinematics::SolveCrankForHeight(Spec, static_cast<float>(Leg.BaseZ), bReachable, WheelX);
					const float To = URamms4BarKinematics::SolveCrankForHeight(Spec, static_cast<float>(Z), bReachable, WheelX);
					BasePtr->SetMotorCommandOffset(Motors[Leg.Motors[0]].Id, To - At, LayerPtr);
				}
				else if (const URamms5BarLinkageController* FiveBar = Leg.FiveBar.Get())
				{
					const FRamms5BarLinkageSpec& Spec = FiveBar->GetResolvedLinkage();
					FVector2D					 At, To;
					// A height the linkage cannot make counts as the leg at its
					// limit: it keeps the offset it had.
					if (SolveHips(Leg, Spec, Leg.BaseEndpoint, At) && SolveHips(Leg, Spec, FVector2D(Leg.BaseEndpoint.X, Z), To))
					{
						BasePtr->SetMotorCommandOffset(Motors[Leg.Motors[0]].Id, static_cast<float>(To.X - At.X), LayerPtr);
						BasePtr->SetMotorCommandOffset(Motors[Leg.Motors[1]].Id, static_cast<float>(To.Y - At.Y), LayerPtr);
					}
				}
			}
			RememberOffsets();
		}

		void FLegPlant::RememberOffsets()
		{
			if (const URammsRobotBaseComponent* BasePtr = Base.Get())
			{
				for (FPlantMotor& Motor : Motors)
				{
					Motor.LeftOffset = BasePtr->GetMotorCommandOffset(Motor.Id);
				}
			}
		}

		bool FLegPlant::OffsetsLost()
		{
			const URammsRobotBaseComponent* BasePtr = Base.Get();
			if (!BasePtr)
			{
				return false;
			}
			bool bLost = false;
			if (bSeatReady && Motors.IsValidIndex(SeatMotor))
			{
				bLost |= !SameBits(BasePtr->GetMotorCommandOffset(Motors[SeatMotor].Id), Motors[SeatMotor].LeftOffset);
			}
			for (FPlantLeg& Leg : Legs)
			{
				if (!Leg.bHasBaseline)
				{
					// Let go: it carries nothing now, and is owed its offset
					// when it is next commanded.
					Leg.bOffsetOn = false;
					continue;
				}
				bLost |= !Leg.bOffsetOn;
				for (int32 Motor = 0; Motor < Leg.NumMotors; ++Motor)
				{
					const FPlantMotor& Of = Motors[Leg.Motors[Motor]];
					bLost |= !SameBits(BasePtr->GetMotorCommandOffset(Of.Id), Of.LeftOffset);
				}
			}
			return bLost;
		}

		void FLegPlant::ZeroOffsets()
		{
			ZeroMotorOffsets(/*bSeatToo=*/true);
		}

		void FLegPlant::ZeroLegOffsets()
		{
			ZeroMotorOffsets(/*bSeatToo=*/false);
		}

		void FLegPlant::ZeroMotorOffsets(bool bSeatToo)
		{
			URammsRobotBaseComponent* BasePtr = Base.Get();
			const UObject*			  LayerPtr = Layer.Get();
			if (!BasePtr || !LayerPtr)
			{
				return;
			}
			for (int32 Index = 0; Index < Motors.Num(); ++Index)
			{
				// Only where one is on: a write is a push at the base's next
				// tick, and a motor already on its baseline needs none.
				if ((bSeatToo || Index != SeatMotor) && BasePtr->GetMotorCommandOffset(Motors[Index].Id) != 0.0f)
				{
					BasePtr->SetMotorCommandOffset(Motors[Index].Id, 0.0f, LayerPtr);
				}
			}
			RememberOffsets();
		}

		void FLegPlant::Fold()
		{
			URammsRobotBaseComponent* BasePtr = Base.Get();
			const UObject*			  LayerPtr = Layer.Get();
			if (!BasePtr || !LayerPtr)
			{
				return;
			}
			for (int32 Index = 0; Index < Motors.Num(); ++Index)
			{
				FPlantMotor& Motor = Motors[Index];
				Motor.bFolded = false;
				// The legs' motors: whoever takes the legs has not thereby taken
				// the seat, whose trim stays on it until something takes the
				// seat too (FoldSeatTrim) or levelling goes on from it.
				if (Index == SeatMotor)
				{
					continue;
				}
				float Baseline = 0.0f, Effective = 0.0f;
				// A motor nothing commands has no baseline to fold into (the
				// base refuses the rebase): its offset is dropped instead.
				if (BasePtr->GetMotorCommand(Motor.Id, Baseline) && BasePtr->GetMotorEffectiveCommand(Motor.Id, Effective)
					&& BasePtr->RebaseMotorCommand(Motor.Id, Effective, LayerPtr))
				{
					Motor.PreFoldBaseline = Baseline;
					Motor.bFolded = BasePtr->GetMotorCommand(Motor.Id, Motor.FoldedBaseline);
				}
				else if (BasePtr->GetMotorCommandOffset(Motor.Id) != 0.0f)
				{
					BasePtr->SetMotorCommandOffset(Motor.Id, 0.0f, LayerPtr);
				}
			}
			bFoldRemembered = true;
			RememberOffsets();
			SyncBaselineHolders();
		}

		void FLegPlant::FoldSeatTrim()
		{
			URammsRobotBaseComponent* BasePtr = Base.Get();
			const UObject*			  LayerPtr = Layer.Get();
			if (!BasePtr || !LayerPtr || !Motors.IsValidIndex(SeatMotor))
			{
				return;
			}
			const FName Id = Motors[SeatMotor].Id;
			const float Offset = BasePtr->GetMotorCommandOffset(Id);
			if (Offset == 0.0f)
			{
				return;
			}
			// (What an earlier fold left in the command is in it still: this
			// one adds to it.)
			const double InCommandRad = SeatFoldedNowRad();
			float		 Effective = 0.0f;
			if (BasePtr->GetMotorEffectiveCommand(Id, Effective) && BasePtr->RebaseMotorCommand(Id, Effective, LayerPtr))
			{
				NoteSeatFold(InCommandRad, Offset);
				Motors[SeatMotor].bNow = BasePtr->GetMotorCommand(Id, Motors[SeatMotor].NowBaseline);
			}
			else
			{
				// Nothing commands the tilt: there is no command to fold into.
				BasePtr->SetMotorCommandOffset(Id, 0.0f, LayerPtr);
			}
			RememberOffsets();
		}

		bool FLegPlant::Unfold()
		{
			URammsRobotBaseComponent* BasePtr = Base.Get();
			const UObject*			  LayerPtr = Layer.Get();
			if (!bFoldRemembered || !BasePtr || !LayerPtr)
			{
				return false;
			}
			// Only when every motor is exactly as the fold left it: a taker
			// that has written even one has started, and what it wrote stands.
			// (The legs' motors: the seat's tilt was not folded with them.)
			for (int32 Index = 0; Index < Motors.Num(); ++Index)
			{
				const FPlantMotor& Motor = Motors[Index];
				float			   Baseline = 0.0f;
				const bool		   bHas = BasePtr->GetMotorCommand(Motor.Id, Baseline);
				if (Index != SeatMotor && (bHas != Motor.bFolded || (bHas && !SameBits(Baseline, Motor.FoldedBaseline)) || BasePtr->GetMotorCommandOffset(Motor.Id) != 0.0f))
				{
					return false;
				}
			}
			// A baseline is put back only by whoever holds the offset layer:
			// with the layer given up since the fold the base refuses, and
			// then nothing may be reported undone. All or nothing: a refusal
			// part way takes back the ones already done.
			for (int32 Index = 0; Index < Motors.Num(); ++Index)
			{
				const FPlantMotor& Motor = Motors[Index];
				if (Motor.bFolded && !BasePtr->RebaseMotorCommand(Motor.Id, Motor.PreFoldBaseline, LayerPtr))
				{
					for (int32 Done = 0; Done < Index; ++Done)
					{
						if (Motors[Done].bFolded)
						{
							BasePtr->RebaseMotorCommand(Motors[Done].Id, Motors[Done].FoldedBaseline, LayerPtr);
						}
					}
					return false;
				}
			}
			for (FPlantMotor& Motor : Motors)
			{
				Motor.bFolded = false;
			}
			bFoldRemembered = false;
			RememberOffsets();
			SyncBaselineHolders();
			return true;
		}

		void FLegPlant::ForgetFold()
		{
			bFoldRemembered = false;
			for (FPlantMotor& Motor : Motors)
			{
				Motor.bFolded = false;
			}
		}

		bool FLegPlant::HeightAt(const FPlantLeg& Leg, const FVector2D& Angles, double& OutZ) const
		{
			const URammsCurbNegotiationController* CurbPtr = Curb.Get();
			if (!CurbPtr || !CurbPtr->Legs.IsValidIndex(Leg.CurbIndex))
			{
				return false;
			}
			bool bValid = false;
			if (Leg.bFourBar)
			{
				// (Within the crank's own range, as MeasureLegs takes a baseline.)
				const FRamms4BarLegSpec& Spec = CurbPtr->Legs[Leg.CurbIndex].FourBar;
				const double			 Lo = FMath::Min(Spec.CrankRange.X, Spec.CrankRange.Y);
				const double			 Hi = FMath::Max(Spec.CrankRange.X, Spec.CrankRange.Y);
				OutZ = URamms4BarKinematics::ComputeWheelCenter(Spec, static_cast<float>(FMath::Clamp(Angles.X, Lo, Hi)), bValid).Y;
			}
			else if (const URamms5BarLinkageController* FiveBar = Leg.FiveBar.Get())
			{
				OutZ = URamms5BarKinematics::ComputeEndpoint(FiveBar->GetResolvedLinkage(), Angles, bValid).Y;
			}
			return bValid;
		}

		bool FLegPlant::StanceHeights(const FRammsDriveStance& Stance, FLegValues& OutZ) const
		{
			OutZ.clear();
			const URammsCurbNegotiationController* CurbPtr = Curb.Get();
			if (!CurbPtr)
			{
				return false;
			}
			// Who ramps the stance in, and what it leaves out of every stance
			// (a linkage that is no leg's; here in case a leg's is named).
			const AActor*				   Owner = CurbPtr->GetOwner();
			const URammsDriveModeSelector* Selector = Owner ? Owner->FindComponentByClass<URammsDriveModeSelector>() : nullptr;
			if (Selector && !Selector->bApplyLinkageStance)
			{
				// No stance is applied at all: there is nothing the legs are
				// about to be taken to.
				return false;
			}
			const auto TargetOf = [&Stance](FName MotorId) -> const FRammsStanceMotorTarget* {
				return Stance.MotorTargets.FindByPredicate([MotorId](const FRammsStanceMotorTarget& Target) { return Target.MotorId == MotorId; });
			};
			for (const FPlantLeg& Leg : Legs)
			{
				// A leg the stance does not name stays where its baseline is.
				double Z = Leg.BaseZ;
				if (Leg.bFourBar)
				{
					if (const FRammsStanceMotorTarget* Crank = TargetOf(Motors[Leg.Motors[0]].Id))
					{
						if (!HeightAt(Leg, FVector2D(Crank->Target, 0.0), Z))
						{
							return false;
						}
					}
				}
				else if (const URamms5BarLinkageController* FiveBar = Leg.FiveBar.Get())
				{
					const FRammsStanceMotorTarget* HipA = TargetOf(Motors[Leg.Motors[0]].Id);
					const FRammsStanceMotorTarget* HipB = TargetOf(Motors[Leg.Motors[1]].Id);
					if (HipA && HipB)
					{
						if (!HeightAt(Leg, FVector2D(HipA->Target, HipB->Target), Z))
						{
							return false;
						}
					}
					else if (Stance.bHasLinkageHeight && !(Selector && Selector->IsStanceExcludedAxis(RammsControlIds::Linkage::Height(FiveBar->GetName()))))
					{
						// The linkage's height control is its endpoint's z: the
						// wheel centre's.
						Z = Stance.LinkageHeightCm;
					}
				}
				OutZ.push_back(Z);
			}
			return true;
		}

		bool FLegPlant::FoldedHeights(FLegValues& OutZ) const
		{
			OutZ.clear();
			if (!bFoldRemembered)
			{
				return false;
			}
			for (const FPlantLeg& Leg : Legs)
			{
				FVector2D Angles = FVector2D::ZeroVector;
				for (int32 Motor = 0; Motor < Leg.NumMotors; ++Motor)
				{
					const FPlantMotor& Of = Motors[Leg.Motors[Motor]];
					if (!Of.bFolded)
					{
						OutZ.clear();
						return false;
					}
					Angles[Motor] = Of.PreFoldBaseline;
				}
				double Z = 0.0;
				if (!HeightAt(Leg, Angles, Z))
				{
					OutZ.clear();
					return false;
				}
				OutZ.push_back(Z);
			}
			return true;
		}

		bool FLegPlant::RebaseLegs(TConstArrayView<double> BaseZ, FLegValues& OutDz)
		{
			OutDz.clear();
			URammsRobotBaseComponent*			   BasePtr = Base.Get();
			const URammsCurbNegotiationController* CurbPtr = Curb.Get();
			const UObject*						   LayerPtr = Layer.Get();
			if (!BasePtr || !CurbPtr || !LayerPtr || BaseZ.Num() != Legs.Num())
			{
				return false;
			}
			// What every leg is told now, and whether a baseline of it can be
			// moved at all (all of them or none: a plane out of some legs only
			// is no plane).
			TArray<FVector2D, TInlineAllocator<8>> Told;
			for (const FPlantLeg& Leg : Legs)
			{
				FVector2D Angles = FVector2D::ZeroVector;
				for (int32 Motor = 0; Motor < Leg.NumMotors; ++Motor)
				{
					const FName Id = Motors[Leg.Motors[Motor]].Id;
					float		Baseline = 0.0f, Effective = 0.0f;
					if (!CurbPtr->Legs.IsValidIndex(Leg.CurbIndex) || !BasePtr->GetMotorCommand(Id, Baseline) || !BasePtr->GetMotorEffectiveCommand(Id, Effective)
						|| !BasePtr->RebaseMotorCommand(Id, Baseline, LayerPtr))
					{
						return false;
					}
					Angles[Motor] = Effective;
				}
				Told.Add(Angles);
			}
			for (int32 Index = 0; Index < Legs.Num(); ++Index)
			{
				FPlantLeg& Leg = Legs[Index];
				if (!FMath::IsFinite(BaseZ[Index]))
				{
					continue;
				}
				if (Leg.bFourBar)
				{
					// (A height past the crank's travel solves to that end.)
					bool		bReachable = false;
					float		WheelX = 0.0f;
					const float Crank = URamms4BarKinematics::SolveCrankForHeight(CurbPtr->Legs[Leg.CurbIndex].FourBar, static_cast<float>(BaseZ[Index]), bReachable, WheelX);
					BasePtr->RebaseMotorCommand(Motors[Leg.Motors[0]].Id, Crank, LayerPtr);
				}
				else if (const URamms5BarLinkageController* FiveBar = Leg.FiveBar.Get())
				{
					// Straight up or down from where the wheel is told to be: a
					// height the linkage cannot make leaves the leg as it is.
					const FRamms5BarLinkageSpec& Spec = FiveBar->GetResolvedLinkage();
					bool						 bValid = false;
					const FVector2D				 At = URamms5BarKinematics::ComputeEndpoint(Spec, Told[Index], bValid);
					FVector2D					 Hips;
					if (bValid && SolveHips(Leg, Spec, FVector2D(At.X, BaseZ[Index]), Hips))
					{
						BasePtr->RebaseMotorCommand(Motors[Leg.Motors[0]].Id, static_cast<float>(Hips.X), LayerPtr);
						BasePtr->RebaseMotorCommand(Motors[Leg.Motors[1]].Id, static_cast<float>(Hips.Y), LayerPtr);
					}
				}
			}
			// What that left on each leg, from the baselines as the base now
			// has them (it keeps a baseline within its motor's range).
			for (int32 Index = 0; Index < Legs.Num(); ++Index)
			{
				FPlantLeg& Leg = Legs[Index];
				FVector2D  Now = FVector2D::ZeroVector;
				for (int32 Motor = 0; Motor < Leg.NumMotors; ++Motor)
				{
					float Baseline = 0.0f;
					BasePtr->GetMotorCommand(Motors[Leg.Motors[Motor]].Id, Baseline);
					Now[Motor] = Baseline;
				}
				double ToldZ = 0.0, BaselineZ = 0.0;
				OutDz.push_back(HeightAt(Leg, Told[Index], ToldZ) && HeightAt(Leg, Now, BaselineZ) ? ToldZ - BaselineZ : 0.0);
				// The offsets it now has are the ones it is meant to carry.
				Leg.bHasBaseline = true;
				Leg.bOffsetOn = true;
			}
			bFoldRemembered = false;
			RememberOffsets();
			SyncBaselineHolders();
			return true;
		}

		void FLegPlant::FoldOrZero(int32& OutFolded, int32& OutZeroed)
		{
			OutFolded = OutZeroed = 0;
			URammsRobotBaseComponent* BasePtr = Base.Get();
			const UObject*			  LayerPtr = Layer.Get();
			if (!BasePtr || !LayerPtr)
			{
				return;
			}
			for (int32 Index = 0; Index < Motors.Num(); ++Index)
			{
				FPlantMotor& Motor = Motors[Index];
				// The legs' motors only. The seat's trim stays an offset on its
				// tilt: whoever took the legs has not taken the seat, and what
				// goes on writing the seat's own command (its controller, every
				// tick while it holds) is no taker. Folded, that writer's next
				// command would wipe the trim out in one write; zeroed, this
				// would. It stays on the seat, and levelling goes on from it at
				// the hand-back.
				if (Index == SeatMotor || BasePtr->GetMotorCommandOffset(Motor.Id) == 0.0f)
				{
					continue;
				}
				// Left alone since the tick before: whoever took the legs will
				// read this command as where the motor is, so the offset goes
				// into it. Rewritten: the new command is an absolute one, and
				// the offset on top of it would be an error.
				const bool bUntouched = Motor.bNow && Motor.bPrev && SameBits(Motor.NowBaseline, Motor.PrevBaseline);
				float	   Effective = 0.0f;
				if (bUntouched && BasePtr->GetMotorEffectiveCommand(Motor.Id, Effective) && BasePtr->RebaseMotorCommand(Motor.Id, Effective, LayerPtr))
				{
					++OutFolded;
				}
				else
				{
					BasePtr->SetMotorCommandOffset(Motor.Id, 0.0f, LayerPtr);
					++OutZeroed;
				}
			}
			// The baselines the next tick compares with are these.
			for (FPlantMotor& Motor : Motors)
			{
				Motor.bNow = BasePtr->GetMotorCommand(Motor.Id, Motor.NowBaseline);
			}
			bFoldRemembered = false;
			RememberOffsets();
			SyncBaselineHolders();
		}

		void FLegPlant::SyncBaselineHolders()
		{
			for (const FPlantLeg& Leg : Legs)
			{
				if (URamms5BarLinkageController* FiveBar = Leg.FiveBar.Get())
				{
					FiveBar->SyncTargetToCommands();
				}
			}
		}
	} // namespace

	TUniquePtr<IPlant> MakeLegPlant(URammsRobotBaseComponent& Base, const URammsCurbNegotiationController& Curb, const UObject* Layer)
	{
		return MakeUnique<FLegPlant>(Base, Curb, Layer);
	}
} // namespace RammsLevel
