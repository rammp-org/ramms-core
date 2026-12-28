// Copyright Epic Games, Inc. All Rights Reserved.

// A development console command that evaluates a curb controller's robot model
// (rammp_curb/robot_model.hpp, rammp_stability) at poses read from a file, so the model a
// robot is set up with -- its legs' kinematics, the centre of mass and moving
// masses its tuning gives it -- can be checked against an offline reference at
// poses no crossing reaches. Not in shipping builds.

#include "CoreMinimal.h"

#if !UE_BUILD_SHIPPING

	#include "Curb/RammsCurbLibrary.h"
	#include "Dom/JsonObject.h"
	#include "Engine/World.h"
	#include "EngineUtils.h"
	#include "GameFramework/Pawn.h"
	#include "HAL/IConsoleManager.h"
	#include "Misc/FileHelper.h"
	#include "Ramms5BarLinkageController.h"
	#include "RammsCurbNegotiationController.h"
	#include "Serialization/JsonReader.h"
	#include "Serialization/JsonSerializer.h"
	#include "Serialization/JsonWriter.h"

namespace
{
	TArray<TSharedPtr<FJsonValue>> Numbers(std::initializer_list<double> Values)
	{
		TArray<TSharedPtr<FJsonValue>> Out;
		for (const double V : Values)
		{
			Out.Add(MakeShared<FJsonValueNumber>(V));
		}
		return Out;
	}

	const TCHAR* KindName(rammp::curb::LegKind Kind)
	{
		return Kind == rammp::curb::LegKind::FIVE_BAR ? TEXT("5-bar") : TEXT("4-bar");
	}

	/**
	 * ramms.Curb.StabilityProbe <poses.json> <out.json>: the first curb
	 * controller in the world, its robot model (each leg's radius, contact
	 * width and roll direction, each 5-bar's reach gridded from its
	 * controller's SolveTarget), and each pose's centre of mass and stability
	 * margins (rammp::curb::pose_margin, chassis level).
	 *
	 * In: { "accel": cm/s^2, "decel": cm/s^2 (both optional: the controller's
	 * tuning), "poses": [ { "id": any, "legs": { "<leg name>": { "z": cm,
	 * "x": cm (a 5-bar's; a 4-bar's comes from its table at z), "support":
	 * bool, "gradient": [dz/dx, dz/dy] (chassis frame, optional) }, ... },
	 * "seat": [pivot x cm, pivot z cm, platform pitch deg (nose up)] or
	 * "seat_motors": [motor A, motor B, tilt] (rad, as the motors read them;
	 * both optional: the seat, with its rider, at its zero pose, level) } ] }.
	 * A leg not named stays at its zero pose, off the ground. Each pose's
	 * result says where the seat was taken ("seat").
	 */
	void RunStabilityProbe(const TArray<FString>& Args, UWorld* World, FOutputDevice& Ar)
	{
		if (Args.Num() < 2)
		{
			Ar.Log(TEXT("usage: ramms.Curb.StabilityProbe <poses.json> <out.json>"));
			return;
		}
		URammsCurbNegotiationController* Curb = nullptr;
		if (World)
		{
			for (TActorIterator<APawn> It(World); It && !Curb; ++It)
			{
				Curb = It->FindComponentByClass<URammsCurbNegotiationController>();
			}
		}
		if (!Curb)
		{
			Ar.Log(TEXT("ramms.Curb.StabilityProbe: no curb controller in this world"));
			return;
		}

		FString Text;
		if (!FFileHelper::LoadFileToString(Text, *Args[0]))
		{
			Ar.Logf(TEXT("ramms.Curb.StabilityProbe: cannot read %s"), *Args[0]);
			return;
		}
		TSharedPtr<FJsonObject> In;
		if (!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), In) || !In.IsValid())
		{
			Ar.Logf(TEXT("ramms.Curb.StabilityProbe: %s is not JSON"), *Args[0]);
			return;
		}

		// The model, as the controller builds it from its legs and tuning.
		const TArray<FRammsCurbLeg>&			   Legs = Curb->Legs;
		TArray<FVector2D>						   ZeroPoses;
		TArray<const URamms5BarLinkageController*> FiveBars;
		ZeroPoses.Init(FVector2D::ZeroVector, Legs.Num());
		FiveBars.Init(nullptr, Legs.Num());
		for (int32 i = 0; i < Legs.Num(); ++i)
		{
			if (Legs[i].Kind != ERammsCurbLegKind::FiveBar || !Curb->GetOwner())
			{
				continue;
			}
			for (UActorComponent* Component : Curb->GetOwner()->GetComponents())
			{
				const URamms5BarLinkageController* FiveBar = Cast<URamms5BarLinkageController>(Component);
				if (FiveBar && FiveBar->GetFName() == Legs[i].FiveBarComponent)
				{
					RammsCurb::FiveBarZeroPose(*FiveBar, ZeroPoses[i]);
					FiveBars[i] = FiveBar;
				}
			}
		}
		rammp::curb::RobotModel Model;
		std::string				Why;
		if (!rammp::curb::build_robot_model(RammsCurb::ToLib(Legs), RammsCurb::ToLib(Curb->Tuning), RammsCurb::ToLib(ZeroPoses), Model, Why))
		{
			Ar.Logf(TEXT("ramms.Curb.StabilityProbe: %s"), *RammsCurb::FromLib(Why));
			return;
		}
		// The seat's lumps, as the controller's model carries them (ResolveSeat), and its link's angle at its zero pose.
		const FRammsCurbSeat& SeatSpec = Curb->Seat;
		double				  LinkAngle0 = 0.0;
		if (SeatSpec.IsSet())
		{
			const rammp::curb::SeatPose Zero = rammp::curb::seat_forward(RammsCurb::GeometryToLib(SeatSpec), rammp::Vec2d{});
			if (Zero.valid)
			{
				rammp::curb::model_seat_lumps(RammsCurb::GeometryToLib(SeatSpec), Zero.pivot, Model.seat);
				LinkAngle0 = Zero.link_angle;
			}
		}
		double Accel = Curb->Tuning.Acceleration;
		double Decel = Curb->Tuning.Deceleration;
		In->TryGetNumberField(TEXT("accel"), Accel);
		In->TryGetNumberField(TEXT("decel"), Decel);

		TSharedRef<FJsonObject>		   Out = MakeShared<FJsonObject>();
		TSharedRef<FJsonObject>		   M = MakeShared<FJsonObject>();
		TArray<TSharedPtr<FJsonValue>> ModelLegs;
		for (int32 i = 0; i < Legs.Num(); ++i)
		{
			const rammp::curb::ModelLeg& L = Model.legs[i];
			TSharedRef<FJsonObject>		J = MakeShared<FJsonObject>();
			J->SetStringField(TEXT("name"), Legs[i].Name.ToString());
			J->SetStringField(TEXT("kind"), KindName(L.kind));
			J->SetNumberField(TEXT("y"), L.y);
			J->SetNumberField(TEXT("radius"), L.radius_cm);
			J->SetNumberField(TEXT("contact_width"), L.contact_width_cm);
			J->SetNumberField(TEXT("roll_direction_deg"), FMath::RadiansToDegrees(FMath::Atan2(L.roll_direction.y(), L.roll_direction.x())));
			J->SetNumberField(TEXT("moving_mass_kg"), L.moving_mass_kg);
			J->SetArrayField(TEXT("zero_pose"), Numbers({ L.zero_pose.x(), L.zero_pose.y() }));
			if (L.four_bar.is_valid())
			{
				const FVector2D Range = RammsCurb::FromLib(L.four_bar.height_range());
				J->SetArrayField(TEXT("z_range"), Numbers({ Range.X, Range.Y }));
			}
			if (const URamms5BarLinkageController* FiveBar = FiveBars[i])
			{
				// The leg's reach as the model grids it, from its controller's
				// own test (SolveTarget: the knees' and the hips' limits), over
				// the extent the controller advertises and a centimetre round.
				bool			bValidX = false, bValidZ = false;
				const FVector2D XExtent = FiveBar->GetReachableExtent(false, bValidX);
				const FVector2D ZExtent = FiveBar->GetReachableExtent(true, bValidZ);
				if (bValidX && bValidZ)
				{
					rammp::curb::FiveBarGrid Grid;
					Grid.build(
						[FiveBar](double X, double Z) {
							bool bReachable = false;
							FiveBar->SolveTarget(FVector2D(X, Z), bReachable);
							return bReachable;
						},
						rammp::Vec2d(FMath::FloorToDouble(XExtent.X) - 1.0, FMath::CeilToDouble(XExtent.Y) + 1.0),
						rammp::Vec2d(FMath::FloorToDouble(ZExtent.X) - 1.0, FMath::CeilToDouble(ZExtent.Y) + 1.0));
					const FVector2D			AtZero = RammsCurb::FromLib(Grid.height_range_at(0.0));
					TSharedRef<FJsonObject> G = MakeShared<FJsonObject>();
					G->SetArrayField(TEXT("x_extent"), Numbers({ XExtent.X, XExtent.Y }));
					G->SetArrayField(TEXT("z_extent"), Numbers({ ZExtent.X, ZExtent.Y }));
					G->SetNumberField(TEXT("cells"), Grid.count_reachable());
					G->SetArrayField(TEXT("z_at_x0"), Numbers({ AtZero.X, AtZero.Y }));
					J->SetObjectField(TEXT("grid"), G);
				}
			}
			ModelLegs.Add(MakeShared<FJsonValueObject>(J));
		}
		M->SetArrayField(TEXT("legs"), ModelLegs);
		M->SetNumberField(TEXT("mass_kg"), Model.mass_kg);
		if (Model.seat.has)
		{
			TSharedRef<FJsonObject> Seat = MakeShared<FJsonObject>();
			Seat->SetArrayField(TEXT("zero_pivot"), Numbers({ Model.seat.zero_pivot.x(), Model.seat.zero_pivot.y() }));
			Seat->SetNumberField(TEXT("mechanism_mass_kg"), Model.seat.mechanism_mass_kg);
			Seat->SetNumberField(TEXT("payload_mass_kg"), Model.seat.payload_mass_kg);
			Seat->SetArrayField(TEXT("payload_offset"), Numbers({ Model.seat.payload_offset.x(), Model.seat.payload_offset.y() }));
			M->SetObjectField(TEXT("seat"), Seat);
		}
		M->SetArrayField(TEXT("center_of_mass"), Numbers({ Model.center_of_mass.x(), Model.center_of_mass.y(), Model.center_of_mass.z() }));
		M->SetArrayField(TEXT("belly"), Numbers({ Model.belly_half_extent.x(), Model.belly_half_extent.y(), Model.belly_underside_cm }));
		M->SetNumberField(TEXT("accel"), Accel);
		M->SetNumberField(TEXT("decel"), Decel);
		Out->SetObjectField(TEXT("model"), M);
		Out->SetStringField(TEXT("actor"), GetNameSafe(Curb->GetOwner()));

		TArray<TSharedPtr<FJsonValue>>		  Results;
		const TArray<TSharedPtr<FJsonValue>>* Poses = nullptr;
		if (In->TryGetArrayField(TEXT("poses"), Poses))
		{
			for (const TSharedPtr<FJsonValue>& Value : *Poses)
			{
				const TSharedPtr<FJsonObject> Pose = Value->AsObject();
				if (!Pose.IsValid())
				{
					continue;
				}
				const TSharedPtr<FJsonObject>* LegsIn = nullptr;
				Pose->TryGetObjectField(TEXT("legs"), LegsIn);
				TArray<rammp::curb::PoseLeg> Legged;
				for (int32 i = 0; i < Legs.Num(); ++i)
				{
					rammp::curb::PoseLeg&		   P = Legged.AddDefaulted_GetRef();
					const rammp::curb::ModelLeg&   L = Model.legs[i];
					const TSharedPtr<FJsonObject>* LegIn = nullptr;
					P.xz = L.zero_pose;
					if (!LegsIn || !(*LegsIn)->TryGetObjectField(Legs[i].Name.ToString(), LegIn))
					{
						continue;
					}
					double Z = L.zero_pose.y(), X = L.zero_pose.x();
					(*LegIn)->TryGetNumberField(TEXT("z"), Z);
					(*LegIn)->TryGetNumberField(TEXT("x"), X);
					P.xz = rammp::Vec2d(L.four_bar.is_valid() ? L.four_bar.x_at(Z) : X, Z);
					(*LegIn)->TryGetBoolField(TEXT("support"), P.support);
					const TArray<TSharedPtr<FJsonValue>>* Gradient = nullptr;
					if ((*LegIn)->TryGetArrayField(TEXT("gradient"), Gradient) && Gradient->Num() == 2)
					{
						P.gradient = rammp::Vec2d((*Gradient)[0]->AsNumber(), (*Gradient)[1]->AsNumber());
					}
				}
				rammp::curb::MeasuredSeat			  SeatAt;
				const TArray<TSharedPtr<FJsonValue>>* SeatIn = nullptr;
				if (Model.seat.has && Pose->TryGetArrayField(TEXT("seat"), SeatIn) && SeatIn->Num() == 3)
				{
					SeatAt.valid = true;
					SeatAt.pivot = rammp::Vec2d((*SeatIn)[0]->AsNumber(), (*SeatIn)[1]->AsNumber());
					SeatAt.pitch_rad = FMath::DegreesToRadians((*SeatIn)[2]->AsNumber());
				}
				else if (Model.seat.has && Pose->TryGetArrayField(TEXT("seat_motors"), SeatIn) && SeatIn->Num() == 3)
				{
					const rammp::curb::SeatPose S = rammp::curb::seat_forward(RammsCurb::GeometryToLib(SeatSpec), rammp::Vec2d((*SeatIn)[0]->AsNumber(), (*SeatIn)[1]->AsNumber()));
					if (S.valid)
					{
						SeatAt.valid = true;
						SeatAt.pivot = S.pivot;
						SeatAt.pitch_rad = rammp::curb::seat_platform_pitch(RammsCurb::GeometryToLib(SeatSpec), S.link_angle, LinkAngle0, (*SeatIn)[2]->AsNumber());
					}
				}
				const rammp::curb::PoseMargin R = rammp::curb::pose_margin(Model, RammsCurb::ToLib(Legged), SeatAt, Accel, Decel);
				TSharedRef<FJsonObject>		 J = MakeShared<FJsonObject>();
				if (const TSharedPtr<FJsonValue> Id = Pose->TryGetField(TEXT("id")))
				{
					J->SetField(TEXT("id"), Id);
				}
				J->SetArrayField(TEXT("center_of_mass"), Numbers({ R.center_of_mass.x(), R.center_of_mass.y(), R.center_of_mass.z() }));
				J->SetNumberField(TEXT("height"), R.height_cm);
				J->SetNumberField(TEXT("static"), R.support ? R.static_cm : -1e9);
				J->SetNumberField(TEXT("dynamic"), R.support ? R.dynamic_cm : -1e9);
				J->SetNumberField(TEXT("support"), R.support);
				if (Model.seat.has)
				{
					const FVector2D Pivot = RammsCurb::FromLib(SeatAt.valid ? SeatAt.pivot : Model.seat.zero_pivot);
					J->SetArrayField(TEXT("seat"), Numbers({ Pivot.X, Pivot.Y, SeatAt.valid ? FMath::RadiansToDegrees(SeatAt.pitch_rad) : 0.0 }));
				}
				TArray<TSharedPtr<FJsonValue>> Xs;
				for (const rammp::curb::PoseLeg& P : Legged)
				{
					Xs.Add(MakeShared<FJsonValueArray>(Numbers({ P.xz.x(), P.xz.y() })));
				}
				J->SetArrayField(TEXT("legs_xz"), Xs);
				Results.Add(MakeShared<FJsonValueObject>(J));
			}
		}
		Out->SetArrayField(TEXT("poses"), Results);

		FString					  Written;
		TSharedRef<TJsonWriter<>> Writer = TJsonWriterFactory<>::Create(&Written);
		FJsonSerializer::Serialize(Out, Writer);
		if (!FFileHelper::SaveStringToFile(Written, *Args[1]))
		{
			Ar.Logf(TEXT("ramms.Curb.StabilityProbe: cannot write %s"), *Args[1]);
			return;
		}
		Ar.Logf(TEXT("ramms.Curb.StabilityProbe: %d poses of '%s' to %s"), Results.Num(), *GetNameSafe(Curb->GetOwner()), *Args[1]);
	}

	FAutoConsoleCommandWithWorldArgsAndOutputDevice StabilityProbeCommand(TEXT("ramms.Curb.StabilityProbe"),
		TEXT("Development: evaluate the first curb controller's robot model at the poses in a JSON file and write each pose's\n")
			TEXT("centre of mass and stability margins to another (ramms.Curb.StabilityProbe <poses.json> <out.json>)."),
		FConsoleCommandWithWorldArgsAndOutputDeviceDelegate::CreateStatic(&RunStabilityProbe));
} // namespace

#endif // !UE_BUILD_SHIPPING
