// Copyright Epic Games, Inc. All Rights Reserved.

// The curb controller's debug view (URammsCurbNegotiationController::DebugView):
// what it senses of the terrain, what it makes of it, its plan and its state,
// drawn in the world each tick, and graphs and a colour key over the viewport.
// Read-only: nothing here changes what the controller does. The graphs, the key,
// the labels and the panel they are drawn in are drawn as RAMMP Gen1's are
// (Curb/RammsCurbScope).

#include "RammsCurbNegotiationController.h"

#include "Curb/RammsCurbDebugView.h"
#include "Curb/RammsCurbLibrary.h"
#include "Curb/RammsCurbPreferences.h"
#include "Curb/RammsCurbStabilityView.h"
#include "Curb/RammsCurbScope.h"
#include "DrawDebugHelpers.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "RammsActuationBackend.h"
#include "RammsRobotBaseComponent.h"

// --- the sums the view draws from (tested in RammsCurbDebugViewTests) -----------

namespace RammsCurb
{
	EScanSampleKind ClassifyScanSample(const FDebugScanSample& Sample, const FRammsCurbTerrain& Terrain, float ResidualCm)
	{
		if (!Sample.bHit)
		{
			return EScanSampleKind::Miss;
		}
		if (!Terrain.bValid)
		{
			return EScanSampleKind::Off;
		}
		const double D = Terrain.DistancePastEdge(Sample.XY);
		const bool	 bOnNear = FMath::Abs(Sample.Z - Terrain.Near.HeightAt(Sample.XY)) <= ResidualCm;
		const bool	 bOnFar = FMath::Abs(Sample.Z - Terrain.Far.HeightAt(Sample.XY)) <= ResidualCm;
		// The edge is a line fitted through the lanes' edges: within a few cm of
		// it a sample may sit on either plane.
		const bool bAtEdge = FMath::Abs(D) <= rammp::curb::kNearShortOfEdgeCm;
		if (D < 0.0)
		{
			return bOnNear ? EScanSampleKind::Near : (bOnFar && bAtEdge ? EScanSampleKind::Far : EScanSampleKind::Off);
		}
		return bOnFar ? EScanSampleKind::Far : (bOnNear && bAtEdge ? EScanSampleKind::Near : EScanSampleKind::Off);
	}

	double ProbeErrorCm(const FRammsCurbTerrain& Terrain, const FVector2D& BiasCm, const FVector2D& XY, bool bHit, double Z,
		double BottomZ)
	{
		const bool	 bFar = Terrain.DistancePastEdge(XY) >= 0.0;
		const double Expected = (bFar ? Terrain.Far : Terrain.Near).HeightAt(XY) + (bFar ? BiasCm.Y : BiasCm.X);
		return (bHit ? Z : BottomZ) - Expected;
	}
} // namespace RammsCurb

// --- drawing helpers ----------------------------------------------------------------

namespace
{
	using namespace RammsCurb;

	// Colours, shared by the world layers and the colour key (those RAMMP Gen1's
	// view draws with too from RammsCurb::ViewColours).
	const FColor NearColour = ViewColours::Near;
	const FColor FarColour = ViewColours::Far;
	const FColor OffColour(255, 160, 40);
	const FColor MissColour(235, 70, 60);
	const FColor UnfittedColour(170, 170, 170);
	const FColor EdgeColour = ViewColours::Edge;
	const FColor RayColour(150, 150, 165);
	const FColor NearGridColour = ViewColours::NearGrid;
	const FColor FarGridColour = ViewColours::FarGrid;
	const FColor TextColour = ViewColours::Text;
	const FColor WarnColour = ViewColours::Warn;
	const FColor BadColour = ViewColours::Bad;
	const FColor GoodColour = ViewColours::Good;
	const FColor MeasuredColour = ViewColours::Measured;
	const FColor PlannedColour = ViewColours::Planned;
	const FColor RiderColour = ViewColours::Rider;

	const FColor WheelPalette[] = {
		FColor(255, 110, 110),
		FColor(110, 190, 255),
		FColor(255, 200, 80),
		FColor(130, 240, 130),
		FColor(220, 140, 255),
		FColor(255, 250, 140),
	};

	FColor WheelColour(int32 Leg)
	{
		constexpr int32 N = static_cast<int32>(UE_ARRAY_COUNT(WheelPalette));
		return WheelPalette[((Leg % N) + N) % N];
	}

	FColor StateColour(ERammsCurbWheelState State)
	{
		switch (State)
		{
			case ERammsCurbWheelState::Planted:
				return ViewColours::Planted;
			case ERammsCurbWheelState::Lifting:
				return ViewColours::Lifting;
			case ERammsCurbWheelState::Clear:
				return ViewColours::Clear;
			case ERammsCurbWheelState::Planting:
				return ViewColours::Planting;
			case ERammsCurbWheelState::Loading:
				return ViewColours::Loading;
			case ERammsCurbWheelState::Held:
			default:
				return ViewColours::Held;
		}
	}

	FColor KindColour(EScanSampleKind Kind, bool bFound)
	{
		switch (Kind)
		{
			case EScanSampleKind::Near:
				return NearColour;
			case EScanSampleKind::Far:
				return FarColour;
			case EScanSampleKind::Miss:
				return MissColour;
			case EScanSampleKind::Off:
			default:
				return bFound ? OffColour : UnfittedColour;
		}
	}

	FColor ProbeColour(double ErrorCm, float MismatchCm)
	{
		const double A = FMath::Abs(ErrorCm);
		return A <= 1.0 ? GoodColour : (A <= MismatchCm ? WarnColour : BadColour);
	}

	/** A leg's name, short when it reads as a corner or a side (FL, CR...). */
	FString ShortLegName(FName Name)
	{
		const FString S = Name.ToString().ToLower();
		const TCHAR*  Along = S.Contains(TEXT("front"))											   ? TEXT("F")
			 : S.Contains(TEXT("rear")) || S.Contains(TEXT("back"))								   ? TEXT("R")
			 : S.Contains(TEXT("center")) || S.Contains(TEXT("centre")) || S.Contains(TEXT("mid")) ? TEXT("C")
																								   : nullptr;
		const TCHAR*  Side = S.Contains(TEXT("left")) ? TEXT("L") : S.Contains(TEXT("right")) ? TEXT("R")
																							  : nullptr;
		return Along && Side ? FString(Along) + Side : Name.ToString();
	}

	double Inclination(double PitchDeg, double RollDeg)
	{
		return FMath::RadiansToDegrees(FMath::Atan(FMath::Sqrt(FMath::Square(FMath::Tan(FMath::DegreesToRadians(PitchDeg)))
			+ FMath::Square(FMath::Tan(FMath::DegreesToRadians(RollDeg))))));
	}

	/** The chassis' up axis for an attitude: X along Forward (horizontal, unit)
	 *  raised Pitch, Y across raised Roll (+Y up), Z = X x Y. */
	FVector UpFor(const FVector& Forward, double PitchDeg, double RollDeg)
	{
		const FVector F = FVector(Forward.X, Forward.Y, 0.0).GetSafeNormal();
		const FVector R = FVector::CrossProduct(FVector::UpVector, F);
		const double  P = FMath::DegreesToRadians(PitchDeg), Q = FMath::DegreesToRadians(RollDeg);
		const FVector X = F * FMath::Cos(P) + FVector::UpVector * FMath::Sin(P);
		const FVector Y = R * FMath::Cos(Q) + FVector::UpVector * FMath::Sin(Q);
		return FVector::CrossProduct(X, Y).GetSafeNormal();
	}

	/** Text beside something drawn in the world, for this tick: drawn over
	 *  the viewport where At is on screen (DrawDebugOverlay). */
	void Label(FDebugViewState& State, const FVector& At, const FString& Text, const FColor& Colour = TextColour)
	{
		State.Labels.Add({ At, Text, Colour });
	}

	constexpr uint8 OnTop = SDPG_Foreground;
	constexpr uint8 WorldDepth = SDPG_World;
} // namespace

// --- per tick -----------------------------------------------------------------------

void URammsCurbNegotiationController::RecordDebugProbes(const rammp::curb::ExecMeasure& Measure)
{
	if (!DebugState || DebugView.Sensing == ERammsCurbSensingView::Off)
	{
		return;
	}
	const UWorld*				World = GetWorld();
	const double				Now = World ? World->GetTimeSeconds() : 0.0;
	const FVector2D				Bias = Level ? RammsCurb::FromLib(Level->get_bias()) : FVector2D::ZeroVector;
	RammsCurb::FDebugViewState& S = *DebugState;
	S.Probes.Reset();
	for (const rammp::curb::TerrainProbe& P : Measure.probes)
	{
		RammsCurb::FDebugProbe& D = S.Probes.AddDefaulted_GetRef();
		D.Leg = P.leg;
		D.XY = RammsCurb::FromLib(P.xy);
		D.TopZ = P.above_z;
		D.BottomZ = P.below_z;
		D.Z = P.z;
		D.bHit = P.hit;
		D.ErrorCm = ActiveTerrain.bValid ? RammsCurb::ProbeErrorCm(ActiveTerrain, Bias, RammsCurb::FromLib(P.xy), P.hit, P.z, P.below_z) : 0.0;
		D.Time = Now;
		if (DebugView.Sensing == ERammsCurbSensingView::Trail && P.hit)
		{
			S.Trail.Add(D);
		}
	}
}

void URammsCurbNegotiationController::ReadDebugStability(bool bPhysics)
{
	RammsCurb::FDebugViewState& S = *DebugState;
	const bool					bTrace = !RammsCurb::StabilityTracePath().IsEmpty();
	S.Physics = RammsCurb::FPhysicsStability();
	// The physics: where its mass is now (the shortest window: one step), what bears over 50 ms.
	const URammsRobotBaseComponent*	   Base = EnsureBase();
	TArray<FName, TInlineAllocator<8>> Wheels;
	for (const FRammsCurbLeg& Leg : Legs)
	{
		Wheels.Add(Leg.Wheel.MotorId);
	}
	// (Read as a looker: what the view reads never changes what the drives, the level assist or a crossing are given.)
	FRammsGroundSupport Now, Over;
	const bool			bGround = bPhysics && Base && Base->PeekGroundSupport(Wheels, 0.0f, Now) && Base->PeekGroundSupport(Wheels, 0.05f, Over)
		&& Over.Wheels.Num() == Legs.Num();
	// The crossing's own while it measures; afresh while none runs -- and on the tick a crossing is asked for, before
	// its first step has measured where its wheels stand (each reads as on the ground until then). Neither takes
	// anything from the physics: the model's reading is the same with the physics' comparison on or off.
	if (((IsNegotiating() && Elapsed > 0.0) || bStopping) && LegState.Num() == Legs.Num())
	{
		MeasureStability(S.Stability, bTrace);
	}
	else
	{
		MeasureIdleStability(S.Stability, bTrace);
	}
	if (bGround)
	{
		const FVector2D Dyn = RammsCurb::MarginDynamics(Tuning, GetCrossingTuning());
		const bool		bR = S.Stability.bValid;
		RammsCurb::PhysicsStabilityOf(Now, Over, bR ? S.Stability.Heading : FVector2D(ChassisForward.X, ChassisForward.Y).GetSafeNormal(),
			bR ? S.Stability.Acceleration : Dyn.X, bR ? S.Stability.Deceleration : Dyn.Y, S.Physics);
	}
}

void URammsCurbNegotiationController::WriteStabilityTrace(const FString& Path) const
{
	const RammsCurb::FStabilityReading& R = DebugState->Stability;
	const RammsCurb::FPhysicsStability& P = DebugState->Physics;
	const URammsRobotBaseComponent*		Base = EnsureBase();
	const bool							bRunning = bPerWheelCrossing && Executor && Executor->is_running();
	FString								Line = FString::Printf(TEXT("{\"robot\":\"%s\",\"kind\":\"gen2\",\"t\":%.4f,\"phase\":\"%s\",\"crossing\":%s,\"live\":%.3f"),
									*GetNameSafe(GetOwner()), Base ? Base->GetSimulationTime() : -1.0, *StaticEnum<ERammsCurbPhase>()->GetNameStringByValue(static_cast<int64>(Phase)),
		R.bCrossing ? TEXT("true") : TEXT("false"), LiveMarginCm);
	if (bRunning)
	{
		const rammp::curb::ExecDiag& D = Executor->get_diag();
		Line += FString::Printf(TEXT(",\"plan\":%s"), D.plan_margin ? *FString::Printf(TEXT("%.3f"), D.plan_margin_cm) : TEXT("null"));
	}
	if (R.bValid)
	{
		Line += FString::Printf(TEXT(",\"frame\":%s,\"accel\":[%.1f,%.1f],\"heading\":[%.5f,%.5f]"), *RammsCurb::TraceFrame(R.Frame), R.Acceleration, R.Deceleration,
			R.Heading.X, R.Heading.Y);
		if (R.Seat.valid)
		{
			Line += FString::Printf(TEXT(",\"seat\":[%.2f,%.2f,%.3f]"), R.Seat.pivot.x(), R.Seat.pivot.y(), FMath::RadiansToDegrees(R.Seat.pitch_rad));
		}
		Line += FString::Printf(TEXT(",\"model\":%s,\"model_seat0\":%s"), *RammsCurb::TraceMargin(R.Margin), *RammsCurb::TraceMargin(R.MarginSeatAtZero));
		FString Support, Contacts;
		for (int32 i = 0; i < R.Support.Num() && i < R.Contacts.size(); ++i)
		{
			Support += FString::Printf(TEXT("%s%d"), i ? TEXT(",") : TEXT(""), R.Support[i] ? 1 : 0);
			Contacts += FString::Printf(TEXT("%s%s"), i ? TEXT(",") : TEXT(""), *RammsCurb::TraceVector(RammsCurb::FromLib(R.Contacts[i])));
		}
		Line += FString::Printf(TEXT(",\"support\":[%s],\"contacts\":[%s]"), *Support, *Contacts);
	}
	if (P.bCentreOfMass)
	{
		// (Nothing bearing: no points, the margins null.)
		FString Points;
		for (int32 k = 0; k < P.Points.Num(); ++k)
		{
			Points += FString::Printf(TEXT("%s[%.2f,%.2f,%.2f,%d]"), k ? TEXT(",") : TEXT(""), P.Points[k].X, P.Points[k].Y, P.Points[k].Z, P.Wheel[k]);
		}
		Line += FString::Printf(TEXT(",\"physics\":%s,\"mass\":%.2f,\"bearing\":[%s]"), *RammsCurb::TraceMargin(P.Margin), P.MassKg, *Points);
	}
	RammsCurb::AppendStabilityTrace(Path, Line + TEXT("}"));
}

void URammsCurbNegotiationController::TickDebugView(float DeltaTime)
{
	if (!DebugState)
	{
		return;
	}
	RammsCurb::FDebugViewState& S = *DebugState;
	const UWorld*				World = GetWorld();
	// This tick's stability, for the robot layer and the graphs -- and for the
	// development trace, which writes it with the view off too.
	const FString TracePath = World && World->IsGameWorld() ? RammsCurb::StabilityTracePath() : FString();
	if (World && (DebugView.bRobot || DebugView.bGraphs || !TracePath.IsEmpty()))
	{
		ReadDebugStability(RammsCurb::WantsPhysicsCentreOfMass() || !TracePath.IsEmpty());
		if (!TracePath.IsEmpty())
		{
			WriteStabilityTrace(TracePath);
		}
	}
	else
	{
		S.Stability = RammsCurb::FStabilityReading();
		S.Physics = RammsCurb::FPhysicsStability();
	}
	if (!World || !DebugView.AnyOn())
	{
		S.Probes.Reset();
		S.Trail.Reset();
		S.Graph.Reset();
		S.Labels.Reset();
		UpdateDebugLabelOverlay(false);
		return;
	}
	const double Now = World->GetTimeSeconds();

	// The probes of a tick that made none (no crossing) are gone; the trail
	// keeps its last TrailSeconds.
	S.Probes.RemoveAll([Now](const RammsCurb::FDebugProbe& P) { return Now - P.Time > 0.25 || Now < P.Time; });
	if (DebugView.Sensing == ERammsCurbSensingView::Trail)
	{
		const double Keep = DebugView.TrailSeconds;
		S.Trail.RemoveAll([Now, Keep](const RammsCurb::FDebugProbe& P) { return Now - P.Time > Keep || Now < P.Time; });
	}
	else
	{
		S.Trail.Reset();
	}

	// While no crossing runs, a preview of what a crossing asked for now would
	// find, every PreviewIntervalSeconds.
	const bool bIdle = !IsNegotiating() && !bStopping;
	if (bIdle && (DebugView.Sensing != ERammsCurbSensingView::Off || DebugView.bTerrain)
		&& (S.LastPreviewTime < 0.0 || Now < S.LastPreviewTime || Now - S.LastPreviewTime >= DebugView.PreviewIntervalSeconds))
	{
		S.LastPreviewTime = Now;
		S.bPreviewScan = true;
		FRammsCurbTerrain Found;
		FString			  Why;
		DetectTerrain(/*bBeforeStart=*/true, Found, Why, nullptr);
		S.bPreviewScan = false;
	}

	// The graphs' sample: simulated time, as the controller runs on it.
	if (DebugView.bGraphs)
	{
		const URammsRobotBaseComponent* Base = EnsureBase();
		double							T = Base ? Base->GetSimulationTime() : -1.0;
		if (T < 0.0)
		{
			T = Now;
		}
		using RammsCurb::EGraphSeries;
		RammsCurb::FDebugGraphSample G;
		G.T = T;
		if (Telemetry && Telemetry->motion.is_full())
		{
			G.Set(EGraphSeries::Speed, Telemetry->motion.get_speed());
		}
		if (Telemetry && Telemetry->rider.is_full())
		{
			G.Set(EGraphSeries::RiderSpeed, Telemetry->rider.get_speed());
		}
		const bool bCrossing = IsNegotiating() && bDriveModeActive;
		const bool bRunning = bPerWheelCrossing && Executor && Executor->is_running();
		if (bCrossing || bStopping)
		{
			G.Set(EGraphSeries::SpeedCommand, DriveSpeed);
		}
		G.Set(EGraphSeries::SpeedFloor, bRunning && Executor->get_plan().is_valid() ? static_cast<float>(Executor->get_plan().v_floor) : Tuning.MinSpeedFraction * Tuning.DriveSpeed);
		FVector2D PitchRoll(MeasuredPitchDeg, MeasuredRollDeg);
		if (bCrossing || MeasureDebugAttitude(PitchRoll))
		{
			G.Set(EGraphSeries::Tilt, static_cast<float>(Inclination(PitchRoll.X, PitchRoll.Y)));
		}
		if (bRunning)
		{
			const FVector2D Planned = RammsCurb::FromLib(Executor->get_planned_attitude());
			G.Set(EGraphSeries::TiltPlanned, static_cast<float>(Inclination(Planned.X, Planned.Y)));
			// (None in the level-in: the plan's samples there are the drive stance's, not planned poses.)
			if (Executor->get_diag().plan_margin)
			{
				G.Set(EGraphSeries::MarginPlanned, static_cast<float>(Executor->get_diag().plan_margin_cm));
			}
		}
		// The margin the crossing measures while one runs (GetStabilityMargin's), the same measured afresh while none
		// does; the physics' own beside it where asked for -- each braking or speeding up as the plan's is.
		if (S.Stability.bValid)
		{
			G.Set(EGraphSeries::Margin, static_cast<float>(S.Stability.Margin.dynamic_cm));
		}
		if (S.Physics.bValid && RammsCurb::WantsPhysicsCentreOfMass())
		{
			G.Set(EGraphSeries::MarginPhysics, static_cast<float>(S.Physics.Margin.dynamic_cm));
		}
		RammsCurb::AddGraphSample(S.Graph, G, DebugView.GraphSeconds);
	}
	else
	{
		S.Graph.Reset();
	}

	S.Labels.Reset();
	UpdateDebugLabelOverlay(DebugView.bLabels && World->IsGameWorld()
		&& (DebugView.Sensing != ERammsCurbSensingView::Off || DebugView.bTerrain || DebugView.bPlan || DebugView.bRobot));
#if ENABLE_DRAW_DEBUG
	if (DebugView.Sensing != ERammsCurbSensingView::Off)
	{
		DrawDebugSensing(World);
	}
	if (DebugView.bTerrain)
	{
		DrawDebugTerrain(World);
	}
	if (DebugView.bPlan)
	{
		DrawDebugPlan(World);
	}
	if (DebugView.bRobot)
	{
		DrawDebugRobot(World);
	}
#endif
}

const FRammsCurbTerrain* URammsCurbNegotiationController::DebugTerrain() const
{
	if ((IsNegotiating() || bStopping) && ActiveTerrain.bValid)
	{
		return &ActiveTerrain;
	}
	if (DebugState && DebugState->Scan.bValid && DebugState->Scan.bFound && DebugState->Scan.Terrain.bValid)
	{
		return &DebugState->Scan.Terrain;
	}
	return nullptr;
}

bool URammsCurbNegotiationController::MeasureDebugAttitude(FVector2D& OutPitchRoll) const
{
	URammsRobotBaseComponent* Base = EnsureBase();
	if (!Base)
	{
		return false;
	}
	FVector Front = FVector::ZeroVector, Rear = FVector::ZeroVector, Left = FVector::ZeroVector, Right = FVector::ZeroVector;
	int32	NF = 0, NR = 0, NL = 0, NRt = 0;
	for (const FRammsCurbLeg& Leg : Legs)
	{
		FTransform Xf;
		if (Leg.Kind != ERammsCurbLegKind::FourBar || Leg.Axle == ERammsCurbAxle::Center || Leg.FourBar.CrankMotor.IsNone()
			|| !Base->GetMotorTransform(Leg.FourBar.CrankMotor, Xf))
		{
			continue;
		}
		const FVector P = Xf.GetLocation();
		(Leg.Axle == ERammsCurbAxle::Front ? Front : Rear) += P;
		++(Leg.Axle == ERammsCurbAxle::Front ? NF : NR);
		(Leg.Wheel.Position.Y >= 0.0f ? Right : Left) += P;
		++(Leg.Wheel.Position.Y >= 0.0f ? NRt : NL);
	}
	if (NF == 0 || NR == 0 || NL == 0 || NRt == 0)
	{
		return false;
	}
	const FVector Along = Front / NF - Rear / NR;
	const FVector Across = Right / NRt - Left / NL;
	OutPitchRoll = FVector2D(FMath::RadiansToDegrees(FMath::Atan2(Along.Z, Along.Size2D())),
		FMath::RadiansToDegrees(FMath::Atan2(Across.Z, Across.Size2D())));
	return true;
}

// --- the layers, in the world --------------------------------------------------------

void URammsCurbNegotiationController::DrawDebugSensing(const UWorld* World) const
{
	const RammsCurb::FDebugViewState& S = *DebugState;
	const RammsCurb::FDebugScan&	  Scan = S.Scan;
	if (Scan.bValid)
	{
		const FRammsCurbTerrain	 NoTerrain;
		const FRammsCurbTerrain& T = Scan.bFound ? Scan.Terrain : NoTerrain;
		for (int32 i = 0; i < Scan.Samples.Num(); ++i)
		{
			const RammsCurb::FDebugScanSample& P = Scan.Samples[i];
			const RammsCurb::EScanSampleKind   Kind = RammsCurb::ClassifyScanSample(P, T, Scan.ResidualCm);
			const FColor					   Colour = KindColour(Kind, Scan.bFound);
			if (Kind == RammsCurb::EScanSampleKind::Miss)
			{
				DrawDebugLine(World, FVector(P.XY, P.BottomZ), FVector(P.XY, P.BottomZ + 8.0), Colour, false, -1.0f, OnTop, 1.0f);
				continue;
			}
			// Every so often the last of the ray, straight down onto its hit (the
			// whole ray starts TopZ up: drawn whole they hide the rest).
			if (i % 40 == 0)
			{
				DrawDebugLine(World, FVector(P.XY, FMath::Min(P.TopZ, P.Z + 35.0)), FVector(P.XY, P.Z), RayColour, false, -1.0f, WorldDepth, 0.0f);
			}
			DrawDebugPoint(World, FVector(P.XY, P.Z + 0.5), 5.0f, Colour, false, -1.0f, OnTop);
		}
		// Where each scan lane found the edge: those the edge line went through
		// bright, any it left out dim.
		const FVector2D Right(-Scan.Heading.Y, Scan.Heading.X);
		for (const rammp::curb::TerrainLane& Lane : Scan.Lanes)
		{
			if (!Lane.edge)
			{
				continue;
			}
			const FVector2D XY = Scan.Origin + Scan.Heading * Lane.edge_at_cm + Right * Lane.offset_cm;
			const double	Z = T.bValid ? FMath::Max(T.Near.HeightAt(XY), T.Far.HeightAt(XY)) : S.Scan.Terrain.EdgePoint.Z;
			DrawDebugPoint(World, FVector(XY, Z + 1.0), 11.0f, Lane.used ? EdgeColour : FColor(130, 115, 30), false, -1.0f,
				OnTop);
		}
		if (DebugView.bLabels)
		{
			const double Age = World->GetTimeSeconds() - Scan.Time;
			Label(*DebugState, FVector(Scan.Origin, (T.bValid ? T.Near.HeightAt(Scan.Origin) : Scan.Terrain.EdgePoint.Z) + 130.0),
				FString::Printf(TEXT("%s scan: %d traces, %.1f ms, %.1f s ago"), Scan.bPreview ? TEXT("preview") : TEXT("detection"),
					Scan.Samples.Num(), Scan.Ms, Age));
		}
	}

	// The terrain monitor: each probe's ray, and where it hit against the
	// surface the crossing planned on there.
	for (const RammsCurb::FDebugProbe& P : S.Probes)
	{
		const FColor Colour = ProbeColour(P.ErrorCm, Tuning.TerrainMismatchCm);
		const double End = P.bHit ? P.Z : P.BottomZ;
		DrawDebugLine(World, FVector(P.XY, P.TopZ), FVector(P.XY, End), FColor(200, 200, 210), false, -1.0f, WorldDepth, 0.0f);
		DrawDebugPoint(World, FVector(P.XY, End + 0.5), P.bHit ? 8.0f : 12.0f, P.bHit ? Colour : MissColour, false, -1.0f, OnTop);
	}
	for (const RammsCurb::FDebugProbe& P : S.Trail)
	{
		DrawDebugPoint(World, FVector(P.XY, P.Z + 0.5), 4.0f, ProbeColour(P.ErrorCm, Tuning.TerrainMismatchCm), false, -1.0f, OnTop);
	}
}

void URammsCurbNegotiationController::DrawDebugTerrain(const UWorld* World) const
{
	const FRammsCurbTerrain*  TerrainPtr = DebugTerrain();
	URammsRobotBaseComponent* Base = EnsureBase();
	if (!TerrainPtr)
	{
		if (DebugView.bLabels && DebugState->Scan.bValid && !DebugState->Scan.bFound)
		{
			const FVector2D O = DebugState->Scan.Origin;
			double			Z = 0.0;
			FTransform		Xf;
			if (Base && Legs.Num() > 0 && Base->GetMotorTransform(Legs[0].Wheel.MotorId, Xf))
			{
				Z = Xf.GetLocation().Z;
			}
			Label(*DebugState, FVector(O, Z + 110.0), FString::Printf(TEXT("no curb: %s"), *DebugState->Scan.Why), BadColour);
		}
		return;
	}
	const FRammsCurbTerrain& T = *TerrainPtr;
	const FVector2D			 E(T.EdgePoint.X, T.EdgePoint.Y);
	const FVector2D			 U = T.EdgeDirection;
	const FVector2D			 N = T.EdgeNormal;

	// How much of the planes to draw: back past the rearmost wheel, along the
	// edge past the outermost, across to the far side's depth.
	double NearDepth = 60.0, HalfU = 80.0;
	if (Base)
	{
		for (const FRammsCurbLeg& Leg : Legs)
		{
			FTransform Xf;
			if (Base->GetMotorTransform(Leg.Wheel.MotorId, Xf))
			{
				const FVector2D P(Xf.GetLocation().X, Xf.GetLocation().Y);
				NearDepth = FMath::Max(NearDepth, -T.DistancePastEdge(P) + Leg.WheelRadiusCm + 25.0);
				HalfU = FMath::Max(HalfU, FMath::Abs(T.AlongEdge(P)) + Leg.WheelRadiusCm + 25.0);
			}
		}
	}
	NearDepth = FMath::Min(NearDepth, 400.0);
	HalfU = FMath::Min(HalfU, 250.0);
	const double FarDepth = FMath::Clamp(T.FarDepthCm > 0.0f ? T.FarDepthCm : Tuning.FarFitDepthCm, 20.0f, 200.0f);
	const double Along0 = T.AlongEdge(E);
	auto		 At = [&](double Ucm, double Dcm, const FRammsCurbPlane& Plane, double Lift = 0.4) {
		const FVector2D XY = E + U * (Ucm - Along0) + N * Dcm;
		return FVector(XY, Plane.HeightAt(XY) + Lift);
	};
	auto Grid = [&](double D0, double D1, const FRammsCurbPlane& Plane, const FColor& Colour) {
		const double Step = 20.0;
		for (double D = D0; D <= D1 + 0.01; D += Step)
		{
			DrawDebugLine(World, At(-HalfU, D, Plane), At(HalfU, D, Plane), Colour, false, -1.0f, WorldDepth, 0.0f);
		}
		for (double Ucm = -HalfU; Ucm <= HalfU + 0.01; Ucm += Step)
		{
			DrawDebugLine(World, At(Ucm, D0, Plane), At(Ucm, D1, Plane), Colour, false, -1.0f, WorldDepth, 0.0f);
		}
	};
	Grid(-NearDepth, 0.0, T.Near, NearGridColour);
	Grid(0.0, FarDepth, T.Far, FarGridColour);

	// The edge: the face's foot on the near plane and its top on the far one,
	// joined every 20 cm; the arrow points across it, near side to far.
	DrawDebugLine(World, At(-HalfU, 0.0, T.Near, 0.8), At(HalfU, 0.0, T.Near, 0.8), EdgeColour, false, -1.0f, OnTop, 2.0f);
	DrawDebugLine(World, At(-HalfU, 0.0, T.Far, 0.8), At(HalfU, 0.0, T.Far, 0.8), EdgeColour, false, -1.0f, OnTop, 2.0f);
	for (double Ucm = -HalfU; Ucm <= HalfU + 0.01; Ucm += 20.0)
	{
		DrawDebugLine(World, At(Ucm, 0.0, T.Near, 0.8), At(Ucm, 0.0, T.Far, 0.8), EdgeColour, false, -1.0f, WorldDepth, 0.0f);
	}
	DrawDebugDirectionalArrow(World, At(0.0, 0.0, T.Far, 2.0), At(0.0, 45.0, T.Far, 2.0), 12.0f, EdgeColour, false, -1.0f, OnTop, 2.0f);
	if (T.bFarDepthObserved && T.FarDepthCm > 0.0f)
	{
		DrawDebugLine(World, At(-HalfU, FarDepth, T.Far, 0.8), At(HalfU, FarDepth, T.Far, 0.8), FarColour, false, -1.0f, OnTop, 2.0f);
	}

	if (DebugView.bLabels)
	{
		const FVector Top = At(0.0, 0.0, T.Far, 0.0);
		Label(*DebugState, Top + FVector(0.0, 0.0, 70.0),
			FString::Printf(TEXT("step %+.1f cm (%.1f..%.1f across the robot), met %.1f deg off square"), T.StepHeightCm,
				T.StepHeightRangeCm.X, T.StepHeightRangeCm.Y, T.ApproachAngleDeg),
			EdgeColour);
		Label(*DebugState, Top + FVector(0.0, 0.0, 55.0),
			FString::Printf(TEXT("edge: straight to %.2f cm  |  far side %.0f cm deep%s"), T.EdgeFitResidualCm, T.FarDepthCm,
				T.bFarDepthObserved ? TEXT(" (to a second edge)") : TEXT(" (as far as seen)")));
		Label(*DebugState, At(0.0, -0.5 * NearDepth, T.Near, 25.0),
			FString::Printf(TEXT("near plane: slope %.1f deg, fit %.2f cm rms over %d samples"), T.Near.SlopeDeg(), T.Near.FitRmsCm,
				T.Near.Samples),
			NearColour);
		Label(*DebugState, At(0.0, 0.5 * FarDepth, T.Far, 25.0),
			FString::Printf(TEXT("far plane: slope %.1f deg, fit %.2f cm rms over %d samples"), T.Far.SlopeDeg(), T.Far.FitRmsCm,
				T.Far.Samples),
			FarColour);
		if ((IsNegotiating() || bStopping) && Level)
		{
			const FVector2D Bias = RammsCurb::FromLib(Level->get_bias());
			Label(*DebugState, Top + FVector(0.0, 0.0, 40.0),
				FString::Printf(TEXT("re-fit by the probes: near %+.1f cm, far %+.1f cm"), Bias.X, Bias.Y));
		}
	}
}

void URammsCurbNegotiationController::DrawDebugPlan(const UWorld* World) const
{
	const bool bRunning = bPerWheelCrossing && Executor && Executor->is_running();
	if (!bRunning)
	{
		if (DebugView.bLabels && IsNegotiating())
		{
			const FString What = bAwaitingPlan ? FString(TEXT("plan: being made"))
				: bPerWheelCrossing			   ? FString(TEXT("plan: none running"))
											   : FString(TEXT("plan: the per-axle gait's plan is not drawn"));
			Label(*DebugState, ChassisOriginWorld + FVector(0.0, 0.0, 120.0), What);
		}
		return;
	}
	const rammp::curb::CurbSchedule&		   Plan = Executor->get_plan();
	// (Backing out, the plan's own: its near surface is the one the robot was on its way to.)
	const FRammsCurbTerrain					   T = ActiveTerrain.bValid && !IsBackingOut() ? ActiveTerrain : RammsCurb::FromLib(Plan.terrain);
	const double							   SNow = Executor->get_s();
	const FVector2D							   H = RammsCurb::FromLib(Plan.heading);
	const std::vector<rammp::curb::ExecWheel>& Wheels = Executor->get_wheels();
	auto									   OriginAt = [&Plan, &H](double S) { return RammsCurb::FromLib(Plan.origin) + H * S; };

	// The chassis origin's planned path, coloured by the speed planned along it
	// against the floor; a planned stop as a post.
	const float						   Floor = static_cast<float>(FMath::Max(Plan.v_floor, 0.1));
	const rammp::curb::ScheduleSample* Prev = nullptr;
	for (int32 k = 0; k < Plan.samples.size(); k += 4)
	{
		const rammp::curb::ScheduleSample& Smp = Plan.samples[k];
		if (Prev)
		{
			const FColor Colour = Smp.stop || Smp.v < 0.01 ? BadColour
				: Smp.v < Floor - 0.01					   ? WarnColour
				: Smp.v < 1.5f * Floor					   ? EdgeColour
														   : GoodColour;
			DrawDebugLine(World, FVector(OriginAt(Prev->s), Prev->b), FVector(OriginAt(Smp.s), Smp.b), Colour, false, -1.0f, OnTop, 2.5f);
		}
		if (Smp.stop)
		{
			DrawDebugLine(World, FVector(OriginAt(Smp.s), Smp.b), FVector(OriginAt(Smp.s), Smp.b + 25.0), BadColour, false, -1.0f, OnTop, 3.0f);
			if (DebugView.bLabels)
			{
				Label(*DebugState, FVector(OriginAt(Smp.s), Smp.b + 30.0), FString::Printf(TEXT("stop %.1f s"), Smp.dwell_seconds), BadColour);
			}
		}
		Prev = &Smp;
	}
	if (const rammp::curb::ScheduleSample* Here = Plan.sample_at(SNow))
	{
		DrawDebugSphere(World, FVector(OriginAt(SNow), Here->b), 3.0f, 8, FColor::White, false, -1.0f, OnTop, 1.0f);
	}
	// Where the plan tilts the base: a band over the path.
	if (Plan.tilt_range_cm.y() > Plan.tilt_range_cm.x())
	{
		const rammp::curb::ScheduleSample* A = Plan.sample_at(Plan.tilt_range_cm.x());
		const rammp::curb::ScheduleSample* B = Plan.sample_at(Plan.tilt_range_cm.y());
		if (A && B)
		{
			const FVector PA(OriginAt(A->s), A->b + 12.0), PB(OriginAt(B->s), B->b + 12.0);
			DrawDebugLine(World, PA, PB, PlannedColour, false, -1.0f, OnTop, 4.0f);
			if (DebugView.bLabels)
			{
				Label(*DebugState, 0.5 * (PA + PB) + FVector(0.0, 0.0, 10.0),
					FString::Printf(TEXT("planned tilt: pitch %.1f, roll %.1f deg (at most %.1f)"), Plan.planned_tilt_deg.x(),
						Plan.planned_tilt_deg.y(), Plan.planned_max_tilt_deg),
					PlannedColour);
			}
		}
	}

	// Each wheel: its keep-off window over the edge (where its tyre must not
	// touch), drawn on the terrain along its track, the height it is carried
	// over it at, and where it lifts and lands.
	const double CosA = FVector2D::DotProduct(H, T.EdgeNormal);
	for (const rammp::curb::WheelPlan& W : Plan.wheels)
	{
		const int32 i = W.leg;
		if (!Legs.IsValidIndex(i) || !LegState.IsValidIndex(i) || !LegState[i].bHasWorld || CosA < 0.2)
		{
			continue;
		}
		const FColor	Colour = WheelColour(i);
		const FVector2D P0(LegState[i].WheelWorld.X, LegState[i].WheelWorld.Y);
		const double	D0 = T.DistancePastEdge(P0);
		auto			TrackAt = [&](double D) { return P0 + H * ((D - D0) / CosA); };
		auto			Ground = [&](double D, double Lift) {
			   const FVector2D XY = TrackAt(D);
			   return FVector(XY, T.SurfaceAt(XY) + Lift);
		};
		const double DUp = FMath::Min(W.d_up, 0.0), DDown = FMath::Max(W.d_down, 0.0);
		DrawDebugLine(World, Ground(DUp, 1.0), FVector(TrackAt(0.0), T.Near.HeightAt(TrackAt(0.0)) + 1.0), Colour, false, -1.0f, OnTop, 3.0f);
		DrawDebugLine(World, FVector(TrackAt(0.0), T.Near.HeightAt(TrackAt(0.0)) + 1.0), FVector(TrackAt(0.0), T.Far.HeightAt(TrackAt(0.0)) + 1.0),
			Colour, false, -1.0f, OnTop, 3.0f);
		DrawDebugLine(World, FVector(TrackAt(0.0), T.Far.HeightAt(TrackAt(0.0)) + 1.0), Ground(DDown, 1.0), Colour, false, -1.0f, OnTop, 3.0f);
		if (rammp::has(Wheels, i) && Wheels[i].z_top > 0.0)
		{
			// The tyre's bottom at the height the lifted wheel is carried to.
			const double  Bottom = Wheels[i].z_top - Legs[i].WheelRadiusCm;
			const FVector A(TrackAt(DUp), Bottom), B(TrackAt(DDown), Bottom);
			DrawDebugLine(World, A, B, Colour, false, -1.0f, WorldDepth, 1.0f);
			DrawDebugLine(World, A, Ground(DUp, 1.0), Colour, false, -1.0f, WorldDepth, 0.0f);
			DrawDebugLine(World, B, Ground(DDown, 1.0), Colour, false, -1.0f, WorldDepth, 0.0f);
		}
		// Lift and landing, where the chassis' travel puts this wheel then.
		const FVector2D Lift = P0 + H * (W.s_lift_start - SNow);
		const FVector2D Land = P0 + H * (W.s_land - SNow);
		const double	ZLift = T.SurfaceAt(Lift), ZLand = T.SurfaceAt(Land);
		DrawDebugDirectionalArrow(World, FVector(Lift, ZLift + 1.0), FVector(Lift, ZLift + 16.0), 6.0f, Colour, false, -1.0f, OnTop, 2.0f);
		DrawDebugDirectionalArrow(World, FVector(Land, ZLand + 16.0), FVector(Land, ZLand + 1.0), 6.0f, Colour, false, -1.0f, OnTop, 2.0f);
		if (DebugView.bLabels)
		{
			const FString Name = ShortLegName(Legs[i].Name);
			Label(*DebugState, FVector(Lift, ZLift + 20.0), FString::Printf(TEXT("%s lift"), *Name), Colour);
			Label(*DebugState, FVector(Land, ZLand + 20.0), FString::Printf(TEXT("%s land"), *Name), Colour);
		}
	}

	if (DebugView.bLabels)
	{
		Label(*DebugState, ChassisOriginWorld + FVector(0.0, 0.0, 135.0),
			FString::Printf(TEXT("plan: %s, %.1f s, floor %.1f cm/s, %d planned stop%s, margin at least %.1f cm"),
				*RammsCurb::FromLib(rammp::curb::plan_class_name(Plan.plan_class)), Plan.planned_crossing_seconds, Plan.v_floor, Plan.planned_stops,
				Plan.planned_stops == 1 ? TEXT("") : TEXT("s"), Plan.min_margin));
	}
}

void URammsCurbNegotiationController::DrawDebugRobot(const UWorld* World) const
{
	URammsRobotBaseComponent* Base = EnsureBase();
	if (!Base)
	{
		return;
	}
	const bool						bRunning = bPerWheelCrossing && Executor && Executor->is_running() && Executor->get_wheels().size() == Legs.Num();
	const bool					   bFresh = (IsNegotiating() || bStopping) && LegState.Num() == Legs.Num();
	const rammp::curb::ChassisFrame Frame{ RammsCurb::ToLib(ChassisOriginWorld), RammsCurb::ToLib(ChassisAxisX), RammsCurb::ToLib(ChassisAxisY), RammsCurb::ToLib(ChassisAxisZ) };

	// The chassis: where it is and which way it faces, crossing or not.
	FVector	  Centre = FVector::ZeroVector;
	int32	  NC = 0;
	FVector2D PitchRoll(MeasuredPitchDeg, MeasuredRollDeg);
	FVector	  Forward = ChassisAxisX;
	if (bFresh)
	{
		Centre = ChassisOriginWorld;
		NC = 1;
	}
	else
	{
		for (const FRammsCurbLeg& Leg : Legs)
		{
			FTransform Xf;
			if (Base->GetMotorTransform(Leg.Wheel.MotorId, Xf))
			{
				Centre += Xf.GetLocation();
				++NC;
			}
		}
		FVector2D C, F;
		if (LocateChassis(C, F))
		{
			Forward = FVector(F.X, F.Y, 0.0);
		}
		MeasureDebugAttitude(PitchRoll);
	}
	if (NC == 0)
	{
		return;
	}
	Centre /= NC;

	// Each wheel: a ring in its state's colour; while crossing, its commanded
	// centre (a dot) tied to the measured one, and why a lift waits.
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const FRammsCurbLeg& Leg = Legs[i];
		FTransform			 Xf;
		if (!Base->GetMotorTransform(Leg.Wheel.MotorId, Xf))
		{
			continue;
		}
		const FVector Wheel = Xf.GetLocation();
		FColor		  Colour(200, 200, 200);
		FString		  Text = ShortLegName(Leg.Name);
		if (bRunning)
		{
			const rammp::curb::ExecWheel& W = Executor->get_wheels()[i];
			Colour = StateColour(RammsCurb::FromLib(W.state));
			Text += FString::Printf(TEXT(" %s  d %+.1f  gap %.1f cm"), *RammsCurb::FromLib(rammp::curb::wheel_state_name(W.state)), Way() * W.past_edge_cm, W.bottom_cm);
			if (W.blocked && !W.blocked_why.empty())
			{
				Text += FString::Printf(TEXT("\nwaits: %s"), *RammsCurb::FromLib(W.blocked_why));
			}
		}
		const FVector Axle = FVector::CrossProduct(FVector::UpVector, Forward.GetSafeNormal2D());
		DrawDebugCircle(World, Wheel, Leg.WheelRadiusCm, 24, Colour, false, -1.0f, OnTop, 2.0f, Forward.GetSafeNormal2D(), FVector::UpVector,
			false);
		DrawDebugLine(World, Wheel - Axle * 0.5f * Leg.TyreWidthCm, Wheel + Axle * 0.5f * Leg.TyreWidthCm, Colour, false, -1.0f, OnTop, 1.0f);
		if (bFresh && LegState.IsValidIndex(i))
		{
			const FLegState& L = LegState[i];
			const float		 X = L.FiveBar ? L.CmdX : L.ModelX;
			const FVector	 Cmd = RammsCurb::FromLib(Frame.to_world(RammsCurb::ToLib(FVector(X, Leg.Wheel.Position.Y, L.CmdZ))));
			DrawDebugPoint(World, Cmd, 7.0f, FColor::White, false, -1.0f, OnTop);
			DrawDebugLine(World, Cmd, Wheel, FColor::White, false, -1.0f, OnTop, 1.0f);
		}
		if (DebugView.bLabels)
		{
			Label(*DebugState, Wheel + FVector(0.0, 0.0, Leg.WheelRadiusCm + 12.0), Text, Colour);
		}
	}

	// Stability: the support polygon -- the contacts of the wheels carrying the
	// robot -- and the centre of mass over it, as the crossing measures them
	// (seat and rider where the seat is), or measured afresh while none runs
	// (ReadDebugStability); and, where asked, the physics' own beside them.
	const RammsCurb::FStabilityReading& R = DebugState->Stability;
	if (R.bValid && R.Contacts.size() == Legs.Num() && R.Support.Num() == Legs.Num())
	{
		TArray<FVector>	  Contacts;
		TArray<FVector2D> Flat;
		double			  MeanZ = 0.0;
		for (int32 i = 0; i < Legs.Num(); ++i)
		{
			if (R.Support[i])
			{
				Contacts.Add(RammsCurb::FromLib(R.Contacts[i]));
				Flat.Add(FVector2D(R.Contacts[i].x(), R.Contacts[i].y()));
				MeanZ += R.Contacts[i].z();
			}
		}
		MeanZ /= FMath::Max(1, Contacts.Num());
		const TArray<int32> Hull = RammsCurb::ConvexHull2D(Flat);
		for (int32 k = 0; k < Hull.Num(); ++k)
		{
			const FVector& A = Contacts[Hull[k]];
			const FVector& B = Contacts[Hull[(k + 1) % Hull.Num()]];
			DrawDebugLine(World, A + FVector(0, 0, 1), B + FVector(0, 0, 1), FColor::White, false, -1.0f, OnTop, 2.0f);
		}
		for (const FVector& C : Contacts)
		{
			DrawDebugPoint(World, C + FVector(0, 0, 1), 8.0f, FColor::White, false, -1.0f, OnTop);
		}
		const rammp::curb::PoseMargin& M = R.Margin;
		const float					   Margin = static_cast<float>(M.dynamic_cm);
		const FColor				  MarginColour = Margin > 5.0f ? GoodColour : (Margin > 0.0f ? WarnColour : BadColour);
		const FVector				   Com = RammsCurb::FromLib(M.center_of_mass);
		DrawDebugSphere(World, Com, 4.0f, 10, MarginColour, false, -1.0f, OnTop, 1.5f);
		DrawDebugLine(World, Com, FVector(Com.X, Com.Y, MeanZ + 1.0), MarginColour, false, -1.0f, OnTop, 1.0f);
		DrawDebugPoint(World, FVector(Com.X, Com.Y, MeanZ + 1.0), 10.0f, MarginColour, false, -1.0f, OnTop);
		if (DebugView.bLabels)
		{
			const rammp::curb::ExecDiag* D = bRunning ? &Executor->get_diag() : nullptr;
			FString						 Text = FString::Printf(TEXT("centre of mass (model%s): margin %.1f cm standing, %.1f braking or speeding up at %.0f / %.0f cm/s^2"),
				 R.Seat.valid ? *FString::Printf(TEXT(", seat at %+.0f, %.0f cm"), R.Seat.pivot.x(), R.Seat.pivot.y()) : TEXT(""), M.static_cm, M.dynamic_cm,
									 R.Deceleration, R.Acceleration);
			if (D)
			{
				Text += D->plan_margin ? FString::Printf(TEXT(" (plan %.1f)"), D->plan_margin_cm) : FString(TEXT(" (plan: none in the level-in)"));
			}
			Label(*DebugState, Com + FVector(0.0, 0.0, 18.0), Text, MarginColour);
		}
	}
	else if (DebugView.bLabels && !bFresh && DebugState->bIdleModelTried && !DebugState->bIdleModel)
	{
		// (Its own measure has no model to measure with: why, where the centre of mass would be.)
		Label(*DebugState, Centre + FVector(0.0, 0.0, 60.0), FString::Printf(TEXT("centre of mass: no model of the robot to measure it with (%s)"), *DebugState->IdleModelWhy),
			BadColour);
	}
	const RammsCurb::FPhysicsStability& P = DebugState->Physics;
	if (P.bCentreOfMass && RammsCurb::WantsPhysicsCentreOfMass())
	{
		// Its centre of mass; and, where something bears (P.bValid), the points, their hull, the line down to them and
		// the margins. With nothing bearing (in the air off a curb, the first frames after a spawn or a reset) there
		// is no support to measure against: the sphere alone, and "none".
		const FColor  PhysicsColour = RammsCurb::ViewColours::Physics;
		const FVector Com = P.CentreOfMass;
		DrawDebugSphere(World, Com, 3.0f, 8, PhysicsColour, false, -1.0f, OnTop, 1.0f);
		if (P.bValid)
		{
			TArray<FVector2D> Flat;
			double			  MeanZ = 0.0;
			for (const FVector& Pt : P.Points)
			{
				Flat.Add(FVector2D(Pt.X, Pt.Y));
				MeanZ += Pt.Z;
				DrawDebugPoint(World, Pt + FVector(0, 0, 1.5), 6.0f, PhysicsColour, false, -1.0f, OnTop);
			}
			MeanZ /= P.Points.Num();
			const TArray<int32> Hull = RammsCurb::ConvexHull2D(Flat);
			for (int32 k = 0; k < Hull.Num(); ++k)
			{
				DrawDebugLine(World, P.Points[Hull[k]] + FVector(0, 0, 1.5), P.Points[Hull[(k + 1) % Hull.Num()]] + FVector(0, 0, 1.5), PhysicsColour, false, -1.0f, OnTop,
					1.0f);
			}
			DrawDebugLine(World, Com, FVector(Com.X, Com.Y, MeanZ + 1.5), PhysicsColour, false, -1.0f, OnTop, 1.0f);
			DrawDebugPoint(World, FVector(Com.X, Com.Y, MeanZ + 1.5), 8.0f, PhysicsColour, false, -1.0f, OnTop);
		}
		if (DebugView.bLabels)
		{
			FString Text = P.bValid ? FString::Printf(TEXT("centre of mass (physics, %.0f kg): margin %.1f cm standing, %.1f braking or speeding up, over %d bearing"), P.MassKg,
							   P.Margin.static_cm, P.Margin.dynamic_cm, P.Margin.support)
									: FString::Printf(TEXT("centre of mass (physics, %.0f kg): margin none, nothing bears %.0f%% of the weight"), P.MassKg,
										100.0 * RammsCurb::PhysicsBearShare);
			if (R.bValid)
			{
				const FVector Off = RammsCurb::ToChassis(R.Frame, RammsCurb::FromLib(R.Margin.center_of_mass)) - RammsCurb::ToChassis(R.Frame, Com);
				Text += FString::Printf(TEXT("\nthe model's is %+.1f fore, %+.1f right, %+.1f up of it (cm)"), Off.X, Off.Y, Off.Z);
			}
			Label(*DebugState, Com - FVector(0.0, 0.0, 14.0), Text, PhysicsColour);
		}
	}

	// The base's attitude: straight up (white), measured (cyan), planned
	// (magenta).
	const FVector Up0 = Centre + FVector(0.0, 0.0, 30.0);
	DrawDebugLine(World, Up0, Up0 + FVector(0.0, 0.0, 60.0), FColor(150, 150, 150), false, -1.0f, OnTop, 1.0f);
	DrawDebugDirectionalArrow(World, Up0, Up0 + UpFor(Forward, PitchRoll.X, PitchRoll.Y) * 60.0, 8.0f, MeasuredColour, false, -1.0f, OnTop, 2.0f);
	FString Attitude = FString::Printf(TEXT("pitch %+.1f  roll %+.1f deg"), PitchRoll.X, PitchRoll.Y);
	if (bRunning)
	{
		const FVector2D Planned = RammsCurb::FromLib(Executor->get_planned_attitude());
		DrawDebugDirectionalArrow(World, Up0, Up0 + UpFor(Forward, Planned.X, Planned.Y) * 60.0, 8.0f, PlannedColour, false, -1.0f, OnTop, 2.0f);
		Attitude += FString::Printf(TEXT("  (plan %+.1f, %+.1f)"), Planned.X, Planned.Y);
	}

	if (DebugView.bLabels)
	{
		FString Lines = FString::Printf(TEXT("curb: %s"), *Status);
		if (bRunning)
		{
			const rammp::curb::ExecDiag& D = Executor->get_diag();
			Lines += FString::Printf(TEXT("\n%s  S %.0f cm  %.1f s"), *RammsCurb::FromLib(rammp::curb::exec_phase_name(Executor->get_phase())), Executor->get_s(),
				Executor->get_elapsed());
			Lines += FString::Printf(TEXT("\nspeed %.1f / %.1f cm/s, set by %s"),
				Telemetry && Telemetry->motion.is_full() ? Telemetry->motion.get_speed() : 0.0f, DriveSpeed, *RammsCurb::FromLib(rammp::curb::exec_term_name(D.target_by)));
		}
		Lines += TEXT("\n") + Attitude;
		Label(*DebugState, Up0 + FVector(0.0, 0.0, 75.0), Lines);
	}
}

// --- the colour key and the graphs: a HUD panel, or over the viewport ------------------
//
// Drawn as RAMMP Gen1's are (RammsCurbScope): into the panel the HUD hosts
// (IRammsHUDPanelProvider), or, with no HUD to host it, straight over the game
// viewport (UDebugDrawService's canvas).

void URammsCurbNegotiationController::UpdateDebugLabelOverlay(bool bWanted)
{
	if (DebugState)
	{
		RammsCurb::UpdateLabelOverlay(*DebugState, *this, bWanted);
	}
}

bool URammsCurbNegotiationController::WantsDebugKey() const
{
	return DebugView.bLabels
		&& (DebugView.Sensing != ERammsCurbSensingView::Off || DebugView.bTerrain || DebugView.bPlan || DebugView.bRobot);
}

void URammsCurbNegotiationController::GetHUDPanels(TArray<FRammsHUDPanelDesc>& OutPanels) const
{
	if (!DebugState)
	{
		return;
	}
	const TWeakObjectPtr<const URammsCurbNegotiationController> Self(this);
	RammsCurb::AddScopePanel(
		OutPanels, *this, *DebugState,
		[Self](const RammsCurb::FDebugPainter& P, float Width, float Height, bool bDraw) {
			const URammsCurbNegotiationController* C = Self.Get();
			return C ? C->PaintDebugPanel(P, Width, Height, bDraw) : 0.0f;
		},
		// Shown while it has something to show: the graphs, or the colour key of
		// a layer drawn in the world.
		[Self]() {
			const URammsCurbNegotiationController* C = Self.Get();
			return C && (C->DebugView.bGraphs || C->WantsDebugKey());
		});
}

float URammsCurbNegotiationController::PaintDebugPanel(const RammsCurb::FDebugPainter& P, float Width, float Height, bool bDraw) const
{
	if (!DebugState)
	{
		return 0.0f;
	}
	using RammsCurb::FGraphLine;
	using RammsCurb::FGraphMark;
	using RammsCurb::FKeyRow;
	float		Y = 0.0f;
	const float X = 0.0f;
	if (WantsDebugKey())
	{
		TArray<FKeyRow> Rows;
		if (DebugView.Sensing != ERammsCurbSensingView::Off || DebugView.bTerrain)
		{
			Rows.Add({ TEXT("scan, planes"), { { NearColour, TEXT("near") }, { FarColour, TEXT("far") }, { OffColour, TEXT("neither") }, { UnfittedColour, TEXT("no curb") }, { MissColour, TEXT("no hit") }, { EdgeColour, TEXT("edge") } } });
		}
		if (DebugView.Sensing != ERammsCurbSensingView::Off)
		{
			Rows.Add({ TEXT("probes vs plan"), { { GoodColour, TEXT("1 cm") }, { WarnColour, FString::Printf(TEXT("%.1f cm"), Tuning.TerrainMismatchCm) }, { BadColour, TEXT("beyond") } } });
		}
		if (DebugView.bPlan)
		{
			Rows.Add({ TEXT("planned speed"), { { GoodColour, TEXT("1.5x floor") }, { EdgeColour, TEXT("above floor") }, { WarnColour, TEXT("below") }, { BadColour, TEXT("stop") }, { PlannedColour, TEXT("tilt") } } });
		}
		if (DebugView.bRobot)
		{
			Rows.Add({ TEXT("wheels"), { { StateColour(ERammsCurbWheelState::Planted), TEXT("planted") }, { StateColour(ERammsCurbWheelState::Lifting), TEXT("lifting") }, { StateColour(ERammsCurbWheelState::Clear), TEXT("clear") }, { StateColour(ERammsCurbWheelState::Planting), TEXT("planting") }, { StateColour(ERammsCurbWheelState::Loading), TEXT("loading") }, { StateColour(ERammsCurbWheelState::Held), TEXT("held/idle") } } });
			Rows.Add({ TEXT("up"), { { MeasuredColour, TEXT("measured") }, { PlannedColour, TEXT("planned") }, { FColor::White, TEXT("commanded wheel, support") } } });
			TArray<RammsCurb::FKeyChip> Com = { { GoodColour, TEXT("model, margin 5 cm on") }, { WarnColour, TEXT("0-5") }, { BadColour, TEXT("outside") } };
			if (RammsCurb::WantsPhysicsCentreOfMass())
			{
				Com.Add({ RammsCurb::ViewColours::Physics, TEXT("physics, what bears") });
			}
			Rows.Add({ TEXT("centre of mass"), Com });
		}
		Y += RammsCurb::DrawKey(P, X, Y, Width, Rows, bDraw) + 4.0f;
	}
	if (DebugView.bGraphs)
	{
		using RammsCurb::EGraphSeries;
		const float Row = P.LineHeight + 2.0f, Gap = 8.0f;
		// Three charts share whatever height the panel is given (64 each by
		// default).
		const float H = Height > 0.0f ? FMath::Clamp((Height - Y - 3.0f * (Row + Gap)) / 3.0f, 36.0f, 400.0f) : 64.0f;
		if (bDraw)
		{
			const TArray<RammsCurb::FDebugGraphSample>& Samples = DebugState->Graph;
			const double								Span = DebugView.GraphSeconds;
			const double								TTo = Samples.Num() > 0 ? Samples.Last().T : 0.0;
			const double								TFrom = TTo - Span;
			const FLinearColor							Meas(MeasuredColour), Planned(PlannedColour), Cmd(FLinearColor::White), Lim(BadColour), Flo(WarnColour);
			const FString								SpanText = FString::Printf(TEXT("last %.0f s"), Span);
			P.Text(X + Width - P.Width(SpanText), Y, SpanText, FLinearColor(0.5f, 0.55f, 0.6f));
			float			 G = Y;
			const FGraphLine SpeedLines[] = { { EGraphSeries::Speed, Meas, TEXT("chassis") }, { EGraphSeries::RiderSpeed, FLinearColor(RiderColour), TEXT("rider") },
				{ EGraphSeries::SpeedCommand, Cmd, TEXT("commanded") }, { EGraphSeries::SpeedFloor, Flo, TEXT("floor"), true } };
			const FGraphMark Zero[] = { { 0.0f, FLinearColor(0.4f, 0.4f, 0.45f) } };
			G = RammsCurb::DrawGraph(P, X, G, Width, H, TEXT("ground speed (rider: at the seat)"), Samples, TFrom, Span, SpeedLines, Zero, 10.0f, TEXT("cm/s")) + Gap;
			const FGraphLine TiltLines[] = { { EGraphSeries::Tilt, Meas, TEXT("measured") }, { EGraphSeries::TiltPlanned, Planned, TEXT("planned") } };
			const FGraphMark TiltMarks[] = { { 0.0f, FLinearColor(0.4f, 0.4f, 0.45f) }, { Tuning.MaxPlannedTiltDeg, Lim } };
			G = RammsCurb::DrawGraph(P, X, G, Width, H, TEXT("base tilt (deg, limit dashed)"), Samples, TFrom, Span, TiltLines, TiltMarks, 2.0f, TEXT("deg")) + Gap;
			// (Braking or speeding up at the crossing's accelerations, the measured from the model with the seat where it
			// is, the planned with it where it is planned; the physics' from its own centre of mass and what bears.)
			const FGraphLine					MarginLines[] = { { EGraphSeries::Margin, Meas, TEXT("measured") }, { EGraphSeries::MarginPlanned, Planned, TEXT("planned") },
								   { EGraphSeries::MarginPhysics, FLinearColor(RammsCurb::ViewColours::Physics), TEXT("physics") } };
			const FGraphMark MarginMarks[] = { { 0.0f, Lim } };
			const RammsCurb::FStabilityReading& R = DebugState->Stability;
			const FString						MarginTitle = R.bValid ? FString::Printf(TEXT("stability margin, braking / speeding up at %.0f / %.0f cm/s^2 (cm)"), R.Deceleration, R.Acceleration)
																	   : FString(TEXT("stability margin, braking or speeding up (cm)"));
			RammsCurb::DrawGraph(P, X, G, Width, H, *MarginTitle, Samples, TFrom, Span, MarginLines, MarginMarks, 10.0f, TEXT("cm"));
		}
		Y += 3.0f * (Row + H + Gap);
	}
	return Y;
}

void URammsCurbNegotiationController::DrawDebugOverlay(UCanvas* Canvas, APlayerController* Player)
{
	if (!DebugState)
	{
		return;
	}
	RammsCurb::DrawScopeOverlay(*DebugState, *this, Canvas, Player, DebugView.bLabels, DebugView.bGraphs || WantsDebugKey(),
		DebugView.OverlayAnchor, [this](const RammsCurb::FDebugPainter& P, float Width, float Height, bool bDraw) {
			return PaintDebugPanel(P, Width, Height, bDraw);
		});
}
