// Copyright Epic Games, Inc. All Rights Reserved.

// The curb planner's and executor's library as the controllers have it (Private/Curb/RammsCurbLibrary.h): every field a robot's
// Blueprint or a saved run has reaches the library's own, and back; its settings are console variables; and its work is done on the
// engine's threads. What the library does is tested where it is: https://github.com/rammp-org/rammp-mobility.

#include "Curb/RammsCurbLibrary.h"
#include "HAL/IConsoleManager.h"
#include "Misc/AutomationTest.h"
#include "RammsCurbNegotiationController.h"
#include "UObject/UnrealType.h"

THIRD_PARTY_INCLUDES_START
#include "rammp_support/setting.hpp"
#include "rammp_support/workers.hpp"
THIRD_PARTY_INCLUDES_END

#include <atomic>

#if WITH_DEV_AUTOMATION_TESTS

namespace RammsCurbLibraryTests
{
	using RammsCurb::FromLib;
	using RammsCurb::ToLib;

	// Every field, its name here and in the library.
	// clang-format off
	#define RAMMS_CURB_TUNING(X) \
		X(Gait, gait) X(MinSpeedFraction, min_speed_fraction) X(LegAcceleration, leg_acceleration) X(LiftEaseSeconds, lift_ease_seconds) \
		X(bAllowSlowCrossing, allow_slow_crossing) X(bPrespinLiftedWheels, prespin_lifted_wheels) X(bPlantOnHold, plant_on_hold) \
		X(DriveSpeed, drive_speed) X(OverlapSpeedFraction, overlap_speed_fraction) X(Acceleration, acceleration) X(Deceleration, deceleration) \
		X(BrakingDeceleration, braking_deceleration) X(CrossingSpeedRatio, crossing_speed_ratio) X(SpeedSmoothingCm, speed_smoothing_cm) \
		X(HeadingGain, heading_gain) X(CrossTrackGainDegPerCm, cross_track_gain_deg_per_cm) X(MaxCrossTrackSteerDeg, max_cross_track_steer_deg) \
		X(bAllowPlannedStop, allow_planned_stop) X(LegSpeed, leg_speed) X(BaseHeightSpeed, base_height_speed) \
		X(CenterShiftSpeed, center_shift_speed) X(SteerOutDegPerSec, steer_out_deg_per_sec) \
		X(SteerOutAccelDegPerSec2, steer_out_accel_deg_per_sec2) X(SettleTolerance, settle_tolerance) X(PlantPreload, plant_preload) \
		X(TouchdownSpeed, touchdown_speed) X(MainWheelPreload, main_wheel_preload) X(ServoLagSeconds, servo_lag_seconds) \
		X(LegRangeMargin, leg_range_margin) X(SwingClearance, swing_clearance) X(ChassisUnderside, chassis_underside) \
		X(ChassisClearance, chassis_clearance) X(FaceMargin, face_margin) X(EdgeMargin, edge_margin) X(LandingOverlap, landing_overlap) \
		X(DropClearance, drop_clearance) X(PrepareDistance, prepare_distance) X(FinishClearance, finish_clearance) \
		X(ChassisHalfExtent, chassis_half_extent) X(CenterOfMass, center_of_mass) X(RobotMassKg, robot_mass_kg) X(CenterOfMassX, center_of_mass_x) \
		X(StabilityMargin, stability_margin) X(MinStabilityMargin, min_stability_margin) X(MinLiveStabilityMarginCm, min_live_stability_margin_cm) \
		X(LiftOffMargin, lift_off_margin) X(MaxPlannedTiltDeg, max_planned_tilt_deg) X(TiltRateDegPerSec, tilt_rate_deg_per_sec) \
		X(TiltAccelDegPerSec2, tilt_accel_deg_per_sec2) X(MinCorridorCm, min_corridor_cm) X(AttitudeProportionalGain, attitude_proportional_gain) \
		X(AttitudeIntegralGain, attitude_integral_gain) X(AttitudeDeadbandDeg, attitude_deadband_deg) \
		X(MaxAttitudeCorrectionDeg, max_attitude_correction_deg) X(MaxTiltDeg, max_tilt_deg) X(StepTimeout, step_timeout) \
		X(ApproachTimeout, approach_timeout) X(StallSeconds, stall_seconds) X(LandingToleranceCm, landing_tolerance_cm) \
		X(TerrainMismatchCm, terrain_mismatch_cm) X(AttitudeFaultDeg, attitude_fault_deg) X(DetectRange, detect_range) \
		X(MinStepHeight, min_step_height) X(MaxStepHeight, max_step_height) X(MaxApproachDeg, max_approach_deg) \
		X(MaxSurfaceSlopeDeg, max_surface_slope_deg) X(MaxEdgeResidualCm, max_edge_residual_cm) X(MaxPlaneRmsCm, max_plane_rms_cm) \
		X(MaxPlaneResidualCm, max_plane_residual_cm) X(FarFitDepthCm, far_fit_depth_cm)
	#define RAMMS_CURB_TERRAIN(X) \
		X(bValid, valid) X(EdgePoint, edge_point) X(EdgeDirection, edge_direction) X(EdgeNormal, edge_normal) \
		X(ApproachAngleDeg, approach_angle_deg) X(EdgeFitResidualCm, edge_fit_residual_cm) X(Near, near_side) X(Far, far_side) \
		X(StepHeightCm, step_height_cm) X(StepHeightRangeCm, step_height_range_cm) X(FarDepthCm, far_depth_cm) \
		X(bFarDepthObserved, far_depth_observed)
	#define RAMMS_CURB_PLANE(X) \
		X(Origin, origin) X(Gradient, gradient) X(FitRmsCm, fit_rms_cm) X(FitMaxCm, fit_max_cm) X(Samples, samples)
	#define RAMMS_CURB_LEG(X) \
		X(Name, name) X(Axle, axle) X(Kind, kind) X(FourBar, four_bar) X(Wheel, wheel) X(WheelRadiusCm, wheel_radius_cm) \
		X(TyreWidthCm, tyre_width_cm) X(ContactWidthCm, contact_width_cm) X(Drive, drive) X(MovingMassKg, moving_mass_kg) \
		X(MaxCrankRateRadS, max_crank_rate_rad_s)
	#define RAMMS_CURB_SEAT(X) \
		X(Linkage, linkage) X(PivotBeyondEndpointCm, pivot_beyond_endpoint_cm) X(TiltMotor, tilt_motor) X(TiltAngleSign, tilt_angle_sign) \
		X(MaxPitchDeg, max_pitch_deg) X(MechanismMassKg, mechanism_mass_kg) X(PayloadMassKg, payload_mass_kg) X(PayloadOffsetCm, payload_offset_cm) \
		X(HeightCm, height_cm) X(bHoldRiderHeight, hold_rider_height) X(MinRiderHeightReachCm, min_rider_height_reach_cm) \
		X(bRestoreRiderSeat, restore_rider_seat) X(ShiftSpeedCmS, shift_speed_cm_s) X(AftSpeedUpCmS, aft_speed_up_cm_s) \
		X(ForeSlowDownCmS, fore_slow_down_cm_s) X(ShiftAccelCmS2, shift_accel_cm_s2)
	#define RAMMS_CURB_STICK(X) \
		X(bRequired, required) X(EngageFraction, engage_fraction) X(ReleaseFraction, release_fraction) X(ReleaseSeconds, release_seconds) \
		X(ForwardSectorDeg, forward_sector_deg) X(CancelHoldSeconds, cancel_hold_seconds) X(bBackOut, back_out) \
		X(FinishInPlaceConfirmSeconds, finish_in_place_confirm_seconds)
	#define RAMMS_CURB_PROFILE(X) \
		X(StepHeightCm, step_height_cm) X(EdgeDistanceCm, edge_distance_cm) X(EdgeSkewCm, edge_skew_cm) X(ApproachAngleDeg, approach_angle_deg) \
		X(Terrain, terrain)
	#define RAMMS_CURB_RUN_STATS(X) \
		X(MinCommandedSpeed, min_commanded_speed) X(MinMeasuredSpeed, min_measured_speed) X(SecondsBelowStopSpeed, seconds_below_stop_speed) \
		X(Stops, stops) X(PlannedStops, planned_stops) X(Holds, holds) X(MaxAbsPitchDeg, max_abs_pitch_deg) X(MaxAbsRollDeg, max_abs_roll_deg) \
		X(MaxInclinationDeg, max_inclination_deg) X(MaxAttitudeErrorDeg, max_attitude_error_deg) X(FinalPitchDeg, final_pitch_deg) \
		X(FinalRollDeg, final_roll_deg) X(MinPlannedMarginCm, min_planned_margin_cm) X(MinMeasuredMarginCm, min_measured_margin_cm) \
		X(MinSwingClearanceCm, min_swing_clearance_cm) X(MaxLegErrorCm, max_leg_error_cm) X(PlannedMinSpeed, planned_min_speed) \
		X(PlannedMaxTiltDeg, planned_max_tilt_deg) X(PlannedCrossingSeconds, planned_crossing_seconds) X(CrossingSeconds, crossing_seconds) \
		X(Replans, replans) X(LateralDriftCm, lateral_drift_cm) X(YawChangeDeg, yaw_change_deg) X(SeatHeightCm, seat_height_cm) \
		X(RiderSeatHeightCm, rider_seat_height_cm) X(bSeatLowered, seat_lowered)
	#define RAMMS_CURB_FOUR_BAR(X) \
		X(CrankMotor, crank_motor) X(CrankPivot, crank_pivot) X(CrankArm, crank_arm) X(CrankAngleSign, crank_angle_sign) \
		X(CouplerLength, coupler_length) X(RockerPivot, rocker_pivot) X(RockerPin, rocker_pin) X(RockerAngleSign, rocker_angle_sign) \
		X(WheelOnRocker, wheel_on_rocker) X(WheelOffset, wheel_offset) X(CrankRange, crank_range) X(RockerRange, rocker_range)
	#define RAMMS_CURB_FIVE_BAR(X) \
		X(ProximalMotorA, proximal_motor_a) X(ProximalMotorB, proximal_motor_b) X(PivotA, pivot_a) X(PivotB, pivot_b) \
		X(ProximalLengthA, proximal_length_a) X(DistalLengthA, distal_length_a) X(ProximalLengthB, proximal_length_b) \
		X(DistalLengthB, distal_length_b) X(ZeroDirA, zero_dir_a) X(AngleSignA, angle_sign_a) X(ZeroDirB, zero_dir_b) X(AngleSignB, angle_sign_b) \
		X(bElbowUpA, elbow_up_a) X(bElbowUpB, elbow_up_b) X(DistalRangeA, distal_range_a) X(DistalRangeB, distal_range_b) \
		X(bFlipEndpointSide, flip_endpoint_side) X(TranslationSign, translation_sign)
	#define RAMMS_CURB_WHEEL(X) \
		X(Position, position) X(RollDirectionDeg, roll_direction_deg)
	// clang-format on

	/** Field after field of a struct, each a value no other has, and none a default: halves and eighths, exact in a float. */
	struct FOdd
	{
		float Next = 100.0f;
		float Number() { return Next += 0.125f; }
		void  Set(float& V) { V = Number(); }
		void  Set(double& V) { V = Number(); }
		void  Set(int32& V) { V = static_cast<int32>(Next += 1.0f); }
		void  Set(bool& V) { V = !V; }
		void  Set(FVector2D& V) { V = FVector2D(Number(), Number()); }
		void  Set(FVector& V) { V = FVector(Number(), Number(), Number()); }
		void  Set(FName& V) { V = *FString::Printf(TEXT("name_%d"), static_cast<int32>(8.0f * Number())); }
		void  Set(ERammsCurbGait& V) { V = V == ERammsCurbGait::PerWheel ? ERammsCurbGait::PerAxle : ERammsCurbGait::PerWheel; }
		void  Set(ERammsCurbAxle& V) { V = ERammsCurbAxle::Rear; }
		void  Set(ERammsCurbLegKind& V) { V = V == ERammsCurbLegKind::FourBar ? ERammsCurbLegKind::FiveBar : ERammsCurbLegKind::FourBar; }
		void  Set(ERammsCurbWheelDrive& V) { V = ERammsCurbWheelDrive::Assist; }
		void  Set(FRammsCurbTuning& V)
		{
	#define RAMMS_CURB_SET(Here, There) Set(V.Here);
			RAMMS_CURB_TUNING(RAMMS_CURB_SET)
	#undef RAMMS_CURB_SET
		}
		void Set(FRammsCurbTerrain& V)
		{
	#define RAMMS_CURB_SET(Here, There) Set(V.Here);
			RAMMS_CURB_TERRAIN(RAMMS_CURB_SET)
	#undef RAMMS_CURB_SET
		}
		void Set(FRammsCurbPlane& V)
		{
	#define RAMMS_CURB_SET(Here, There) Set(V.Here);
			RAMMS_CURB_PLANE(RAMMS_CURB_SET)
	#undef RAMMS_CURB_SET
		}
		void Set(FRammsCurbLeg& V)
		{
	#define RAMMS_CURB_SET(Here, There) Set(V.Here);
			RAMMS_CURB_LEG(RAMMS_CURB_SET)
	#undef RAMMS_CURB_SET
		}
		void Set(FRammsCurbSeat& V)
		{
	#define RAMMS_CURB_SET(Here, There) Set(V.Here);
			RAMMS_CURB_SEAT(RAMMS_CURB_SET)
	#undef RAMMS_CURB_SET
		}
		void Set(FRammsCurbStick& V)
		{
	#define RAMMS_CURB_SET(Here, There) Set(V.Here);
			RAMMS_CURB_STICK(RAMMS_CURB_SET)
	#undef RAMMS_CURB_SET
		}
		void Set(FRammsCurbProfile& V)
		{
	#define RAMMS_CURB_SET(Here, There) Set(V.Here);
			RAMMS_CURB_PROFILE(RAMMS_CURB_SET)
	#undef RAMMS_CURB_SET
		}
		void Set(FRammsCurbRunStats& V)
		{
	#define RAMMS_CURB_SET(Here, There) Set(V.Here);
			RAMMS_CURB_RUN_STATS(RAMMS_CURB_SET)
	#undef RAMMS_CURB_SET
		}
		void Set(FRamms4BarLegSpec& V)
		{
	#define RAMMS_CURB_SET(Here, There) Set(V.Here);
			RAMMS_CURB_FOUR_BAR(RAMMS_CURB_SET)
	#undef RAMMS_CURB_SET
		}
		void Set(FRamms5BarLinkageSpec& V)
		{
	#define RAMMS_CURB_SET(Here, There) Set(V.Here);
			RAMMS_CURB_FIVE_BAR(RAMMS_CURB_SET)
	#undef RAMMS_CURB_SET
		}
		void Set(FRammsOmniWheelSpec& V)
		{
	#define RAMMS_CURB_SET(Here, There) Set(V.Here);
			RAMMS_CURB_WHEEL(RAMMS_CURB_SET)
	#undef RAMMS_CURB_SET
		}
	};

	template <typename A, typename B>
	requires std::is_arithmetic_v<A>
	bool Same(const A& Here, const B& There)
	{
		return Here == There;
	}
	bool Same(const FVector2D& Here, const rammp::Vec2d& There)
	{
		return Here == FromLib(There);
	}
	bool Same(const FVector& Here, const rammp::Vec3d& There)
	{
		return Here == FromLib(There);
	}
	bool Same(FName Here, const std::string& There)
	{
		return Here == FName(*FromLib(There));
	}
	template <typename A, typename B>
	requires std::is_enum_v<A>
	bool Same(A Here, B There)
	{
		return static_cast<int32>(Here) == static_cast<int32>(There);
	}
	bool Same(const FRammsCurbPlane& Here, const rammp::curb::Plane& There, FAutomationTestBase* Test = nullptr)
	{
		bool bAll = true;
	#define RAMMS_CURB_SAME(InHere, InThere)                                                                  \
		if (!Same(Here.InHere, There.InThere))                                                                \
		{                                                                                                     \
			bAll = false;                                                                                     \
			if (Test)                                                                                         \
			{                                                                                                 \
				Test->AddError(TEXT("RammsCurbPlane." #InHere " is not what the library's " #InThere " is")); \
			}                                                                                                 \
		}
		RAMMS_CURB_PLANE(RAMMS_CURB_SAME)
	#undef RAMMS_CURB_SAME
		return bAll;
	}
	bool Same(const FRammsCurbTerrain& Here, const rammp::curb::Terrain& There, FAutomationTestBase* Test = nullptr)
	{
		bool bAll = true;
	#define RAMMS_CURB_SAME(InHere, InThere)                                                                    \
		if (!Same(Here.InHere, There.InThere))                                                                  \
		{                                                                                                       \
			bAll = false;                                                                                       \
			if (Test)                                                                                           \
			{                                                                                                   \
				Test->AddError(TEXT("RammsCurbTerrain." #InHere " is not what the library's " #InThere " is")); \
			}                                                                                                   \
		}
		RAMMS_CURB_TERRAIN(RAMMS_CURB_SAME)
	#undef RAMMS_CURB_SAME
		return bAll;
	}
	bool Same(const FRammsOmniWheelSpec& Here, const rammp::curb::WheelSpec& There, FAutomationTestBase* Test = nullptr)
	{
		bool bAll = true;
	#define RAMMS_CURB_SAME(InHere, InThere)                                                                      \
		if (!Same(Here.InHere, There.InThere))                                                                    \
		{                                                                                                         \
			bAll = false;                                                                                         \
			if (Test)                                                                                             \
			{                                                                                                     \
				Test->AddError(TEXT("RammsOmniWheelSpec." #InHere " is not what the library's " #InThere " is")); \
			}                                                                                                     \
		}
		RAMMS_CURB_WHEEL(RAMMS_CURB_SAME)
	#undef RAMMS_CURB_SAME
		return bAll;
	}
	bool Same(const FRamms4BarLegSpec& Here, const rammp::linkage::FourBarSpec& There, FAutomationTestBase* Test = nullptr)
	{
		bool bAll = true;
	#define RAMMS_CURB_SAME(InHere, InThere)                                                                    \
		if (!Same(Here.InHere, There.InThere))                                                                  \
		{                                                                                                       \
			bAll = false;                                                                                       \
			if (Test)                                                                                           \
			{                                                                                                   \
				Test->AddError(TEXT("Ramms4BarLegSpec." #InHere " is not what the library's " #InThere " is")); \
			}                                                                                                   \
		}
		RAMMS_CURB_FOUR_BAR(RAMMS_CURB_SAME)
	#undef RAMMS_CURB_SAME
		return bAll;
	}
	bool Same(const FRamms5BarLinkageSpec& Here, const rammp::linkage::FiveBarSpec& There, FAutomationTestBase* Test = nullptr)
	{
		bool bAll = true;
	#define RAMMS_CURB_SAME(InHere, InThere)                                                                        \
		if (!Same(Here.InHere, There.InThere))                                                                      \
		{                                                                                                           \
			bAll = false;                                                                                           \
			if (Test)                                                                                               \
			{                                                                                                       \
				Test->AddError(TEXT("Ramms5BarLinkageSpec." #InHere " is not what the library's " #InThere " is")); \
			}                                                                                                       \
		}
		RAMMS_CURB_FIVE_BAR(RAMMS_CURB_SAME)
	#undef RAMMS_CURB_SAME
		return bAll;
	}
	bool Same(const FRammsCurbLeg& Here, const rammp::curb::LegSpec& There, FAutomationTestBase* Test = nullptr)
	{
		bool bAll = true;
	#define RAMMS_CURB_SAME(InHere, InThere)                                                                \
		if (!Same(Here.InHere, There.InThere))                                                              \
		{                                                                                                   \
			bAll = false;                                                                                   \
			if (Test)                                                                                       \
			{                                                                                               \
				Test->AddError(TEXT("RammsCurbLeg." #InHere " is not what the library's " #InThere " is")); \
			}                                                                                               \
		}
		RAMMS_CURB_LEG(RAMMS_CURB_SAME)
	#undef RAMMS_CURB_SAME
		return bAll;
	}
	bool Same(const FRammsCurbSeat& Here, const rammp::curb::SeatSpec& There, FAutomationTestBase* Test = nullptr)
	{
		bool bAll = true;
	#define RAMMS_CURB_SAME(InHere, InThere)                                                                 \
		if (!Same(Here.InHere, There.InThere))                                                               \
		{                                                                                                    \
			bAll = false;                                                                                    \
			if (Test)                                                                                        \
			{                                                                                                \
				Test->AddError(TEXT("RammsCurbSeat." #InHere " is not what the library's " #InThere " is")); \
			}                                                                                                \
		}
		RAMMS_CURB_SEAT(RAMMS_CURB_SAME)
	#undef RAMMS_CURB_SAME
		return bAll;
	}
	bool Same(const FRammsCurbStick& Here, const rammp::curb::StickSpec& There, FAutomationTestBase* Test = nullptr)
	{
		bool bAll = true;
	#define RAMMS_CURB_SAME(InHere, InThere)                                                                  \
		if (!Same(Here.InHere, There.InThere))                                                                \
		{                                                                                                     \
			bAll = false;                                                                                     \
			if (Test)                                                                                         \
			{                                                                                                 \
				Test->AddError(TEXT("RammsCurbStick." #InHere " is not what the library's " #InThere " is")); \
			}                                                                                                 \
		}
		RAMMS_CURB_STICK(RAMMS_CURB_SAME)
	#undef RAMMS_CURB_SAME
		return bAll;
	}
	bool Same(const FRammsCurbProfile& Here, const rammp::curb::ProfileSpec& There, FAutomationTestBase* Test = nullptr)
	{
		bool bAll = true;
	#define RAMMS_CURB_SAME(InHere, InThere)                                                                    \
		if (!Same(Here.InHere, There.InThere))                                                                  \
		{                                                                                                       \
			bAll = false;                                                                                       \
			if (Test)                                                                                           \
			{                                                                                                   \
				Test->AddError(TEXT("RammsCurbProfile." #InHere " is not what the library's " #InThere " is")); \
			}                                                                                                   \
		}
		RAMMS_CURB_PROFILE(RAMMS_CURB_SAME)
	#undef RAMMS_CURB_SAME
		return bAll;
	}
	bool Same(const FRammsCurbTuning& Here, const rammp::curb::Tuning& There, FAutomationTestBase* Test = nullptr)
	{
		bool bAll = true;
	#define RAMMS_CURB_SAME(InHere, InThere)                                                                   \
		if (!Same(Here.InHere, There.InThere))                                                                 \
		{                                                                                                      \
			bAll = false;                                                                                      \
			if (Test)                                                                                          \
			{                                                                                                  \
				Test->AddError(TEXT("RammsCurbTuning." #InHere " is not what the library's " #InThere " is")); \
			}                                                                                                  \
		}
		RAMMS_CURB_TUNING(RAMMS_CURB_SAME)
	#undef RAMMS_CURB_SAME
		return bAll;
	}
	bool Same(const FRammsCurbRunStats& Here, const rammp::curb::RunStats& There, FAutomationTestBase* Test = nullptr)
	{
		bool bAll = true;
	#define RAMMS_CURB_SAME(InHere, InThere)                                                                     \
		if (!Same(Here.InHere, There.InThere))                                                                   \
		{                                                                                                        \
			bAll = false;                                                                                        \
			if (Test)                                                                                            \
			{                                                                                                    \
				Test->AddError(TEXT("RammsCurbRunStats." #InHere " is not what the library's " #InThere " is")); \
			}                                                                                                    \
		}
		RAMMS_CURB_RUN_STATS(RAMMS_CURB_SAME)
	#undef RAMMS_CURB_SAME
		return bAll;
	}

	/** One struct: no field of it that is not in the list, or named as one the library has no use for; every field carried over. */
	template <typename THere>
	void Compare(FAutomationTestBase& Test, const TSet<FString>& Listed, const TSet<FString>& Left)
	{
		const FString Struct = THere::StaticStruct()->GetName();
		int32		  Found = 0;
		for (TFieldIterator<FProperty> It(THere::StaticStruct()); It; ++It)
		{
			const FString Name = It->GetName();
			++Found;
			Test.TestTrue(FString::Printf(TEXT("%s.%s is carried to the library (a new field: into ToLib, and this file's list)"), *Struct, *Name), Listed.Contains(Name) != Left.Contains(Name));
		}
		Test.TestEqual(Struct + TEXT(": its fields"), Found, Listed.Num() + Left.Num());

		if constexpr (RammsCurb::TInLib<THere>)
		{
			THere Odd;
			FOdd().Set(Odd);
			Same(Odd, ToLib(Odd), &Test);
		}
	}
} // namespace RammsCurbLibraryTests

// Catches: a field added to a robot's Blueprint, or to a run's figures, that the library never hears of; two crossed over; a unit or a
// sign changed on the way; and one that comes back otherwise than it went.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbLibraryFields,
	"Ramms.Curb.Library.EveryFieldReachesIt",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbLibraryFields::RunTest(const FString& Parameters)
{
	using namespace RammsCurbLibraryTests;
	#define RAMMS_CURB_NAME(Here, There) FString(TEXT(#Here)),
	Compare<FRammsCurbTuning>(*this, { RAMMS_CURB_TUNING(RAMMS_CURB_NAME) }, {});
	Compare<FRammsCurbTerrain>(*this, { RAMMS_CURB_TERRAIN(RAMMS_CURB_NAME) }, {});
	Compare<FRammsCurbPlane>(*this, { RAMMS_CURB_PLANE(RAMMS_CURB_NAME) }, {});
	Compare<FRammsCurbLeg>(*this, { RAMMS_CURB_LEG(RAMMS_CURB_NAME) }, { FString(TEXT("FiveBarComponent")) });
	Compare<FRammsCurbSeat>(*this, { RAMMS_CURB_SEAT(RAMMS_CURB_NAME) }, {});
	Compare<FRammsCurbStick>(*this, { RAMMS_CURB_STICK(RAMMS_CURB_NAME) }, {});
	Compare<FRammsCurbProfile>(*this, { RAMMS_CURB_PROFILE(RAMMS_CURB_NAME) }, {});
	Compare<FRammsCurbRunStats>(*this, { RAMMS_CURB_RUN_STATS(RAMMS_CURB_NAME) }, {});
	Compare<FRamms4BarLegSpec>(*this, { RAMMS_CURB_FOUR_BAR(RAMMS_CURB_NAME) }, {});
	Compare<FRamms5BarLinkageSpec>(*this, { RAMMS_CURB_FIVE_BAR(RAMMS_CURB_NAME) }, {});
	Compare<FRammsOmniWheelSpec>(*this, { RAMMS_CURB_WHEEL(RAMMS_CURB_NAME) }, { FString(TEXT("MotorId")), FString(TEXT("bInvert")) });
	#undef RAMMS_CURB_NAME

	// What one is that nobody has set: the same here and there. (Legs and seats are a robot's own to give.)
	Same(FRammsCurbPlane(), rammp::curb::Plane(), this);
	Same(FRammsCurbTerrain(), rammp::curb::Terrain(), this);
	Same(FRammsCurbStick(), rammp::curb::StickSpec(), this);
	Same(FRammsCurbProfile(), rammp::curb::ProfileSpec(), this);
	Same(FRammsCurbTuning(), rammp::curb::Tuning(), this);
	Same(FRammsCurbRunStats(), rammp::curb::RunStats(), this);

	// And back, those that come back.
	{
		FRammsCurbTuning Odd;
		FOdd().Set(Odd);
		Same(FromLib(ToLib(Odd)), ToLib(Odd), this);
	}
	{
		FRammsCurbTerrain Odd;
		FOdd().Set(Odd);
		Same(FromLib(ToLib(Odd)), ToLib(Odd), this);
	}
	{
		FRammsCurbPlane Odd;
		FOdd().Set(Odd);
		Same(FromLib(ToLib(Odd)), ToLib(Odd), this);
	}
	{
		FRammsCurbProfile Odd;
		FOdd().Set(Odd);
		Same(FromLib(ToLib(Odd)), ToLib(Odd), this);
	}
	{
		// (A run's figures only come from it.)
		rammp::curb::RunStats Odd;
		FOdd				  Fill;
	#define RAMMS_CURB_SET(Here, There) Fill.Set(Odd.There);
		RAMMS_CURB_RUN_STATS(RAMMS_CURB_SET)
	#undef RAMMS_CURB_SET
		Same(FromLib(Odd), Odd, this);
	}
	return true;
}

// Catches: a setting that no console variable changes, or that keeps its number when its variable is set; one whose name or help was
// lost on the way.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbLibrarySettings,
	"Ramms.Curb.Library.SettingsAreConsoleVariables",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbLibrarySettings::RunTest(const FString& Parameters)
{
	int32 Found = 0;
	for (rammp::AnySetting* Setting = rammp::AnySetting::first(); Setting; Setting = Setting->next())
	{
		const FString	  Name = TEXT("Ramms.") + RammsCurb::FromLib(std::string(Setting->name()));
		IConsoleVariable* Variable = IConsoleManager::Get().FindConsoleVariable(*Name);
		if (!TestNotNull(Name + TEXT(" is a console variable"), Variable))
		{
			continue;
		}
		++Found;
		TestEqual(Name + TEXT(": as the setting is"), Variable->GetFloat(), static_cast<float>(Setting->number()));
		const FString Help = Variable->GetHelp();
		TestFalse(Name + TEXT(" says what it is"), Help.IsEmpty());
		TestFalse(Name + TEXT(" names the others as they are here: ") + Help, Help.Replace(TEXT("Ramms.Curb."), TEXT(""), ESearchCase::CaseSensitive).Contains(TEXT("Curb."), ESearchCase::CaseSensitive));
		TestEqual(Name + TEXT(": a whole number where the setting is one"), Variable->IsVariableInt(), Setting->is_whole());
		// Set, with the standing whoever set it last has, and put back.
		const EConsoleVariableFlags By = static_cast<EConsoleVariableFlags>(Variable->GetFlags() & ECVF_SetByMask);
		const FString				Was = Variable->GetString();
		Variable->Set(TEXT("7"), By);
		TestEqual(Name + TEXT(": set"), Setting->number(), 7.0);
		Variable->Set(*Was, By);
		TestEqual(Name + TEXT(": and put back"), static_cast<float>(Setting->number()), Variable->GetFloat());
	}
	TestTrue(FString::Printf(TEXT("there are as many as there were (%d)"), Found), Found >= 93);
	return true;
}

// Catches: work left undone, done twice, or waited for in vain, on the engine's threads.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbLibraryWorkers,
	"Ramms.Curb.Library.WorksOnTheEnginesThreads",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbLibraryWorkers::RunTest(const FString& Parameters)
{
	std::atomic<int32> Done[64] = {};
	rammp::parallel_for(64, [&Done](int i) { ++Done[i]; });
	for (int32 i = 0; i < 64; ++i)
	{
		TestEqual(FString::Printf(TEXT("%d done once"), i), Done[i].load(), 1);
	}
	const auto				  Who = []() { return FPlatformTLS::GetCurrentThreadId(); };
	const rammp::Task<uint32> Waited = rammp::Task<uint32>::start(Who);
	Waited.wait();
	TestTrue(TEXT("work begun is done once it was waited for"), Waited.is_done());
	if (FPlatformProcess::SupportsMultithreading())
	{
		const rammp::Task<uint32> Left = rammp::Task<uint32>::start(Who);
		for (int32 i = 0; i < 5000 && !Left.is_done(); ++i)
		{
			FPlatformProcess::Sleep(0.001f);
		}
		TestTrue(TEXT("and left alone it is done too, by another thread"), Left.is_done() && Left.result() != Who());
	}
	return true;
}

// Catches: a controller that crosses in another gait than the library's tuning has by default.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbLibraryDefaultGait,
	"Ramms.Curb.Library.ControllerDefaultGait",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbLibraryDefaultGait::RunTest(const FString& Parameters)
{
	TestEqual(TEXT("a tuning as declared"), FRammsCurbTuning().Gait, ERammsCurbGait::PerWheel);
	TestEqual(TEXT("so is a controller's as constructed"), GetDefault<URammsCurbNegotiationController>()->Tuning.Gait, ERammsCurbGait::PerWheel);
	TestTrue(TEXT("the per-axle gait is still an option"), StaticEnum<ERammsCurbGait>()->IsValidEnumValue(static_cast<int64>(ERammsCurbGait::PerAxle)));
	TestTrue(TEXT("and the library's"), rammp::curb::Tuning().gait == rammp::curb::Gait::PER_WHEEL);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbLibraryPlanners, "Ramms.Curb.Library.Planners",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbLibraryPlanners::RunTest(const FString& Parameters)
{
	const TArray<FName> Names = URammsCurbNegotiationController::GetPlannerNames();
	TestTrue(TEXT("the per-wheel search is there"), Names.Contains(TEXT("per-wheel")));
	TestTrue(TEXT("and the steady one"), Names.Contains(TEXT("steady")));
	for (const FName& Name : Names)
	{
		TestNotNull(*FString::Printf(TEXT("'%s' is the library's"), *Name.ToString()), rammp::curb::CurbPlanner::find(RammsCurb::ToLib(Name)));
	}
	URammsCurbNegotiationController* const Curb = NewObject<URammsCurbNegotiationController>();
	TestTrue(TEXT("a controller plans with the per-wheel search"),
		rammp::curb::CurbPlanner::find(RammsCurb::ToLib(Curb->Planner)) == &rammp::curb::per_wheel_planner());
	// A name there is not: said, before anything of the robot is looked at. One there is goes on to that.
	FString Why;
	Curb->Planner = TEXT("no-such-one");
	TestFalse(TEXT("nothing is planned by a planner there is not"), Curb->CheckFeasibility(FRammsCurbProfile(), Why));
	TestTrue(*FString::Printf(TEXT("which it says, and what there is (%s)"), *Why), Why.Contains(TEXT("no-such-one")) && Why.Contains(TEXT("per-wheel")) && Why.Contains(TEXT("steady")));
	for (const FName& Name : Names)
	{
		Curb->Planner = Name;
		TestFalse(TEXT("a controller with no robot plans nothing"), Curb->CheckFeasibility(FRammsCurbProfile(), Why));
		TestFalse(*FString::Printf(TEXT("but not for '%s' (%s)"), *Name.ToString(), *Why), Why.Contains(TEXT("no curb planner")));
	}
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
