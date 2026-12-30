// Copyright Epic Games, Inc. All Rights Reserved.

#include "Curb/RammsCurbLibrary.h"

#include "Ramms5BarKinematics.h"
#include "Ramms5BarLinkageController.h"

namespace RammsCurb
{
	namespace
	{
		/** One of Unreal's enums as the library's: the same values in the same order. */
		template <typename To, typename From>
		constexpr To SameValue(From Value)
		{
			return static_cast<To>(static_cast<uint8>(Value));
		}
		static_assert(SameValue<rammp::curb::Axle>(ERammsCurbAxle::Front) == rammp::curb::Axle::FRONT
			&& SameValue<rammp::curb::Axle>(ERammsCurbAxle::Center) == rammp::curb::Axle::CENTER
			&& SameValue<rammp::curb::Axle>(ERammsCurbAxle::Rear) == rammp::curb::Axle::REAR);
		static_assert(SameValue<rammp::curb::WheelDrive>(ERammsCurbWheelDrive::Main) == rammp::curb::WheelDrive::MAIN
			&& SameValue<rammp::curb::WheelDrive>(ERammsCurbWheelDrive::Assist) == rammp::curb::WheelDrive::ASSIST
			&& SameValue<rammp::curb::WheelDrive>(ERammsCurbWheelDrive::Fallback) == rammp::curb::WheelDrive::FALLBACK
			&& SameValue<rammp::curb::WheelDrive>(ERammsCurbWheelDrive::Passive) == rammp::curb::WheelDrive::PASSIVE);
		static_assert(SameValue<rammp::curb::LegKind>(ERammsCurbLegKind::FourBar) == rammp::curb::LegKind::FOUR_BAR
			&& SameValue<rammp::curb::LegKind>(ERammsCurbLegKind::FiveBar) == rammp::curb::LegKind::FIVE_BAR);
		static_assert(SameValue<rammp::curb::Gait>(ERammsCurbGait::PerAxle) == rammp::curb::Gait::PER_AXLE
			&& SameValue<rammp::curb::Gait>(ERammsCurbGait::PerWheel) == rammp::curb::Gait::PER_WHEEL);
		static_assert(SameValue<ERammsCurbWheelState>(rammp::curb::WheelState::PLANTED) == ERammsCurbWheelState::Planted
			&& SameValue<ERammsCurbWheelState>(rammp::curb::WheelState::HELD) == ERammsCurbWheelState::Held);

	} // namespace

	rammp::curb::Axle ToLib(ERammsCurbAxle From)
	{
		return SameValue<rammp::curb::Axle>(From);
	}
	rammp::curb::WheelDrive ToLib(ERammsCurbWheelDrive From)
	{
		return SameValue<rammp::curb::WheelDrive>(From);
	}
	rammp::curb::LegKind ToLib(ERammsCurbLegKind From)
	{
		return SameValue<rammp::curb::LegKind>(From);
	}
	rammp::curb::Gait ToLib(ERammsCurbGait From)
	{
		return SameValue<rammp::curb::Gait>(From);
	}
	ERammsCurbAxle FromLib(rammp::curb::Axle From)
	{
		return SameValue<ERammsCurbAxle>(From);
	}
	ERammsCurbWheelState FromLib(rammp::curb::WheelState From)
	{
		return SameValue<ERammsCurbWheelState>(From);
	}
	ERammsCurbGait FromLib(rammp::curb::Gait From)
	{
		return SameValue<ERammsCurbGait>(From);
	}

	rammp::linkage::FourBarSpec GeometryToLib(const FRamms4BarLegSpec& From)
	{
		rammp::linkage::FourBarSpec Out;
		Out.crank_pivot = ToLib(From.CrankPivot);
		Out.crank_arm = ToLib(From.CrankArm);
		Out.crank_angle_sign = From.CrankAngleSign;
		Out.coupler_length = From.CouplerLength;
		Out.rocker_pivot = ToLib(From.RockerPivot);
		Out.rocker_pin = ToLib(From.RockerPin);
		Out.rocker_angle_sign = From.RockerAngleSign;
		Out.wheel_on_rocker = ToLib(From.WheelOnRocker);
		Out.wheel_offset = ToLib(From.WheelOffset);
		Out.crank_range = ToLib(From.CrankRange);
		Out.rocker_range = ToLib(From.RockerRange);
		return Out;
	}

	rammp::linkage::FourBarSpec ToLib(const FRamms4BarLegSpec& From)
	{
		rammp::linkage::FourBarSpec Out = GeometryToLib(From);
		Out.crank_motor = ToLib(From.CrankMotor);
		return Out;
	}

	rammp::linkage::FiveBarSpec GeometryToLib(const FRamms5BarLinkageSpec& From)
	{
		rammp::linkage::FiveBarSpec Out;
		Out.pivot_a = ToLib(From.PivotA);
		Out.pivot_b = ToLib(From.PivotB);
		Out.proximal_length_a = From.ProximalLengthA;
		Out.distal_length_a = From.DistalLengthA;
		Out.proximal_length_b = From.ProximalLengthB;
		Out.distal_length_b = From.DistalLengthB;
		Out.zero_dir_a = From.ZeroDirA;
		Out.angle_sign_a = From.AngleSignA;
		Out.zero_dir_b = From.ZeroDirB;
		Out.angle_sign_b = From.AngleSignB;
		Out.elbow_up_a = From.bElbowUpA;
		Out.elbow_up_b = From.bElbowUpB;
		Out.distal_range_a = ToLib(From.DistalRangeA);
		Out.distal_range_b = ToLib(From.DistalRangeB);
		Out.flip_endpoint_side = From.bFlipEndpointSide;
		Out.translation_sign = From.TranslationSign;
		return Out;
	}

	rammp::linkage::FiveBarSpec ToLib(const FRamms5BarLinkageSpec& From)
	{
		rammp::linkage::FiveBarSpec Out = GeometryToLib(From);
		Out.proximal_motor_a = ToLib(From.ProximalMotorA);
		Out.proximal_motor_b = ToLib(From.ProximalMotorB);
		return Out;
	}

	rammp::curb::WheelSpec ToLib(const FRammsOmniWheelSpec& From)
	{
		rammp::curb::WheelSpec Out;
		Out.position = ToLib(From.Position);
		Out.roll_direction_deg = From.RollDirectionDeg;
		return Out;
	}

	rammp::curb::LegSpec ToLib(const FRammsCurbLeg& From)
	{
		rammp::curb::LegSpec Out;
		Out.name = ToLib(From.Name);
		Out.axle = ToLib(From.Axle);
		Out.kind = ToLib(From.Kind);
		Out.four_bar = ToLib(From.FourBar);
		Out.wheel = ToLib(From.Wheel);
		Out.wheel_radius_cm = From.WheelRadiusCm;
		Out.tyre_width_cm = From.TyreWidthCm;
		Out.contact_width_cm = From.ContactWidthCm;
		Out.drive = ToLib(From.Drive);
		Out.moving_mass_kg = From.MovingMassKg;
		Out.max_crank_rate_rad_s = From.MaxCrankRateRadS;
		return Out;
	}

	rammp::curb::SeatSpec GeometryToLib(const FRammsCurbSeat& From)
	{
		rammp::curb::SeatSpec Out;
		Out.linkage = GeometryToLib(From.Linkage);
		Out.pivot_beyond_endpoint_cm = From.PivotBeyondEndpointCm;
		Out.tilt_motor = From.TiltMotor.IsNone() ? "" : "tilt"; // (that there is one is part of it: without, the platform turns with its link)
		Out.tilt_angle_sign = From.TiltAngleSign;
		Out.max_pitch_deg = From.MaxPitchDeg;
		Out.mechanism_mass_kg = From.MechanismMassKg;
		Out.payload_mass_kg = From.PayloadMassKg;
		Out.payload_offset_cm = ToLib(From.PayloadOffsetCm);
		Out.height_cm = From.HeightCm;
		Out.hold_rider_height = From.bHoldRiderHeight;
		Out.min_rider_height_reach_cm = From.MinRiderHeightReachCm;
		Out.restore_rider_seat = From.bRestoreRiderSeat;
		Out.shift_speed_cm_s = From.ShiftSpeedCmS;
		Out.aft_speed_up_cm_s = From.AftSpeedUpCmS;
		Out.fore_slow_down_cm_s = From.ForeSlowDownCmS;
		Out.shift_accel_cm_s2 = From.ShiftAccelCmS2;
		return Out;
	}

	rammp::curb::SeatSpec ToLib(const FRammsCurbSeat& From)
	{
		rammp::curb::SeatSpec Out = GeometryToLib(From);
		Out.linkage = ToLib(From.Linkage);
		Out.tilt_motor = ToLib(From.TiltMotor);
		return Out;
	}

	rammp::curb::StickSpec ToLib(const FRammsCurbStick& From)
	{
		rammp::curb::StickSpec Out;
		Out.required = From.bRequired;
		Out.engage_fraction = From.EngageFraction;
		Out.release_fraction = From.ReleaseFraction;
		Out.release_seconds = From.ReleaseSeconds;
		Out.forward_sector_deg = From.ForwardSectorDeg;
		Out.cancel_hold_seconds = From.CancelHoldSeconds;
		Out.back_out = From.bBackOut;
		Out.finish_in_place_confirm_seconds = From.FinishInPlaceConfirmSeconds;
		return Out;
	}

	rammp::curb::Plane ToLib(const FRammsCurbPlane& From)
	{
		rammp::curb::Plane Out;
		Out.origin = ToLib(From.Origin);
		Out.gradient = ToLib(From.Gradient);
		Out.fit_rms_cm = From.FitRmsCm;
		Out.fit_max_cm = From.FitMaxCm;
		Out.samples = From.Samples;
		return Out;
	}

	rammp::curb::Terrain ToLib(const FRammsCurbTerrain& From)
	{
		rammp::curb::Terrain Out;
		Out.valid = From.bValid;
		Out.edge_point = ToLib(From.EdgePoint);
		Out.edge_direction = ToLib(From.EdgeDirection);
		Out.edge_normal = ToLib(From.EdgeNormal);
		Out.approach_angle_deg = From.ApproachAngleDeg;
		Out.edge_fit_residual_cm = From.EdgeFitResidualCm;
		Out.near_side = ToLib(From.Near);
		Out.far_side = ToLib(From.Far);
		Out.step_height_cm = From.StepHeightCm;
		Out.step_height_range_cm = ToLib(From.StepHeightRangeCm);
		Out.far_depth_cm = From.FarDepthCm;
		Out.far_depth_observed = From.bFarDepthObserved;
		return Out;
	}

	rammp::curb::ProfileSpec ToLib(const FRammsCurbProfile& From)
	{
		rammp::curb::ProfileSpec Out;
		Out.step_height_cm = From.StepHeightCm;
		Out.edge_distance_cm = From.EdgeDistanceCm;
		Out.edge_skew_cm = From.EdgeSkewCm;
		Out.approach_angle_deg = From.ApproachAngleDeg;
		Out.terrain = ToLib(From.Terrain);
		return Out;
	}

	rammp::curb::Tuning ToLib(const FRammsCurbTuning& From)
	{
		rammp::curb::Tuning Out;
		Out.gait = ToLib(From.Gait);
		Out.min_speed_fraction = From.MinSpeedFraction;
		Out.leg_acceleration = From.LegAcceleration;
		Out.lift_ease_seconds = From.LiftEaseSeconds;
		Out.allow_slow_crossing = From.bAllowSlowCrossing;
		Out.prespin_lifted_wheels = From.bPrespinLiftedWheels;
		Out.plant_on_hold = From.bPlantOnHold;
		Out.drive_speed = From.DriveSpeed;
		Out.overlap_speed_fraction = From.OverlapSpeedFraction;
		Out.acceleration = From.Acceleration;
		Out.deceleration = From.Deceleration;
		Out.braking_deceleration = From.BrakingDeceleration;
		Out.crossing_speed_ratio = From.CrossingSpeedRatio;
		Out.speed_smoothing_cm = From.SpeedSmoothingCm;
		Out.heading_gain = From.HeadingGain;
		Out.cross_track_gain_deg_per_cm = From.CrossTrackGainDegPerCm;
		Out.max_cross_track_steer_deg = From.MaxCrossTrackSteerDeg;
		Out.allow_planned_stop = From.bAllowPlannedStop;
		Out.leg_speed = From.LegSpeed;
		Out.base_height_speed = From.BaseHeightSpeed;
		Out.center_shift_speed = From.CenterShiftSpeed;
		Out.steer_out_deg_per_sec = From.SteerOutDegPerSec;
		Out.steer_out_accel_deg_per_sec2 = From.SteerOutAccelDegPerSec2;
		Out.settle_tolerance = From.SettleTolerance;
		Out.plant_preload = From.PlantPreload;
		Out.touchdown_speed = From.TouchdownSpeed;
		Out.main_wheel_preload = From.MainWheelPreload;
		Out.servo_lag_seconds = From.ServoLagSeconds;
		Out.leg_range_margin = From.LegRangeMargin;
		Out.swing_clearance = From.SwingClearance;
		Out.chassis_underside = From.ChassisUnderside;
		Out.chassis_clearance = From.ChassisClearance;
		Out.face_margin = From.FaceMargin;
		Out.edge_margin = From.EdgeMargin;
		Out.landing_overlap = From.LandingOverlap;
		Out.drop_clearance = From.DropClearance;
		Out.prepare_distance = From.PrepareDistance;
		Out.finish_clearance = From.FinishClearance;
		Out.chassis_half_extent = ToLib(From.ChassisHalfExtent);
		Out.center_of_mass = ToLib(From.CenterOfMass);
		Out.robot_mass_kg = From.RobotMassKg;
		Out.center_of_mass_x = From.CenterOfMassX;
		Out.stability_margin = From.StabilityMargin;
		Out.min_stability_margin = From.MinStabilityMargin;
		Out.min_live_stability_margin_cm = From.MinLiveStabilityMarginCm;
		Out.lift_off_margin = From.LiftOffMargin;
		Out.max_planned_tilt_deg = From.MaxPlannedTiltDeg;
		Out.tilt_rate_deg_per_sec = From.TiltRateDegPerSec;
		Out.tilt_accel_deg_per_sec2 = From.TiltAccelDegPerSec2;
		Out.min_corridor_cm = From.MinCorridorCm;
		Out.attitude_proportional_gain = From.AttitudeProportionalGain;
		Out.attitude_integral_gain = From.AttitudeIntegralGain;
		Out.attitude_deadband_deg = From.AttitudeDeadbandDeg;
		Out.max_attitude_correction_deg = From.MaxAttitudeCorrectionDeg;
		Out.max_tilt_deg = From.MaxTiltDeg;
		Out.step_timeout = From.StepTimeout;
		Out.approach_timeout = From.ApproachTimeout;
		Out.stall_seconds = From.StallSeconds;
		Out.landing_tolerance_cm = From.LandingToleranceCm;
		Out.terrain_mismatch_cm = From.TerrainMismatchCm;
		Out.attitude_fault_deg = From.AttitudeFaultDeg;
		Out.detect_range = From.DetectRange;
		Out.min_step_height = From.MinStepHeight;
		Out.max_step_height = From.MaxStepHeight;
		Out.max_approach_deg = From.MaxApproachDeg;
		Out.max_surface_slope_deg = From.MaxSurfaceSlopeDeg;
		Out.max_edge_residual_cm = From.MaxEdgeResidualCm;
		Out.max_plane_rms_cm = From.MaxPlaneRmsCm;
		Out.max_plane_residual_cm = From.MaxPlaneResidualCm;
		Out.far_fit_depth_cm = From.FarFitDepthCm;
		return Out;
	}

	FRammsCurbPlane FromLib(const rammp::curb::Plane& From)
	{
		FRammsCurbPlane Out;
		Out.Origin = FromLib(From.origin);
		Out.Gradient = FromLib(From.gradient);
		Out.FitRmsCm = From.fit_rms_cm;
		Out.FitMaxCm = From.fit_max_cm;
		Out.Samples = From.samples;
		return Out;
	}

	FRammsCurbTerrain FromLib(const rammp::curb::Terrain& From)
	{
		FRammsCurbTerrain Out;
		Out.bValid = From.valid;
		Out.EdgePoint = FromLib(From.edge_point);
		Out.EdgeDirection = FromLib(From.edge_direction);
		Out.EdgeNormal = FromLib(From.edge_normal);
		Out.ApproachAngleDeg = From.approach_angle_deg;
		Out.EdgeFitResidualCm = From.edge_fit_residual_cm;
		Out.Near = FromLib(From.near_side);
		Out.Far = FromLib(From.far_side);
		Out.StepHeightCm = From.step_height_cm;
		Out.StepHeightRangeCm = FromLib(From.step_height_range_cm);
		Out.FarDepthCm = From.far_depth_cm;
		Out.bFarDepthObserved = From.far_depth_observed;
		return Out;
	}

	FRammsCurbProfile FromLib(const rammp::curb::ProfileSpec& From)
	{
		FRammsCurbProfile Out;
		Out.StepHeightCm = From.step_height_cm;
		Out.EdgeDistanceCm = From.edge_distance_cm;
		Out.EdgeSkewCm = From.edge_skew_cm;
		Out.ApproachAngleDeg = From.approach_angle_deg;
		Out.Terrain = FromLib(From.terrain);
		return Out;
	}

	FRammsCurbTuning FromLib(const rammp::curb::Tuning& From)
	{
		FRammsCurbTuning Out;
		Out.Gait = FromLib(From.gait);
		Out.MinSpeedFraction = From.min_speed_fraction;
		Out.LegAcceleration = From.leg_acceleration;
		Out.LiftEaseSeconds = From.lift_ease_seconds;
		Out.bAllowSlowCrossing = From.allow_slow_crossing;
		Out.bPrespinLiftedWheels = From.prespin_lifted_wheels;
		Out.bPlantOnHold = From.plant_on_hold;
		Out.DriveSpeed = From.drive_speed;
		Out.OverlapSpeedFraction = From.overlap_speed_fraction;
		Out.Acceleration = From.acceleration;
		Out.Deceleration = From.deceleration;
		Out.BrakingDeceleration = From.braking_deceleration;
		Out.CrossingSpeedRatio = From.crossing_speed_ratio;
		Out.SpeedSmoothingCm = From.speed_smoothing_cm;
		Out.HeadingGain = From.heading_gain;
		Out.CrossTrackGainDegPerCm = From.cross_track_gain_deg_per_cm;
		Out.MaxCrossTrackSteerDeg = From.max_cross_track_steer_deg;
		Out.bAllowPlannedStop = From.allow_planned_stop;
		Out.LegSpeed = From.leg_speed;
		Out.BaseHeightSpeed = From.base_height_speed;
		Out.CenterShiftSpeed = From.center_shift_speed;
		Out.SteerOutDegPerSec = From.steer_out_deg_per_sec;
		Out.SteerOutAccelDegPerSec2 = From.steer_out_accel_deg_per_sec2;
		Out.SettleTolerance = From.settle_tolerance;
		Out.PlantPreload = From.plant_preload;
		Out.TouchdownSpeed = From.touchdown_speed;
		Out.MainWheelPreload = From.main_wheel_preload;
		Out.ServoLagSeconds = From.servo_lag_seconds;
		Out.LegRangeMargin = From.leg_range_margin;
		Out.SwingClearance = From.swing_clearance;
		Out.ChassisUnderside = From.chassis_underside;
		Out.ChassisClearance = From.chassis_clearance;
		Out.FaceMargin = From.face_margin;
		Out.EdgeMargin = From.edge_margin;
		Out.LandingOverlap = From.landing_overlap;
		Out.DropClearance = From.drop_clearance;
		Out.PrepareDistance = From.prepare_distance;
		Out.FinishClearance = From.finish_clearance;
		Out.ChassisHalfExtent = FromLib(From.chassis_half_extent);
		Out.CenterOfMass = FromLib(From.center_of_mass);
		Out.RobotMassKg = From.robot_mass_kg;
		Out.CenterOfMassX = From.center_of_mass_x;
		Out.StabilityMargin = From.stability_margin;
		Out.MinStabilityMargin = From.min_stability_margin;
		Out.MinLiveStabilityMarginCm = From.min_live_stability_margin_cm;
		Out.LiftOffMargin = From.lift_off_margin;
		Out.MaxPlannedTiltDeg = From.max_planned_tilt_deg;
		Out.TiltRateDegPerSec = From.tilt_rate_deg_per_sec;
		Out.TiltAccelDegPerSec2 = From.tilt_accel_deg_per_sec2;
		Out.MinCorridorCm = From.min_corridor_cm;
		Out.AttitudeProportionalGain = From.attitude_proportional_gain;
		Out.AttitudeIntegralGain = From.attitude_integral_gain;
		Out.AttitudeDeadbandDeg = From.attitude_deadband_deg;
		Out.MaxAttitudeCorrectionDeg = From.max_attitude_correction_deg;
		Out.MaxTiltDeg = From.max_tilt_deg;
		Out.StepTimeout = From.step_timeout;
		Out.ApproachTimeout = From.approach_timeout;
		Out.StallSeconds = From.stall_seconds;
		Out.LandingToleranceCm = From.landing_tolerance_cm;
		Out.TerrainMismatchCm = From.terrain_mismatch_cm;
		Out.AttitudeFaultDeg = From.attitude_fault_deg;
		Out.DetectRange = From.detect_range;
		Out.MinStepHeight = From.min_step_height;
		Out.MaxStepHeight = From.max_step_height;
		Out.MaxApproachDeg = From.max_approach_deg;
		Out.MaxSurfaceSlopeDeg = From.max_surface_slope_deg;
		Out.MaxEdgeResidualCm = From.max_edge_residual_cm;
		Out.MaxPlaneRmsCm = From.max_plane_rms_cm;
		Out.MaxPlaneResidualCm = From.max_plane_residual_cm;
		Out.FarFitDepthCm = From.far_fit_depth_cm;
		return Out;
	}

	FRammsCurbRunStats FromLib(const rammp::curb::RunStats& From)
	{
		FRammsCurbRunStats Out;
		Out.MinCommandedSpeed = From.min_commanded_speed;
		Out.MinMeasuredSpeed = From.min_measured_speed;
		Out.SecondsBelowStopSpeed = From.seconds_below_stop_speed;
		Out.Stops = From.stops;
		Out.PlannedStops = From.planned_stops;
		Out.Holds = From.holds;
		Out.MaxAbsPitchDeg = From.max_abs_pitch_deg;
		Out.MaxAbsRollDeg = From.max_abs_roll_deg;
		Out.MaxInclinationDeg = From.max_inclination_deg;
		Out.MaxAttitudeErrorDeg = From.max_attitude_error_deg;
		Out.FinalPitchDeg = From.final_pitch_deg;
		Out.FinalRollDeg = From.final_roll_deg;
		Out.MinPlannedMarginCm = From.min_planned_margin_cm;
		Out.MinMeasuredMarginCm = From.min_measured_margin_cm;
		Out.MinSwingClearanceCm = From.min_swing_clearance_cm;
		Out.MaxLegErrorCm = From.max_leg_error_cm;
		Out.PlannedMinSpeed = From.planned_min_speed;
		Out.PlannedMaxTiltDeg = From.planned_max_tilt_deg;
		Out.PlannedCrossingSeconds = From.planned_crossing_seconds;
		Out.CrossingSeconds = From.crossing_seconds;
		Out.Replans = From.replans;
		Out.LateralDriftCm = From.lateral_drift_cm;
		Out.YawChangeDeg = From.yaw_change_deg;
		Out.SeatHeightCm = From.seat_height_cm;
		Out.RiderSeatHeightCm = From.rider_seat_height_cm;
		Out.bSeatLowered = From.seat_lowered;
		return Out;
	}

	rammp::motion::CommandInterval ToLib(const RammsMotion::FCommandInterval& From)
	{
		rammp::motion::CommandInterval Out;
		Out.interval = From.Interval;
		Out.jitter = From.Jitter;
		RammsMotion::FollowSettings(Out.delay_intervals, Out.jitter_margin);
		Out.seed(From.SlewedDelay());
		return Out;
	}

	bool FiveBarZeroPose(const URamms5BarLinkageController& FiveBar, FVector2D& Out)
	{
		// The spec the controller resolves at BeginPlay: its table's row when it
		// names one that is there, else its inline one.
		FRamms5BarLinkageSpec Spec = FiveBar.Linkage;
		if (FiveBar.KinematicTable && !FiveBar.LinkageRow.IsNone())
		{
			static const FString Context(TEXT("RammsCurbLibrary"));
			if (const FRamms5BarLinkageSpec* Row = FiveBar.KinematicTable->FindRow<FRamms5BarLinkageSpec>(FiveBar.LinkageRow, Context, false))
			{
				Spec = *Row;
			}
		}
		bool			bValid = false;
		const FVector2D Local = URamms5BarKinematics::ComputeEndpoint(Spec, FVector2D::ZeroVector, bValid);
		// The controller's robot frame mirrors fore/aft on a linkage whose
		// TranslationSign is negative (URamms5BarLinkageController::ToRobot).
		Out = FVector2D(Local.X * (Spec.TranslationSign < 0.0f ? -1.0 : 1.0), Local.Y);
		return bValid;
	}
} // namespace RammsCurb
