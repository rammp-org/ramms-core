// Copyright Epic Games, Inc. All Rights Reserved.

#include "Level/RammsLevelControls.h"

#include "RammsControlIds.h"
#include "RammsLevelAssistComponent.h"

namespace RammsLevel
{
	FName AssistControlId()
	{
		return FName("level.assist");
	}

	FName StatusControlId()
	{
		return FName("level.status");
	}

	FName StateControlId()
	{
		return FName("level.state");
	}

	FName TiltControlId()
	{
		return FName("level.tilt");
	}

	FName ReachControlId()
	{
		return FName("level.reach");
	}

	FName SpeedScaleRequester()
	{
		static const FName Name(TEXT("level"));
		return Name;
	}

	FName SpeedScaleControlId()
	{
		return FName("level.speed_scale");
	}

	FName PreferencePitchControlId()
	{
		return FName("level.pref.pitch");
	}

	FName PreferenceRollControlId()
	{
		return FName("level.pref.roll");
	}

	FName SeatTrimControlId()
	{
		return FName("level.seat_trim");
	}

	FName RiderTiltControlId()
	{
		return FName("level.rider_tilt");
	}

	FVector2D ClampPreference(const FVector2D& PreferenceDeg, const FVector2D& MaxPreferenceDeg)
	{
		const FVector2D Finite(FMath::IsFinite(PreferenceDeg.X) ? PreferenceDeg.X : 0.0, FMath::IsFinite(PreferenceDeg.Y) ? PreferenceDeg.Y : 0.0);
		return FromLaw(rammp::level::clamp_axes(ToLaw(Finite), ToLaw(MaxPreferenceDeg)));
	}

	FTuning MakeTuning(const FRammsLevelTuning& Tuning, const FVector2D& PreferenceDeg)
	{
		FTuning Out;
		Out.level_reference_deg = ToLaw(Tuning.LevelReferenceDeg + ClampPreference(PreferenceDeg, Tuning.MaxPreferenceDeg));
		Out.feed_forward_gain = Tuning.FeedForwardGain;
		Out.proportional_gain = Tuning.ProportionalGain;
		Out.integral_gain = Tuning.IntegralGain;
		Out.integral_max_deg = Tuning.IntegralMaxDeg;
		Out.deadband_deg = Tuning.DeadbandDeg;
		Out.attitude_filter_seconds = Tuning.AttitudeFilterSeconds;
		Out.terrain_filter_seconds = Tuning.TerrainFilterSeconds;
		Out.max_correction_deg = ToLaw(Tuning.MaxCorrectionDeg);
		Out.max_correction_rate_deg_per_sec = Tuning.MaxCorrectionRateDegPerSec;
		Out.leg_rate_fraction = Tuning.LegRateFraction;
		Out.max_tilt_deg = Tuning.MaxTiltDeg;
		Out.tilt_rate_deg_per_sec = Tuning.TiltRateDegPerSec;
		Out.tilt_accel_deg_per_sec2 = Tuning.TiltAccelDegPerSec2;
		Out.leg_range_margin_cm = Tuning.LegRangeMarginCm;
		Out.soft_zone_cm = Tuning.SoftZoneCm;
		Out.support_band_in_cm = Tuning.SupportBandInCm;
		Out.support_band_out_cm = Tuning.SupportBandOutCm;
		Out.min_lifted_clearance_cm = Tuning.MinLiftedClearanceCm;
		Out.min_belly_clearance_cm = Tuning.MinBellyClearanceCm;
		Out.ride_height_up_cm = Tuning.RideHeightUpCm;
		Out.ride_height_down_cm = Tuning.RideHeightDownCm;
		Out.ride_height_rate_cm_per_sec = Tuning.RideHeightRateCmPerSec;
		Out.min_speed_scale = Tuning.MinSpeedScale;
		Out.speed_cap_error_deg = Tuning.SpeedCapErrorDeg;
		Out.speed_cap_error_full_deg = Tuning.SpeedCapErrorFullDeg;
		Out.speed_scale_rise_per_sec = Tuning.SpeedScaleRisePerSec;
		Out.settle_error_deg = Tuning.SettleErrorDeg;
		Out.settle_seconds = Tuning.SettleSeconds;
		Out.wake_error_deg = Tuning.WakeErrorDeg;
		Out.fault_tilt_deg = Tuning.FaultTiltDeg;
		Out.fault_seconds = Tuning.FaultSeconds;
		Out.measurement_loss_seconds = Tuning.MeasurementLossSeconds;
		Out.seat_covers_transients = Tuning.bSeatCoversTransients;
		Out.seat_trim_max_deg = Tuning.SeatTrimMaxDeg;
		Out.seat_trim_rate_deg_per_sec = Tuning.SeatTrimRateDegPerSec;
		Out.seat_filter_seconds = Tuning.SeatFilterSeconds;
		return Out;
	}

	void DescribeControls(FRammsControlSurface& OutSurface, bool bOn, const FVector2D& MaxPreferenceDeg, bool bSeat)
	{
		const FName Group = RammsControlIds::Groups::Drive();
		// After the drive mode's own controls in the group.
		int32 Order = 20;

		FRammsControlAxis Switch;
		Switch.Id = AssistControlId();
		Switch.Group = Group;
		Switch.DisplayName = NSLOCTEXT("Ramms", "LevelAssist", "Level assist");
		Switch.Kind = ERammsControlKind::Enum;
		Switch.Units = ERammsControlUnits::None;
		Switch.Order = Order++;
		Switch.EnumLabels = { NSLOCTEXT("Ramms", "LevelAssistOff", "Off"), NSLOCTEXT("Ramms", "LevelAssistOn", "On") };
		Switch.Range = FVector2D(0.0, 1.0);
		Switch.DefaultValue = bOn ? 1.0f : 0.0f;
		OutSurface.Add(Switch);

		FRammsControlAxis Status;
		Status.Id = StatusControlId();
		Status.Group = Group;
		Status.DisplayName = NSLOCTEXT("Ramms", "LevelStatus", "Level status");
		Status.Kind = ERammsControlKind::Text;
		Status.Units = ERammsControlUnits::None;
		Status.bReadOnly = true;
		Status.Order = Order++;
		Status.Range = FVector2D(0.0, static_cast<double>(ERammsControlTextSeverity::Fault));
		OutSurface.Add(Status);

		// The rider's preferred tilt: targets that hold until changed.
		auto Preference = [&](FName Id, const FText& Name, double MaxDeg) {
			FRammsControlAxis Slider;
			Slider.Id = Id;
			Slider.Group = Group;
			Slider.DisplayName = Name;
			Slider.Kind = ERammsControlKind::Position;
			Slider.Units = ERammsControlUnits::Degrees;
			const double Limit = FMath::Max(0.0, MaxDeg);
			Slider.Range = FVector2D(-Limit, Limit);
			Slider.DefaultValue = 0.0f;
			Slider.Order = Order++;
			OutSurface.Add(Slider);
		};
		Preference(PreferencePitchControlId(), NSLOCTEXT("Ramms", "LevelPrefPitch", "Preferred tilt, back (+) or forward"), MaxPreferenceDeg.X);
		Preference(PreferenceRollControlId(), NSLOCTEXT("Ramms", "LevelPrefRoll", "Preferred tilt, sideways"), MaxPreferenceDeg.Y);

		FRammsControlAxis State;
		State.Id = StateControlId();
		State.Group = Group;
		State.DisplayName = NSLOCTEXT("Ramms", "LevelState", "Levelling");
		State.Kind = ERammsControlKind::Enum;
		State.Units = ERammsControlUnits::None;
		State.bReadOnly = true;
		State.Order = Order++;
		// In EState's order: the control's value is the state's number.
		State.EnumLabels = { NSLOCTEXT("Ramms", "LevelStateOff", "Off"), NSLOCTEXT("Ramms", "LevelStateActive", "Active"),
			NSLOCTEXT("Ramms", "LevelStateHolding", "Holding"), NSLOCTEXT("Ramms", "LevelStateReleasing", "Releasing"),
			NSLOCTEXT("Ramms", "LevelStateYielded", "Yielded"), NSLOCTEXT("Ramms", "LevelStateSuspended", "Suspended"),
			NSLOCTEXT("Ramms", "LevelStateFaulted", "Faulted") };
		State.Range = FVector2D(0.0, State.EnumLabels.Num() - 1);
		OutSurface.Add(State);

		auto Value = [&](FName Id, const FText& Name, ERammsControlUnits Units, const FVector2D& Range, float Default) {
			FRammsControlAxis Axis;
			Axis.Id = Id;
			Axis.Group = Group;
			Axis.DisplayName = Name;
			Axis.Kind = ERammsControlKind::Continuous;
			Axis.Units = Units;
			Axis.Range = Range;
			Axis.DefaultValue = Default;
			Axis.bReadOnly = true;
			Axis.Order = Order++;
			OutSurface.Add(Axis);
		};
		Value(TiltControlId(), NSLOCTEXT("Ramms", "LevelTilt", "Base tilt"), ERammsControlUnits::Degrees, FVector2D(0.0, 45.0), 0.0f);
		Value(ReachControlId(), NSLOCTEXT("Ramms", "LevelReach", "Levelling reach left"), ERammsControlUnits::None, FVector2D(0.0, 1.0), 1.0f);
		Value(SpeedScaleControlId(), NSLOCTEXT("Ramms", "LevelSpeedScale", "Level speed limit"), ERammsControlUnits::None, FVector2D(0.0, 1.0), 1.0f);
		if (bSeat)
		{
			// Where the seat holds part of the rider's attitude, "Base tilt" is
			// not the rider's: say theirs too, and what the seat adds.
			Value(RiderTiltControlId(), NSLOCTEXT("Ramms", "LevelRiderTilt", "Rider tilt"), ERammsControlUnits::Degrees, FVector2D(0.0, 45.0), 0.0f);
			Value(SeatTrimControlId(), NSLOCTEXT("Ramms", "LevelSeatTrim", "Level seat trim, back (+) or forward"), ERammsControlUnits::Degrees, FVector2D(-45.0, 45.0), 0.0f);
		}
	}

	const TCHAR* ReachLimitWords(EReachLimit Limit)
	{
		switch (Limit)
		{
			case EReachLimit::LEG_TRAVEL:
				return TEXT("a leg is at the end of its travel");
			case EReachLimit::LIFTED_CLEARANCE:
				return TEXT("a raised wheel would come too near the ground");
			case EReachLimit::UNDERSIDE:
				return TEXT("the underside would come too near the ground");
			case EReachLimit::AXIS_LIMIT:
				return TEXT("the most correction allowed");
			case EReachLimit::NONE:
			default:
				return TEXT("");
		}
	}

	FString StatusLine(const FStatusFacts& Facts, ERammsControlTextSeverity& OutSeverity)
	{
		using ESeverity = ERammsControlTextSeverity;
		OutSeverity = ESeverity::Info;
		if (!Facts.CannotLevel.IsEmpty())
		{
			OutSeverity = ESeverity::Fault;
			return TEXT("Level: ") + Facts.CannotLevel;
		}
		// A raised wheel on the ground is said before anything else about the
		// reach: it is why the tilt is being given back, and the drive slowed.
		const bool bLevelling = Facts.Status == EStatus::LEVELLING || Facts.Status == EStatus::SETTLED || Facts.Status == EStatus::AT_REACH || Facts.Status == EStatus::PAST_REACH;
		if (Facts.bWheelDown && bLevelling)
		{
			OutSeverity = ESeverity::Attention;
			return TEXT("A raised wheel is on the ground: giving the tilt back to lift it clear");
		}
		switch (Facts.Status)
		{
			case EStatus::LEVELLING:
				return TEXT("Levelling");
			case EStatus::SETTLED:
				return TEXT("Level, at rest");
			case EStatus::AT_REACH:
			{
				// The base is held off level on purpose: say by how much the
				// rider is, once that is a degree or more, and what stops the
				// legs. Where a seat makes the base's tilt up for the rider,
				// say that instead: they are level, and owed why the seat moved.
				OutSeverity = ESeverity::Attention;
				FString		 Line = TEXT("At the end of levelling reach");
				const double RiderOffDeg = Facts.RiderOffDeg >= 0.0 ? Facts.RiderOffDeg : Facts.OffReferenceDeg;
				if (RiderOffDeg >= 0.95)
				{
					Line += FString::Printf(TEXT(", %.0f deg off"), RiderOffDeg);
				}
				else if (Facts.RiderOffDeg >= 0.0 && Facts.OffReferenceDeg >= 0.95)
				{
					Line += FString::Printf(TEXT(", the seat making up %.0f deg"), Facts.OffReferenceDeg);
				}
				if (Facts.ReachLimit != EReachLimit::NONE)
				{
					Line += FString::Printf(TEXT(": %s"), ReachLimitWords(Facts.ReachLimit));
				}
				return Line;
			}
			case EStatus::PAST_REACH:
			{
				OutSeverity = ESeverity::Attention;
				FString Line = FString::Printf(TEXT("Slope past levelling reach: %.0f deg"), Facts.OffReferenceDeg);
				if (Facts.ReachLimit != EReachLimit::NONE)
				{
					Line += FString::Printf(TEXT(" (%s)"), ReachLimitWords(Facts.ReachLimit));
				}
				return Line;
			}
			case EStatus::TILT_FAULT:
				OutSeverity = ESeverity::Fault;
				return FString::Printf(TEXT("Tilted %.0f deg: this slope is far past levelling reach"), Facts.OffReferenceDeg);
			case EStatus::HOLDING:
				return TEXT("Holding: reading the tilt");
			case EStatus::ATTITUDE_LOST:
				OutSeverity = ESeverity::Attention;
				return TEXT("Holding: the tilt cannot be read");
			case EStatus::RELEASING:
				return Facts.bOn ? TEXT("Returning to the drive stance: not levelling in this drive mode") : TEXT("Returning to the drive stance");
			case EStatus::YIELDED:
				return TEXT("Standing by: a curb crossing has the legs");
			case EStatus::WAITING:
				if (Facts.bModeNotLevelled)
				{
					return TEXT("Waiting: not levelling in this drive mode");
				}
				return Facts.bStanceChanging ? TEXT("Waiting: the drive mode is taking its stance") : TEXT("Waiting: the tilt cannot be read yet");
			case EStatus::DIVERGED:
				OutSeverity = ESeverity::Fault;
				return TEXT("Stopped: levelling was making the tilt worse. Switch it off and on to try again.");
			case EStatus::OFF:
			default:
				return TEXT("Off");
		}
	}
} // namespace RammsLevel
