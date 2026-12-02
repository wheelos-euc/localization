// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#include "modules/localization/odom/fast_lio2/chassis_wheel_adapter.h"

#include <cmath>
#include <string>
#include <vector>

namespace apollo::localization::fast_lio2 {
namespace {

bool ApplyWheelDirection(double raw_speed,
                         apollo::canbus::WheelSpeed::WheelSpeedType direction,
                         apollo::canbus::Chassis::GearPosition gear,
                         double* signed_speed) {
  if (!std::isfinite(raw_speed) || raw_speed < 0.0) return false;
  switch (direction) {
    case apollo::canbus::WheelSpeed::STANDSTILL:
      *signed_speed = 0.0;
      return true;
    case apollo::canbus::WheelSpeed::FORWARD:
      *signed_speed = raw_speed;
      return true;
    case apollo::canbus::WheelSpeed::BACKWARD:
      *signed_speed = -raw_speed;
      return true;
    case apollo::canbus::WheelSpeed::INVALID:
    default:
      if (gear == apollo::canbus::Chassis::GEAR_REVERSE) {
        *signed_speed = -raw_speed;
        return true;
      }
      if (gear == apollo::canbus::Chassis::GEAR_DRIVE ||
          gear == apollo::canbus::Chassis::GEAR_LOW ||
          gear == apollo::canbus::Chassis::GEAR_PARKING ||
          gear == apollo::canbus::Chassis::GEAR_NEUTRAL) {
        *signed_speed = raw_speed;
        return true;
      }
      return false;
  }
}

}  // namespace

bool DecodeChassisWheelSample(const apollo::canbus::Chassis& chassis,
                              const WheelAdapterConfig& config,
                              int64_t fallback_receive_ns, uint64_t sequence,
                              WheelSample* out, std::string* error) {
  const auto fail = [error](const std::string& reason) {
    if (error != nullptr) *error = reason;
    return false;
  };
  if (out == nullptr || !std::isfinite(config.speed_variance) ||
      config.speed_variance <= 0.0 || !std::isfinite(config.can_delay_s) ||
      config.can_delay_s < 0.0 || sequence == 0) {
    return fail("invalid wheel adapter output or configuration");
  }

  int64_t measurement_ns = fallback_receive_ns;
  if (chassis.has_header() && chassis.header().has_timestamp_sec()) {
    const double sec = chassis.header().timestamp_sec();
    if (!std::isfinite(sec) || sec <= 0.0) {
      return fail("chassis header timestamp is invalid");
    }
    measurement_ns = static_cast<int64_t>(std::llround(sec * 1e9));
  }
  measurement_ns -=
      static_cast<int64_t>(std::llround(config.can_delay_s * 1e9));
  if (measurement_ns <= 0) {
    return fail("chassis timestamp is missing or invalid after CAN delay");
  }

  const auto gear = chassis.has_gear_location()
                        ? chassis.gear_location()
                        : apollo::canbus::Chassis::GEAR_NONE;
  if (gear == apollo::canbus::Chassis::GEAR_INVALID) {
    return fail("chassis gear is GEAR_INVALID");
  }

  WheelSample sample;
  sample.measurement_time_unix_ns = measurement_ns;
  sample.sequence = sequence;
  sample.variance = config.speed_variance;
  sample.brake_engaged =
      (chassis.has_parking_brake() && chassis.parking_brake()) ||
      (chassis.has_brake_percentage() &&
       std::isfinite(chassis.brake_percentage()) &&
       chassis.brake_percentage() > 0.5F) ||
      gear == apollo::canbus::Chassis::GEAR_PARKING;

  bool have_speed = false;
  std::vector<double> valid_wheels;
  if (chassis.has_wheel_speed()) {
    const auto& ws = chassis.wheel_speed();
    double rl = 0.0;
    double rr = 0.0;
    bool rl_ok = ws.is_wheel_spd_rl_valid() &&
                 ApplyWheelDirection(ws.wheel_spd_rl(), ws.wheel_direction_rl(),
                                     gear, &rl);
    bool rr_ok = ws.is_wheel_spd_rr_valid() &&
                 ApplyWheelDirection(ws.wheel_spd_rr(), ws.wheel_direction_rr(),
                                     gear, &rr);
    if (rl_ok) valid_wheels.push_back(rl);
    if (rr_ok) valid_wheels.push_back(rr);

    double fl = 0.0;
    double fr = 0.0;
    if (ws.is_wheel_spd_fl_valid() &&
        ApplyWheelDirection(ws.wheel_spd_fl(), ws.wheel_direction_fl(), gear,
                            &fl)) {
      valid_wheels.push_back(fl);
    }
    if (ws.is_wheel_spd_fr_valid() &&
        ApplyWheelDirection(ws.wheel_spd_fr(), ws.wheel_direction_fr(), gear,
                            &fr)) {
      valid_wheels.push_back(fr);
    }

    if (rl_ok && rr_ok) {
      if (std::abs(rl - rr) > config.slip_diff_threshold_mps) {
        sample.wheel_slip_detected = true;
        return fail("rear wheel left/right speed mismatch indicates slip");
      }
      sample.speed_mps = 0.5 * (rl + rr);
      have_speed = true;
    }
  }

  if (!have_speed) {
    if (!chassis.has_speed_mps() || !std::isfinite(chassis.speed_mps())) {
      return fail("chassis has neither valid rear wheel speeds nor speed_mps");
    }
    const double raw = static_cast<double>(chassis.speed_mps());
    if (gear == apollo::canbus::Chassis::GEAR_REVERSE && raw > 0.0) {
      sample.speed_mps = -raw;
    } else if (gear == apollo::canbus::Chassis::GEAR_NONE && raw >= 0.0) {
      sample.speed_mps = raw;
      sample.direction_ambiguous = (raw > config.zupt_speed_threshold_mps);
    } else {
      sample.speed_mps = raw;
    }
    have_speed = true;
  }

  if (chassis.has_throttle_percentage() &&
      std::isfinite(chassis.throttle_percentage()) &&
      chassis.throttle_percentage() > 1.0F &&
      gear != apollo::canbus::Chassis::GEAR_PARKING) {
    sample.brake_engaged = false;
  }

  if (!std::isfinite(sample.speed_mps)) {
    return fail("decoded chassis speed is non-finite");
  }

  if (valid_wheels.size() >= 4) {
    sample.all_four_wheels_zero = true;
    for (double v : valid_wheels) {
      if (std::abs(v) > config.zupt_speed_threshold_mps) {
        sample.all_four_wheels_zero = false;
        break;
      }
    }
  } else {
    sample.all_four_wheels_zero =
        std::abs(sample.speed_mps) <= config.zupt_speed_threshold_mps;
  }

  sample.valid = true;
  *out = sample;
  return true;
}

}  // namespace apollo::localization::fast_lio2
