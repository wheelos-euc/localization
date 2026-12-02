// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#pragma once

#include <cstdint>
#include <string>

#include "wheelos_msgs/chassis_msgs/chassis.pb.h"

namespace apollo::localization::fast_lio2 {

struct WheelSample {
  int64_t measurement_time_unix_ns = 0;
  uint64_t sequence = 0;
  // Signed longitudinal speed at the rear axle (m/s, forward positive).
  double speed_mps = 0.0;
  double variance = 0.01;
  bool all_four_wheels_zero = false;
  bool brake_engaged = false;
  bool wheel_slip_detected = false;
  bool direction_ambiguous = false;
  bool valid = false;
};

struct WheelAdapterConfig {
  double speed_variance = 0.01;
  double slip_diff_threshold_mps = 0.4;
  double zupt_speed_threshold_mps = 0.02;
  double can_delay_s = 0.025;
};

bool DecodeChassisWheelSample(const apollo::canbus::Chassis& chassis,
                              const WheelAdapterConfig& config,
                              int64_t fallback_receive_ns, uint64_t sequence,
                              WheelSample* out, std::string* error);

}  // namespace apollo::localization::fast_lio2
