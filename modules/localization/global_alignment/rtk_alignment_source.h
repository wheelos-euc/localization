// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#pragma once

#include <cstdint>
#include <deque>
#include <string>

#include "modules/localization/proto/localization_config.pb.h"
#include "modules/localization/proto/localization_health.pb.h"
#include "wheelos_msgs/sensor_msgs/gnss_best_pose.pb.h"
#include "wheelos_msgs/sensor_msgs/heading.pb.h"

#include "modules/localization/global_alignment/global_alignment_types.h"
#include "modules/localization/global_alignment/utm_projector.h"
#include "modules/localization/odom/sliding_window_odom_buffer.h"

namespace apollo::localization::global_alignment {

// Read-only RTK/GNSS + optional dual-antenna heading bypass source.
// Queries SlidingWindowOdomBuffer at the exact GNSS measurement timestamp,
// cross-checks GNSS vs ODOM relative displacement, validates dual-antenna
// baseline, initializes heading via 2D Umeyama SVD when needed, and removes
// antenna-to-base_link lever-arm offset.
class RtkAlignmentSource final : public GlobalAlignmentSource {
 public:
  RtkAlignmentSource() = default;

  bool Init(const local_odom::RtkAlignmentConfig& config,
            const std::string& odom_frame, bool diagnostic_only,
            std::string* error);

  local_odom::GlobalAlignmentSourceType source_type() const override {
    return local_odom::GLOBAL_ALIGNMENT_RTK;
  }
  std::string name() const override { return "rtk"; }
  bool enabled() const override { return config_.enabled(); }
  void Reset() override;

  bool UpdateHeading(const apollo::drivers::gnss::Heading& heading);
  void InvalidateHeading(int64_t measurement_time_ns);

  GlobalAlignmentEstimate UpdateGnss(
      const apollo::drivers::gnss::GnssBestPose& gnss,
      const local_odom::SlidingWindowOdomBuffer& odom_buffer);

  const apollo::localization::GnssHealth& latest_health() const {
    return latest_health_;
  }

 private:
  struct ConsistencyAnchor {
    int64_t time_ns = 0;
    double gx = 0.0;
    double gy = 0.0;
    double ox = 0.0;
    double oy = 0.0;
    double horiz_std = 0.1;
    bool odom_healthy = false;
  };

  bool TryUmeyamaSvdYaw(double* yaw_out, double* rms_out);

  local_odom::RtkAlignmentConfig config_;
  std::string odom_frame_ = "odom_2d";
  bool diagnostic_only_ = true;
  UtmProjector projector_;

  bool has_heading_ = false;
  int64_t heading_time_ns_ = 0;
  int64_t last_emitted_heading_time_ns_ = 0;
  double latest_heading_enu_rad_ = 0.0;
  double latest_heading_std_rad_ = 0.05;
  bool latest_baseline_valid_ = true;
  double latest_baseline_length_m_ = 0.0;
  double latest_baseline_error_m_ = 0.0;

  bool has_yaw_offset_ = false;
  double yaw_global_from_odom_ = 0.0;
  std::string active_session_;
  uint64_t active_generation_ = 0;

  bool has_last_gnss_ = false;
  int64_t last_gnss_time_ns_ = 0;

  std::deque<ConsistencyAnchor> consistency_window_;
  std::deque<ConsistencyAnchor> pending_reseed_window_;
  std::deque<ConsistencyAnchor> svd_pairs_;
  apollo::localization::GnssHealth latest_health_;
};

}  // namespace apollo::localization::global_alignment
