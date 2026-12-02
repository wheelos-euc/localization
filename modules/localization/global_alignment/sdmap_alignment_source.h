// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "modules/localization/proto/localization_config.pb.h"
#include "wheelos_msgs/sensor_msgs/gnss_best_pose.pb.h"

#include "modules/localization/global_alignment/global_alignment_types.h"
#include "modules/localization/global_alignment/utm_projector.h"
#include "modules/localization/odom/sliding_window_odom_buffer.h"

namespace apollo::localization::global_alignment {

struct SdMapRoadSegment {
  uint64_t id = 0;
  double x1 = 0.0;
  double y1 = 0.0;
  double x2 = 0.0;
  double y2 = 0.0;
  bool bidirectional = true;
};

// Read-only bypass SDMap trajectory-shape corridor matcher.
// Evaluates a local odom_2d trajectory window (e.g. 40 m) seeded by KF prior
// or coarse GNSS against candidate road polyline segments, rejects ambiguous
// forks, reports sdmap_corridor_consistent, and outputs only weak 1D lateral
// corridor constraints (sigma_perp >= 4.5 m).
class SdMapAlignmentSource final : public GlobalAlignmentSource {
 public:
  SdMapAlignmentSource() = default;

  bool Init(const local_odom::SdMapMatchConfig& config,
            const std::string& odom_frame, bool diagnostic_only,
            std::string* error);

  void SetRoadSegments(std::vector<SdMapRoadSegment> segments);

  local_odom::GlobalAlignmentSourceType source_type() const override {
    return local_odom::GLOBAL_ALIGNMENT_SDMAP_MATCH;
  }
  std::string name() const override { return "sdmap_match"; }
  bool enabled() const override { return config_.enabled(); }
  void Reset() override;

  GlobalAlignmentEstimate Update(
      int64_t ref_time_ns,
      const local_odom::SlidingWindowOdomBuffer& odom_buffer,
      const GlobalAlignmentEstimate* kf_prior,
      const apollo::drivers::gnss::GnssBestPose* coarse_gnss,
      bool* corridor_consistent_out);

  GlobalAlignmentEstimate UpdateGnss(
      const apollo::drivers::gnss::GnssBestPose& gnss,
      const local_odom::SlidingWindowOdomBuffer& odom_buffer);

 private:
  local_odom::SdMapMatchConfig config_;
  std::string odom_frame_ = "odom_2d";
  bool diagnostic_only_ = true;
  UtmProjector projector_;
  std::vector<SdMapRoadSegment> road_segments_;

  bool has_yaw_offset_ = false;
  double yaw_global_from_odom_ = 0.0;
  std::string active_session_;
  uint64_t active_generation_ = 0;
  uint64_t last_matched_segment_id_ = 0;

  bool has_last_gnss_ = false;
  int64_t last_gnss_time_ns_ = 0;

  bool has_prev_course_ = false;
  double prev_gnss_x_ = 0.0;
  double prev_gnss_y_ = 0.0;
  double prev_odom_ant_x_ = 0.0;
  double prev_odom_ant_y_ = 0.0;
};

}  // namespace apollo::localization::global_alignment
