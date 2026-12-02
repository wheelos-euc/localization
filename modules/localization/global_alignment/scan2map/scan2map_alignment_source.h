// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "modules/localization/proto/local_odometry.pb.h"
#include "modules/localization/proto/localization_config.pb.h"

#include "modules/localization/global_alignment/global_alignment_types.h"
#include "modules/localization/global_alignment/scan2map/scan2map_alignment.h"
#include "modules/localization/global_alignment/scan2map/submap_relocalizer.h"
#include "modules/localization/global_alignment/scan2map/tiled_map.h"
#include "modules/localization/odom/sliding_window_odom_buffer.h"

namespace apollo::localization::global_alignment {

// In-process Scan2Map global alignment source (merged from
// indoor_localization). Consumes exact-timestamp ODOM3D + deskewed base_link
// LiDAR clouds, resolves 6-DoF T_global_from_odom3d via manual seed, regional
// search, or moving submap relocalization + ICP/SmallGICP tracking, and
// projects it into the tangent-plane T_odom2d_from_global pair at the current
// ODOM anchor.
class Scan2MapAlignmentSource final : public GlobalAlignmentSource {
 public:
  Scan2MapAlignmentSource() = default;

  bool Init(const local_odom::Scan2MapConfig& config,
            const std::string& odom_frame, const std::string& base_frame,
            bool diagnostic_only, std::string* error,
            scan2map::map::DiagnosticRegistrationFactory factory = {});

  local_odom::GlobalAlignmentSourceType source_type() const override {
    return local_odom::GLOBAL_ALIGNMENT_SCAN2MAP;
  }
  std::string name() const override { return "scan2map"; }
  bool enabled() const override { return config_.enabled(); }
  void Reset() override;

  bool SubmitManualSeed(int64_t timestamp_ns, const std::string& clock_domain,
                        const Eigen::Isometry3d& map_from_base);

  GlobalAlignmentEstimate ProcessScan(
      const local_odom::OdomSample& odom_at_scan,
      const scan2map::map::PointCloud::ConstPtr& deskewed_scan_base,
      uint64_t scan_sequence, const std::string& clock_domain,
      const local_odom::SlidingWindowOdomBuffer& odom_buffer,
      local_odom::Scan2MapDiagnostic* diagnostic_out);

 private:
  void ResetTracking();
  void FillDiagnostic(int64_t timestamp_ns, const std::string& status,
                      const std::string& detail,
                      const scan2map::MatchResult* match,
                      local_odom::Scan2MapDiagnostic* diag);

  local_odom::Scan2MapConfig config_;
  std::string odom_frame_ = "odom_2d";
  std::string base_frame_ = "base_link";
  bool diagnostic_only_ = true;

  std::unique_ptr<scan2map::Scan2MapAlignment> alignment_;
  std::unique_ptr<scan2map::SubmapRelocalizer> submap_search_;
  std::unique_ptr<scan2map::map::ScanToMapLocalizer> submap_matcher_;
  std::vector<std::unique_ptr<scan2map::map::ScanToMapLocalizer>>
      submap_extra_matchers_;
  std::unique_ptr<scan2map::TiledMap> tiled_map_;
  scan2map::map::PointCloud::ConstPtr overview_cloud_;
  std::optional<scan2map::TiledMap::Key> active_tile_;

  bool seed_initialized_ = false;
  bool seed_failure_reported_ = false;
  uint32_t consecutive_failures_ = 0;
  uint32_t search_retry_frames_ = 0;
  uint64_t diagnostic_seq_ = 0;

  std::mutex seed_mutex_;
  bool has_pending_seed_ = false;
  int64_t pending_seed_timestamp_ns_ = 0;
  std::string pending_seed_clock_domain_;
  Eigen::Isometry3d pending_seed_ = Eigen::Isometry3d::Identity();
};

}  // namespace apollo::localization::global_alignment
