// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0.

#pragma once

#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "modules/localization/global_alignment/scan2map/scan2map_alignment.h"

namespace apollo::localization::scan2map {

struct SubmapSearchConfig {
  map::DiagnosticRegionConfig region;
  Eigen::Vector3d translation_step_m = Eigen::Vector3d::Zero();
  double yaw_step_rad = 0.0;
  size_t maximum_grid_poses = 0;
  size_t grid_poses_per_scan = 0;
  size_t coarse_points = 0;
  size_t minimum_coarse_points = 0;
  double maximum_coarse_range_m = 0.0;
  double coarse_minimum_overlap = 0.0;
  double minimum_observed_fraction = 0.0;
  size_t maximum_candidates = 0;
  double candidate_distance_m = 0.0;
  double candidate_yaw_rad = 0.0;
  size_t minimum_scans = 0;
  double minimum_duration_sec = 0.0;
  double maximum_duration_sec = 0.0;
  double minimum_translation_m = 0.0;
  double minimum_rotation_rad = 0.0;
  double voxel_size_m = 0.0;
  size_t maximum_scan_points = 0;
  size_t maximum_submap_points = 0;
  double high_overlap = 0.0;
  double minimum_overlap_gap = 0.0;
};

struct SubmapSearchResult {
  std::string status;
  std::string detail;
  size_t grid_evaluated = 0;
  size_t grid_total = 0;
  size_t insufficient_coverage = 0;
  size_t candidates = 0;
  size_t scans = 0;
  std::optional<Eigen::Isometry3d> map_from_base;
};

// Calls must be serialized. Matchers must be distinct, independently owned,
// and configured equivalently for the same map. still_fresh must be thread-safe
// when extra matchers are supplied.
class SubmapRelocalizer {
 public:
  SubmapRelocalizer(const SubmapSearchConfig& config,
                    const map::MapMetadata& metadata,
                    const map::PointCloud& cloud);
  ~SubmapRelocalizer();
  SubmapRelocalizer(const SubmapRelocalizer&) = delete;
  SubmapRelocalizer& operator=(const SubmapRelocalizer&) = delete;

  SubmapSearchResult Observe(
      const OdomPose& odom, const DeskewedScan& scan,
      map::ScanToMapLocalizer* matcher,
      const std::function<bool()>& still_fresh = {},
      const std::vector<map::ScanToMapLocalizer*>& extra_matchers = {});
  void Reset();

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace apollo::localization::scan2map
