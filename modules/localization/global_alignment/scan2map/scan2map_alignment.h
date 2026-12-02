// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0.

#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "Eigen/Geometry"
#include "modules/localization/global_alignment/scan2map/core/diagnostic_regional_search.h"
#include "modules/localization/global_alignment/scan2map/core/scan_to_map.h"

namespace apollo::localization::scan2map {

namespace map = ::openloc::localization::map;

struct OdomPose {
  int64_t timestamp_ns = 0;
  std::string clock_domain;
  std::string session;
  uint64_t generation = 0;
  Eigen::Isometry3d odom_from_base = Eigen::Isometry3d::Identity();
};

struct DeskewedScan {
  int64_t timestamp_ns = 0;
  std::string clock_domain;
  std::string session;
  uint64_t generation = 0;
  uint64_t sequence = 0;
  std::string cloud_frame;
  map::PointCloud::ConstPtr points;
};

struct MatchResult {
  std::string reason;
  std::string detail;
  map::ScanToMapResult registration;
  std::optional<Eigen::Isometry3d> map_from_odom;
  std::optional<Eigen::Isometry3d> map_from_base;
  double correction_weight = 1.0;
};

struct GroundConstraintConfig {
  double base_height_m = 0.0;
  double roll_rad = 0.0;
  double pitch_rad = 0.0;
  double weight = 0.0;
  double maximum_height_error_m = 0.0;
  double maximum_tilt_error_rad = 0.0;
  double maximum_match_age_sec = 0.0;
};

class AlignmentSmoother {
 public:
  explicit AlignmentSmoother(double time_constant_sec);
  Eigen::Isometry3d Update(int64_t timestamp_ns,
                           const Eigen::Isometry3d& target,
                           double weight = 1.0);
  const std::optional<Eigen::Isometry3d>& output() const { return output_; }
  void Reset();

 private:
  double time_constant_sec_;
  int64_t last_timestamp_ns_ = 0;
  std::optional<Eigen::Isometry3d> output_;
};

// Mutating calls are serialized; PredictSmoothed may run concurrently.
// Poses are diagnostic; no covariance is qualified.
class Scan2MapAlignment {
 public:
  // The guard executes the commit synchronously, at most once, when valid.
  using CommitGuard = std::function<bool(const std::function<void()>&)>;

  explicit Scan2MapAlignment(
      const map::ScanToMapConfig& config,
      double smoothing_time_constant_sec = 0.0,
      std::optional<double> full_weight_rmse_m = {},
      std::optional<GroundConstraintConfig> ground = {},
      std::optional<double> full_weight_condition_ratio = {},
      map::DiagnosticRegistrationFactory registration_factory = {});

  bool Configure(const map::MapMetadata& metadata,
                 map::PointCloud::ConstPtr map_cloud, std::string* error,
                 const map::DiagnosticRegionConfig* region = nullptr);
  bool Initialize(const OdomPose& odom, int64_t seed_timestamp_ns,
                  const std::string& seed_clock_domain,
                  const Eigen::Isometry3d& map_from_base, std::string* error);
  MatchResult Match(const OdomPose& odom, const DeskewedScan& scan,
                    const CommitGuard& commit_guard = {});
  map::DiagnosticRegionResult Relocalize(const OdomPose& odom,
                                         const DeskewedScan& scan);
  void RetryRegionalSearch();
  void NextRegionalSearchCycle();
  std::optional<Eigen::Isometry3d> PredictMapFromBase(
      const OdomPose& odom) const;
  std::optional<MatchResult> PredictSmoothed(const OdomPose& odom,
                                             int64_t max_age_ns) const;
  bool ReplaceMap(const map::MapMetadata& metadata,
                  map::PointCloud::ConstPtr cloud, std::string* error);
  void Reset();

 private:
  struct PredictionState {
    Eigen::Isometry3d map_from_odom;
    int64_t last_match_time_ns;
    std::string clock_domain;
    std::string session;
    uint64_t generation;
  };
  void StorePrediction(const Eigen::Isometry3d& map_from_odom);

  map::ScanToMapLocalizer matcher_;
  std::unique_ptr<map::DiagnosticRegionalSearch> regional_search_;
  AlignmentSmoother smoother_;
  bool regional_frame_supported_ = false;
  map::MapMetadata metadata_;
  std::optional<double> full_weight_rmse_m_;
  double maximum_rmse_m_ = 0.0;
  std::optional<double> full_weight_condition_ratio_;
  double minimum_condition_ratio_ = 0.0;
  std::optional<GroundConstraintConfig> ground_;
  int64_t last_match_time_ns_ = 0;
  bool configured_ = false;
  std::optional<Eigen::Isometry3d> alignment_;
  std::string clock_domain_;
  std::string session_;
  uint64_t generation_ = 0;
  uint64_t last_sequence_ = 0;
  int64_t last_time_ns_ = 0;
  mutable std::mutex prediction_mutex_;
  std::optional<PredictionState> prediction_;
};

}  // namespace apollo::localization::scan2map
