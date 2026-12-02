// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "modules/localization/proto/local_odometry.pb.h"
#include "modules/localization/proto/localization_health.pb.h"
#include "wheelos_msgs/localization_msgs/localization.pb.h"

#include "modules/localization/odom/fast_lio2/fast_lio2_wheel_estimator.h"

namespace apollo::localization::local_odom {

struct Odom2dState {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double heading = 0.0;
  double pitch = 0.0;
  double roll = 0.0;
  double vx_flu = 0.0;
  double vy_flu = 0.0;
  double wz_base = 0.0;
  double ax_flu = 0.0;
};

struct OdomSample {
  int64_t measurement_time_unix_ns = 0;
  uint64_t source_sequence = 0;
  std::string producer_session;
  uint64_t generation = 0;
  Eigen::Isometry3d odom3d_from_base = Eigen::Isometry3d::Identity();
  Eigen::Vector3d velocity_odom3d_base = Eigen::Vector3d::Zero();
  Eigen::Vector3d angular_velocity_base = Eigen::Vector3d::Zero();
  Eigen::Vector3d linear_acceleration_base = Eigen::Vector3d::Zero();
  Eigen::Vector3d gravity_odom3d = Eigen::Vector3d(0.0, 0.0, -9.81);
  Odom2dState odom_2d;
  double position_error_bound_m = 0.05;
  LocalOdometryHealth health = ODOM_UNINITIALIZED;
  bool zupt_locked = false;
  bool lidar_degraded = false;
  bool nhc_active = false;
  bool wheel_fused = false;
  bool stationary = false;
  bool ikdtree_frozen = false;
  bool wheel_slip = false;
  double longitudinal_eigenvalue = 0.0;
  int effective_features = 0;
  double wheel_scale = 1.0;
  double shadow_residual_m = 0.0;
  double wheel_residual_mps = 0.0;
  double nhc_vy_residual = 0.0;
  double last_scan_process_ms = 0.0;
  double max_imu_gap_ms = 0.0;
  double dist_since_degraded_m = 0.0;
  apollo::localization::OdomHealth::Level health_level =
      apollo::localization::OdomHealth::INITIALIZING;
  apollo::localization::OdomHealth::MotionState motion_state =
      apollo::localization::OdomHealth::MOVING;
  uint32_t health_reason_mask = apollo::localization::OdomHealth::REASON_NONE;
  bool calibration_yaw_warning = false;
  double calibration_yaw_bias_rad = 0.0;
  bool diagnostic_only = true;
};

struct Odom2dQueryResult {
  RelativePoseQueryStatus status = RELATIVE_POSE_INVALID_REQUEST;
  std::string detail;
  Odom2dState odom_2d;
  Eigen::Quaterniond orientation_odom3d_base = Eigen::Quaterniond::Identity();
  double position_error_bound_m = 0.0;
  LocalOdometryHealth health = ODOM_UNINITIALIZED;
  bool stationary = false;
};

struct Odom3dQueryResult {
  RelativePoseQueryStatus status = RELATIVE_POSE_INVALID_REQUEST;
  std::string detail;
  std::string producer_session;
  uint64_t generation = 0;
  Eigen::Isometry3d odom3d_from_base = Eigen::Isometry3d::Identity();
  Odom2dState odom_2d;
  double position_error_bound_m = 0.0;
  LocalOdometryHealth health = ODOM_UNINITIALIZED;
  bool stationary = false;
};

struct RelativePoseResult {
  RelativePoseQueryStatus status = RELATIVE_POSE_INVALID_REQUEST;
  Eigen::Isometry3d base_to_from = Eigen::Isometry3d::Identity();
  double dx_2d = 0.0;
  double dy_2d = 0.0;
  double dheading_2d = 0.0;
  std::string detail;
};

struct SlidingWindowBufferOptions {
  int64_t history_duration_ns = 10'000'000'000;
  std::size_t history_capacity = 4096;
  uint64_t maximum_interpolation_gap_ns = 100'000'000;
  double calibration_yaw_warn_threshold_rad = 0.005236;  // 0.3 deg
  double calibration_yaw_check_min_speed_mps = 1.0;
  double calibration_yaw_check_max_wz_radps = 0.05;
};

// Sliding 10-second SE(3) + tangent-plane flattened ODOM2D ring buffer.
// Converts sensor-origin L1 state to calibrated rear-axle FLU, enforces ZUPT
// output lock without jump on release, integrates 3D relative deltas on the
// road tangent manifold while preserving 3D pitch/roll, and serves bounded
// exposure-time interpolation queries.
class SlidingWindowOdomBuffer {
 public:
  explicit SlidingWindowOdomBuffer(const SlidingWindowBufferOptions& options);

  bool AddL1Estimate(const fast_lio2::L1OdomEstimate& l1,
                     const Eigen::Isometry3d& sensor_from_base,
                     const std::string& producer_session, uint64_t generation,
                     bool diagnostic_only, OdomSample* committed,
                     std::string* error);

  bool AddSample(const OdomSample& sample, std::string* error);

  Odom2dQueryResult QueryOdom2dPose(int64_t time_unix_ns,
                                    const std::string& producer_session,
                                    uint64_t generation) const;

  Odom3dQueryResult QueryOdom3dPose(int64_t time_unix_ns,
                                    const std::string& producer_session,
                                    uint64_t generation) const;

  Odom3dQueryResult QueryOdom3dPoseLatestEpoch(int64_t time_unix_ns) const;

  std::vector<Odom2dState> QueryRecentTrajectory2d(
      double max_length_m, double min_step_m, int64_t max_time_unix_ns,
      std::string* producer_session_out, uint64_t* generation_out) const;

  RelativePoseResult GetRelativePose(int64_t time_from_unix_ns,
                                     int64_t time_to_unix_ns,
                                     const std::string& producer_session,
                                     uint64_t generation) const;

  bool Latest(OdomSample* out) const;
  std::size_t size() const;

 private:
  bool SampleAt(int64_t time_unix_ns, OdomSample* sample,
                RelativePoseQueryStatus* status, std::string* detail) const;

  const SlidingWindowBufferOptions options_;
  mutable std::mutex mutex_;
  std::deque<OdomSample> samples_;
  bool has_last_unlatched_3d_ = false;
  Eigen::Isometry3d last_3d_pose_ = Eigen::Isometry3d::Identity();
  Odom2dState accumulated_odom_2d_;
  double filtered_yaw_bias_rad_ = 0.0;
  bool has_yaw_bias_estimate_ = false;
};

LocalOdometryState EncodeLocalOdometryState(const OdomSample& sample,
                                            const std::string& odom_frame,
                                            const std::string& base_frame,
                                            const std::string& clock_id,
                                            int64_t receive_time_unix_ns,
                                            int64_t publish_time_unix_ns,
                                            int64_t validity_horizon_ns);

apollo::localization::LocalizationEstimate EncodeLocalizationEstimate(
    const OdomSample& sample, const std::string& odom_frame,
    uint32_t sequence_num, double publish_time_sec);

apollo::localization::OdomHealth EncodeOdomHealth(const OdomSample& sample,
                                                  int64_t now_ns);

}  // namespace apollo::localization::local_odom
