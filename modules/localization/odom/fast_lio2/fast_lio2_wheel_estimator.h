// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#pragma once

#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "modules/localization/proto/localization_health.pb.h"

#include "modules/localization/odom/fast_lio2/chassis_wheel_adapter.h"
#include "modules/localization/odom/fast_lio2/imu_processing.h"
#include "modules/localization/odom/fast_lio2/include/common_lib.h"
#include "modules/localization/odom/fast_lio2/include/ikd-Tree/ikd_Tree.h"
#include "modules/localization/odom/fast_lio2/wheel_imu_shadow_dr.h"

namespace apollo::localization::fast_lio2 {

struct FastLioImuSample {
  int64_t measurement_time_unix_ns = 0;
  uint64_t sequence = 0;
  Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();
  Eigen::Vector3d linear_acceleration = Eigen::Vector3d::Zero();
};

struct FastLioPointCloudFrame {
  int64_t scan_start_unix_ns = 0;
  int64_t scan_end_unix_ns = 0;
  uint64_t sequence = 0;
  PointCloudXYZI::Ptr points;
};

struct FastLio2EstimatorConfig {
  int point_filter_num = 2;
  double blind_m = 0.5;
  double filter_size_surf_m = 0.5;
  double filter_size_map_m = 0.5;
  double det_range_m = 150.0;
  double cube_side_length_m = 200.0;
  int max_iteration = 4;
  bool extrinsic_est_en = false;
  double gyr_cov = 0.1;
  double acc_cov = 0.1;
  double b_gyr_cov = 0.0001;
  double b_acc_cov = 0.0001;
  double lidar_point_cov = 0.001;
  int imu_init_samples = 20;

  bool enable_wheel_fusion = true;
  bool enable_zupt = true;
  bool enable_nhc_on_degeneracy = true;
  double wheel_speed_variance = 0.01;
  double degraded_wheel_speed_variance = 0.0025;
  double wheel_max_accel_mps2 = 6.0;
  bool enable_online_wheel_scale = false;
  double initial_wheel_scale = 1.0;
  bool enable_shadow_dr = true;
  double shadow_residual_warn_m = 0.25;
  double scan_process_timeout_ms = 250.0;
  bool zupt_freeze_ikdtree = true;
  double nhc_lateral_variance = 0.01;
  double nhc_vertical_variance = 0.01;
  double wheel_innovation_gate = 16.0;
  double max_wheel_age_s = 0.2;

  double zupt_speed_threshold_mps = 0.02;
  double zupt_gyro_threshold_radps = 0.02;
  double zupt_accel_tolerance_mps2 = 0.35;
  double zupt_dwell_s = 0.3;
  int zupt_required_samples = 15;
  double zupt_velocity_variance = 0.0001;
  double zupt_gyro_bias_variance = 0.0001;

  int lidar_degeneracy_min_features = 40;
  double lidar_degeneracy_eigenvalue_threshold = 25.0;
  double lidar_wheel_velocity_diff_threshold_mps = 0.5;

  Eigen::Isometry3d imu_from_lidar = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d imu_from_base = Eigen::Isometry3d::Identity();
};

struct L1OdomEstimate {
  int64_t measurement_time_unix_ns = 0;
  uint64_t source_sequence = 0;
  Eigen::Isometry3d odom3d_from_imu = Eigen::Isometry3d::Identity();
  Eigen::Vector3d velocity_odom3d_imu = Eigen::Vector3d::Zero();
  Eigen::Vector3d angular_velocity_imu = Eigen::Vector3d::Zero();
  Eigen::Vector3d linear_acceleration_imu = Eigen::Vector3d::Zero();
  Eigen::Vector3d gravity_odom3d = Eigen::Vector3d(0.0, 0.0, -9.81);
  double position_error_bound_m = 0.05;
  bool initialized = false;
  bool is_imu_predicted = false;
  bool scan_match_valid = false;
  bool lidar_degraded = false;
  bool nhc_active = false;
  bool wheel_fused = false;
  bool zupt_locked = false;
  bool stationary = false;
  int effective_features = 0;
  double longitudinal_eigenvalue = 0.0;
  double wheel_residual_mps = 0.0;
  double wheel_scale = 1.0;
  double shadow_residual_m = 0.0;
  double last_scan_process_ms = 0.0;
  double max_imu_gap_ms = 0.0;
  double dist_since_degraded_m = 0.0;
  double nhc_vy_residual = 0.0;
  bool ikdtree_frozen = false;
  bool shadow_dr_active = false;
  apollo::localization::OdomHealth::Level health_level =
      apollo::localization::OdomHealth::INITIALIZING;
  apollo::localization::OdomHealth::MotionState motion_state =
      apollo::localization::OdomHealth::MOVING;
  uint32_t health_reason_mask = apollo::localization::OdomHealth::REASON_NONE;
  // Populated on scan-rate updates for zero-copy bypass scan2map alignment.
  // Null on IMU-predicted ticks.
  bool has_scan_pose = false;
  int64_t scan_end_unix_ns = 0;
  uint64_t scan_sequence = 0;
  Eigen::Isometry3d scan_odom3d_from_imu = Eigen::Isometry3d::Identity();
  std::shared_ptr<const pcl::PointCloud<pcl::PointXYZ>> deskewed_scan_base;
};

class FastLio2WheelEstimator {
 public:
  FastLio2WheelEstimator();
  ~FastLio2WheelEstimator();

  bool Init(const FastLio2EstimatorConfig& config, std::string* error);

  bool AddImu(const FastLioImuSample& sample, L1OdomEstimate* out,
              std::string* error);
  bool AddWheel(const WheelSample& sample, std::string* error);
  bool AddPointCloud(const FastLioPointCloudFrame& frame, std::string* error);
  bool ProcessPendingScan(L1OdomEstimate* refreshed_forward,
                          std::string* error);

  bool initialized() const { return forward_ready_; }
  bool zupt_locked() const { return zupt_locked_; }
  bool lidar_degraded() const { return lidar_degraded_; }
  bool ikdtree_frozen() const { return ikdtree_frozen_; }
  bool shadow_dr_active() const { return shadow_dr_active_; }
  double wheel_scale() const { return wheel_scale_; }
  double shadow_residual_m() const { return shadow_dr_.residual_0p5s_m(); }
  std::size_t map_point_count() const {
    return ikdtree_ ? static_cast<std::size_t>(ikdtree_->validnum()) : 0;
  }

 private:
  struct PendingScan {
    double start_sec = 0.0;
    double end_sec = 0.0;
    uint64_t sequence = 0;
    PointCloudXYZI::Ptr points;
  };

  void UpdateStationarity(const FastLioImuSample& imu);
  void BuildMeasurementModel(state_ikfom& state,
                             esekfom::dyn_share_datastruct<double>& data);
  void LasermapFovSegment();
  void MapIncremental();
  void PointBodyToWorld(const PointType* in, PointType* out) const;
  bool LookupWheelAt(int64_t time_ns, WheelSample* out) const;
  std::shared_ptr<const pcl::PointCloud<pcl::PointXYZ>> BuildDeskewedBaseScan()
      const;
  bool ApplyVelocityUpdate(OfficialFastLioFilter* filter,
                           const Eigen::Vector3d& target_base_vel,
                           const Eigen::Matrix3d& r_vel, bool full_3d,
                           bool constrain_gyro_bias,
                           const Eigen::Vector3d& raw_gyro,
                           double gyro_bias_var, bool check_gate) const;
  void ResyncForwardFilterFromScan();
  L1OdomEstimate BuildEstimate(int64_t time_ns, const Eigen::Vector3d& raw_gyro,
                               const Eigen::Vector3d& raw_acc,
                               bool is_imu_predicted);

  FastLio2EstimatorConfig config_;
  bool configured_ = false;
  std::unique_ptr<OfficialFastLioFilter> scan_filter_;
  std::unique_ptr<OfficialFastLioFilter> forward_filter_;
  std::unique_ptr<ImuProcess> imu_process_;

  mutable std::unique_ptr<KD_TREE<PointType>> ikdtree_;
  pcl::VoxelGrid<PointType> down_size_filter_surf_;
  PointCloudXYZI::Ptr feats_undistort_;
  PointCloudXYZI::Ptr feats_down_body_;
  PointCloudXYZI::Ptr feats_down_world_;
  PointCloudXYZI::Ptr corr_normvect_;
  PointCloudXYZI::Ptr laser_cloud_ori_;
  std::vector<PointVector> nearest_points_;
  std::vector<bool> point_selected_surf_;
  std::vector<PointType> normals_;
  std::vector<BoxPointType> cub_needrm_;
  BoxPointType local_map_points_{};
  bool localmap_initialized_ = false;

  std::deque<sensor_msgs::Imu::ConstPtr> scan_imu_buffer_;
  std::deque<FastLioImuSample> imu_tail_;
  std::deque<PendingScan> scan_buffer_;
  std::deque<WheelSample> wheel_history_;

  bool forward_ready_ = false;
  bool has_last_imu_ = false;
  FastLioImuSample last_imu_{};
  sensor_msgs::Imu last_compat_imu_{};
  int64_t last_lidar_start_ns_ = 0;
  double last_scan_end_sec_ = 0.0;
  double first_lidar_time_sec_ = 0.0;
  bool first_scan_ = true;

  bool has_latest_wheel_ = false;
  WheelSample latest_wheel_{};
  bool has_prev_valid_wheel_ = false;
  WheelSample prev_valid_wheel_{};
  int64_t last_wheel_time_ns_ = 0;
  double wheel_scale_ = 1.0;

  WheelImuShadowDr shadow_dr_;

  // Stationarity detector state
  int stationary_count_ = 0;
  int64_t stationary_start_ns_ = 0;
  bool stationary_qualified_ = false;
  bool zupt_locked_ = false;

  // Scan-match & degeneracy diagnostics
  bool last_scan_match_valid_ = false;
  bool lidar_degraded_ = false;
  bool nhc_active_ = false;
  bool wheel_fused_ = false;
  bool ikdtree_frozen_ = false;
  bool scan_timed_out_ = false;
  bool shadow_dr_active_ = false;
  int effect_feat_num_ = 0;
  double longitudinal_eigenvalue_ = 0.0;
  double wheel_residual_mps_ = 0.0;
  double nhc_vy_residual_ = 0.0;
  double last_scan_process_ms_ = 0.0;
  double max_imu_gap_ms_ = 0.0;
  double dist_since_degraded_m_ = 0.0;
  int64_t last_scan_done_ns_ = 0;
  Eigen::Matrix3d last_trans_hessian_ = Eigen::Matrix3d::Zero();
  uint64_t estimate_seq_ = 0;
};

}  // namespace apollo::localization::fast_lio2
