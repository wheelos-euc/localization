// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#pragma once

#include <cstdint>
#include <deque>

#include <Eigen/Geometry>

namespace apollo::localization::fast_lio2 {

// Independent 100 Hz Wheel + bias-corrected Gyro dead-reckoning shadow path.
// Maintains both:
// 1) A smooth, scan-anchored fallback pose (synced at healthy LiDAR scans and
//    propagated with pure gyro+wheel between scans).
// 2) An un-snapped 0.5 s relative displacement window comparing pure Wheel+Gyro
//    motion against L1 LIO to detect scan divergence/timeout without lag.
class WheelImuShadowDr {
 public:
  void Reset();

  void SyncFromL1(int64_t time_ns, const Eigen::Isometry3d& odom3d_from_base);

  void Step(int64_t time_ns, const Eigen::Vector3d& raw_gyro_imu,
            const Eigen::Vector3d& bg_imu,
            const Eigen::Isometry3d& imu_from_base, double wheel_speed_mps,
            double wheel_scale, bool zupt_locked,
            const Eigen::Isometry3d& l1_odom3d_from_base);

  bool initialized() const { return initialized_; }
  double residual_0p5s_m() const { return residual_0p5s_m_; }
  int64_t latest_time_ns() const { return latest_time_ns_; }
  const Eigen::Isometry3d& odom3d_from_base() const {
    return odom3d_from_base_;
  }
  Eigen::Vector3d velocity_odom3d_base() const { return velocity_odom3d_base_; }

 private:
  struct StepRecord {
    int64_t time_ns = 0;
    Eigen::Isometry3d rel_step_base = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d l1_base = Eigen::Isometry3d::Identity();
  };

  bool initialized_ = false;
  int64_t latest_time_ns_ = 0;
  Eigen::Vector3d last_omega_base_ = Eigen::Vector3d::Zero();
  double last_wheel_speed_mps_ = 0.0;
  Eigen::Isometry3d odom3d_from_base_ = Eigen::Isometry3d::Identity();
  Eigen::Vector3d velocity_odom3d_base_ = Eigen::Vector3d::Zero();
  double residual_0p5s_m_ = 0.0;
  std::deque<StepRecord> history_;
};

}  // namespace apollo::localization::fast_lio2
