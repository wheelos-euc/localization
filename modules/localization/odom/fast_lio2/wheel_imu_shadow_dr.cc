// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#include "modules/localization/odom/fast_lio2/wheel_imu_shadow_dr.h"

#include <cmath>

namespace apollo::localization::fast_lio2 {
namespace {

Eigen::Matrix3d ExpSo3(const Eigen::Vector3d& w) {
  const double theta = w.norm();
  if (theta < 1e-8) {
    return Eigen::Matrix3d::Identity();
  }
  return Eigen::AngleAxisd(theta, w / theta).toRotationMatrix();
}

}  // namespace

void WheelImuShadowDr::Reset() {
  initialized_ = false;
  latest_time_ns_ = 0;
  last_omega_base_.setZero();
  last_wheel_speed_mps_ = 0.0;
  odom3d_from_base_ = Eigen::Isometry3d::Identity();
  velocity_odom3d_base_.setZero();
  residual_0p5s_m_ = 0.0;
  history_.clear();
}

void WheelImuShadowDr::SyncFromL1(int64_t time_ns,
                                  const Eigen::Isometry3d& odom3d_from_base) {
  if (!odom3d_from_base.matrix().allFinite()) return;
  odom3d_from_base_ = odom3d_from_base;
  if (!initialized_ && time_ns > 0) {
    latest_time_ns_ = time_ns;
    initialized_ = true;
  }
}

void WheelImuShadowDr::Step(int64_t time_ns,
                            const Eigen::Vector3d& raw_gyro_imu,
                            const Eigen::Vector3d& bg_imu,
                            const Eigen::Isometry3d& imu_from_base,
                            double wheel_speed_mps, double wheel_scale,
                            bool zupt_locked,
                            const Eigen::Isometry3d& l1_odom3d_from_base) {
  if (time_ns <= 0 || !raw_gyro_imu.allFinite() || !bg_imu.allFinite() ||
      !std::isfinite(wheel_speed_mps) || !std::isfinite(wheel_scale) ||
      !l1_odom3d_from_base.matrix().allFinite()) {
    return;
  }

  const Eigen::Matrix3d r_base_imu = imu_from_base.linear().transpose();
  const Eigen::Vector3d omega_base = r_base_imu * (raw_gyro_imu - bg_imu);
  const double scaled_v = zupt_locked ? 0.0 : (wheel_scale * wheel_speed_mps);

  if (!initialized_) {
    odom3d_from_base_ = l1_odom3d_from_base;
    latest_time_ns_ = time_ns;
    last_omega_base_ = omega_base;
    last_wheel_speed_mps_ = scaled_v;
    velocity_odom3d_base_ =
        odom3d_from_base_.linear() * Eigen::Vector3d(scaled_v, 0.0, 0.0);
    history_.push_back(
        {time_ns, Eigen::Isometry3d::Identity(), l1_odom3d_from_base});
    initialized_ = true;
    return;
  }

  const double dt = static_cast<double>(time_ns - latest_time_ns_) * 1e-9;
  if (dt <= 0.0 || dt > 0.2) {
    latest_time_ns_ = time_ns;
    last_omega_base_ = omega_base;
    last_wheel_speed_mps_ = scaled_v;
    return;
  }

  Eigen::Isometry3d rel_step = Eigen::Isometry3d::Identity();
  if (!zupt_locked) {
    const Eigen::Vector3d omega_mid = 0.5 * (last_omega_base_ + omega_base);
    const Eigen::Matrix3d dR = ExpSo3(omega_mid * dt);
    const Eigen::Matrix3d dR_half = ExpSo3(0.5 * omega_mid * dt);
    const double v_mid = 0.5 * (last_wheel_speed_mps_ + scaled_v);
    rel_step.translation() = dR_half * Eigen::Vector3d(v_mid * dt, 0.0, 0.0);
    rel_step.linear() = dR;

    odom3d_from_base_ = odom3d_from_base_ * rel_step;
  }

  latest_time_ns_ = time_ns;
  last_omega_base_ = omega_base;
  last_wheel_speed_mps_ = scaled_v;
  velocity_odom3d_base_ =
      odom3d_from_base_.linear() * Eigen::Vector3d(scaled_v, 0.0, 0.0);

  history_.push_back({time_ns, rel_step, l1_odom3d_from_base});
  while (!history_.empty() &&
         time_ns - history_.front().time_ns > 1'500'000'000LL) {
    history_.pop_front();
  }

  // Evaluate 0.5 s un-snapped pure dead-reckoning delta vs L1 LIO delta.
  residual_0p5s_m_ = 0.0;
  for (std::size_t i = 0; i < history_.size(); ++i) {
    const int64_t age_ns = time_ns - history_[i].time_ns;
    if (age_ns >= 450'000'000LL && age_ns <= 650'000'000LL) {
      Eigen::Isometry3d shadow_rel = Eigen::Isometry3d::Identity();
      for (std::size_t j = i + 1; j < history_.size(); ++j) {
        shadow_rel = shadow_rel * history_[j].rel_step_base;
      }
      const Eigen::Vector3d d_l1 =
          (history_[i].l1_base.inverse() * l1_odom3d_from_base).translation();
      residual_0p5s_m_ = (shadow_rel.translation() - d_l1).norm();
      break;
    }
  }
}

}  // namespace apollo::localization::fast_lio2
