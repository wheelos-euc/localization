// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#include "modules/localization/odom/fast_lio2/fast_lio2_wheel_estimator.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

namespace apollo::localization::fast_lio2 {
namespace {

constexpr float kMoveThreshold = 1.5F;

Eigen::Matrix3d Skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d m;
  m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return m;
}

bool IsRigid(const Eigen::Isometry3d& tf) {
  const Eigen::Matrix3d r = tf.linear();
  return tf.matrix().allFinite() &&
         (r.transpose() * r - Eigen::Matrix3d::Identity()).norm() < 1e-6 &&
         std::abs(r.determinant() - 1.0) < 1e-6;
}

float SquaredDist(const PointType& a, const PointType& b) {
  return (a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) +
         (a.z - b.z) * (a.z - b.z);
}

sensor_msgs::Imu::Ptr ToCompat(const FastLioImuSample& s) {
  auto msg = std::make_shared<sensor_msgs::Imu>();
  msg->header.stamp = compat::Time::FromSec(
      static_cast<double>(s.measurement_time_unix_ns) * 1e-9);
  msg->header.seq = static_cast<uint32_t>(s.sequence);
  msg->angular_velocity.x = s.angular_velocity.x();
  msg->angular_velocity.y = s.angular_velocity.y();
  msg->angular_velocity.z = s.angular_velocity.z();
  msg->linear_acceleration.x = s.linear_acceleration.x();
  msg->linear_acceleration.y = s.linear_acceleration.y();
  msg->linear_acceleration.z = s.linear_acceleration.z();
  return msg;
}

Eigen::Vector3d ComputeBaseVelocityFlu(const state_ikfom& state,
                                       const Eigen::Vector3d& raw_gyro,
                                       const Eigen::Isometry3d& imu_from_base) {
  const Eigen::Matrix3d r_odom_imu = state.rot.toRotationMatrix();
  const Eigen::Vector3d vel_in_imu = r_odom_imu.transpose() * state.vel;
  const Eigen::Vector3d omega_imu = raw_gyro - state.bg;
  const Eigen::Vector3d vel_base_in_imu =
      vel_in_imu + omega_imu.cross(imu_from_base.translation());
  return imu_from_base.linear().transpose() * vel_base_in_imu;
}

}  // namespace

FastLio2WheelEstimator::FastLio2WheelEstimator() = default;
FastLio2WheelEstimator::~FastLio2WheelEstimator() = default;

bool FastLio2WheelEstimator::Init(const FastLio2EstimatorConfig& config,
                                  std::string* error) {
  const auto fail = [error](const std::string& msg) {
    if (error != nullptr) *error = msg;
    return false;
  };
  if (config.max_iteration < 1 || config.filter_size_surf_m <= 0.0 ||
      config.filter_size_map_m <= 0.0 || config.cube_side_length_m <= 0.0 ||
      config.det_range_m <= 0.0 || config.lidar_point_cov <= 0.0 ||
      config.wheel_speed_variance <= 0.0 ||
      config.degraded_wheel_speed_variance <= 0.0 ||
      config.wheel_max_accel_mps2 <= 0.0 ||
      config.scan_process_timeout_ms <= 0.0 ||
      config.initial_wheel_scale < 0.8 || config.initial_wheel_scale > 1.2 ||
      config.nhc_lateral_variance <= 0.0 ||
      config.nhc_vertical_variance <= 0.0 || !IsRigid(config.imu_from_lidar) ||
      !IsRigid(config.imu_from_base)) {
    return fail("invalid FAST-LIO2 + Wheel estimator configuration");
  }
  config_ = config;
  wheel_scale_ = std::clamp(config_.initial_wheel_scale, 0.95, 1.05);
  shadow_dr_.Reset();
  has_prev_valid_wheel_ = false;
  ikdtree_frozen_ = false;
  scan_timed_out_ = false;
  shadow_dr_active_ = false;
  nhc_vy_residual_ = 0.0;
  last_scan_process_ms_ = 0.0;
  max_imu_gap_ms_ = 0.0;
  dist_since_degraded_m_ = 0.0;
  last_scan_done_ns_ = 0;
  scan_filter_ = std::make_unique<OfficialFastLioFilter>();
  forward_filter_ = std::make_unique<OfficialFastLioFilter>();
  imu_process_ = std::make_unique<ImuProcess>();
  ikdtree_ = std::make_unique<KD_TREE<PointType>>();

  feats_undistort_.reset(new PointCloudXYZI);
  feats_down_body_.reset(new PointCloudXYZI);
  feats_down_world_.reset(new PointCloudXYZI);
  corr_normvect_.reset(new PointCloudXYZI);
  laser_cloud_ori_.reset(new PointCloudXYZI);

  down_size_filter_surf_.setLeafSize(config_.filter_size_surf_m,
                                     config_.filter_size_surf_m,
                                     config_.filter_size_surf_m);
  imu_process_->set_extrinsic(config_.imu_from_lidar.translation(),
                              config_.imu_from_lidar.linear());
  imu_process_->set_gyr_cov(V3D::Constant(config_.gyr_cov));
  imu_process_->set_acc_cov(V3D::Constant(config_.acc_cov));
  imu_process_->set_gyr_bias_cov(V3D::Constant(config_.b_gyr_cov));
  imu_process_->set_acc_bias_cov(V3D::Constant(config_.b_acc_cov));
  imu_process_->set_init_samples(config_.imu_init_samples);

  double limits[23];
  std::fill(std::begin(limits), std::end(limits), 0.001);
  auto bind_model = [this](state_ikfom& state,
                           esekfom::dyn_share_datastruct<double>& data) {
    BuildMeasurementModel(state, data);
  };
  scan_filter_->init_dyn_share(get_f, df_dx, df_dw, bind_model,
                               config_.max_iteration, limits);
  forward_filter_->init_dyn_share(get_f, df_dx, df_dw, bind_model,
                                  config_.max_iteration, limits);

  auto init_state = scan_filter_->get_x();
  init_state.offset_R_L_I = config_.imu_from_lidar.linear();
  init_state.offset_T_L_I = config_.imu_from_lidar.translation();
  scan_filter_->change_x(init_state);
  forward_filter_->change_x(init_state);

  configured_ = true;
  return true;
}

void FastLio2WheelEstimator::UpdateStationarity(const FastLioImuSample& imu) {
  const double g_norm = G_m_s2;
  const double acc_norm = imu.linear_acceleration.norm();
  const double gyro_norm = imu.angular_velocity.norm();
  const bool imu_quiet =
      gyro_norm <= config_.zupt_gyro_threshold_radps &&
      std::abs(acc_norm - g_norm) <= config_.zupt_accel_tolerance_mps2;
  const bool wheel_fresh =
      has_latest_wheel_ &&
      static_cast<double>(imu.measurement_time_unix_ns -
                          latest_wheel_.measurement_time_unix_ns) *
              1e-9 <=
          config_.max_wheel_age_s;
  const bool wheel_still = wheel_fresh && latest_wheel_.all_four_wheels_zero &&
                           latest_wheel_.brake_engaged &&
                           !latest_wheel_.wheel_slip_detected;

  if (imu_quiet && wheel_still) {
    if (stationary_count_ == 0) {
      stationary_start_ns_ = imu.measurement_time_unix_ns;
    }
    ++stationary_count_;
    const double dwell_s = static_cast<double>(imu.measurement_time_unix_ns -
                                               stationary_start_ns_) *
                           1e-9;
    stationary_qualified_ =
        stationary_count_ >= config_.zupt_required_samples &&
        dwell_s >= config_.zupt_dwell_s;
  } else {
    // Immediate zero-lag exit on any wheel motion or brake release.
    stationary_count_ = 0;
    stationary_start_ns_ = 0;
    stationary_qualified_ = false;
    zupt_locked_ = false;
  }
}

bool FastLio2WheelEstimator::ApplyVelocityUpdate(
    OfficialFastLioFilter* filter, const Eigen::Vector3d& target_base_vel,
    const Eigen::Matrix3d& r_vel, bool full_3d, bool constrain_gyro_bias,
    const Eigen::Vector3d& raw_gyro, double gyro_bias_var,
    bool check_gate) const {
  if (filter == nullptr) return false;
  state_ikfom state = filter->get_x();
  OfficialFastLioFilter::cov P = filter->get_P();
  if (!P.allFinite()) return false;

  const Eigen::Matrix3d r_odom_imu = state.rot.toRotationMatrix();
  const Eigen::Matrix3d r_base_imu = config_.imu_from_base.linear().transpose();
  const Eigen::Vector3d p_ib = config_.imu_from_base.translation();
  const Eigen::Vector3d vel_in_imu = r_odom_imu.transpose() * state.vel;
  const Eigen::Vector3d pred_base_vel =
      ComputeBaseVelocityFlu(state, raw_gyro, config_.imu_from_base);

  const int vel_dim = full_3d ? 3 : 1;
  const int meas_dim = vel_dim + (constrain_gyro_bias ? 3 : 0);
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(meas_dim, 23);
  Eigen::VectorXd r = Eigen::VectorXd::Zero(meas_dim);
  Eigen::MatrixXd R = Eigen::MatrixXd::Zero(meas_dim, meas_dim);

  // h_vel(x) = R_BI * (R_OI^T * vel + (gyro - bg) x p_IB)
  // Right-perturbation rot -> R * exp(dtheta):
  //   d(R^T * v)/d(dtheta) = [R^T * v]_x
  const Eigen::Matrix3d dh_dtheta = r_base_imu * Skew(vel_in_imu);
  const Eigen::Matrix3d dh_dvel = r_base_imu * r_odom_imu.transpose();
  const Eigen::Matrix3d dh_dbg = r_base_imu * Skew(p_ib);

  H.block(0, 3, vel_dim, 3) = dh_dtheta.topRows(vel_dim);
  H.block(0, 12, vel_dim, 3) = dh_dvel.topRows(vel_dim);
  H.block(0, 15, vel_dim, 3) = dh_dbg.topRows(vel_dim);
  r.head(vel_dim) = (target_base_vel - pred_base_vel).head(vel_dim);
  R.topLeftCorner(vel_dim, vel_dim) = r_vel.topLeftCorner(vel_dim, vel_dim);

  if (constrain_gyro_bias) {
    // Zero body angular rate: h_gyro(x) = raw_gyro - bg = 0 -> dh/dbg = -I.
    H.block<3, 3>(vel_dim, 15) = -Eigen::Matrix3d::Identity();
    r.segment<3>(vel_dim) = state.bg - raw_gyro;
    R.bottomRightCorner<3, 3>() =
        Eigen::Matrix3d::Identity() * std::max(1e-8, gyro_bias_var);
  }

  const Eigen::MatrixXd S = H * P * H.transpose() + R;
  Eigen::LLT<Eigen::MatrixXd> llt(S);
  if (llt.info() != Eigen::Success) return false;
  const double mahalanobis2 = r.dot(llt.solve(r));
  if (!std::isfinite(mahalanobis2) ||
      (check_gate && mahalanobis2 > config_.wheel_innovation_gate)) {
    return false;
  }

  Eigen::MatrixXd K = llt.solve(H * P).transpose();
  // Never directly shift global/odom position from wheel/ZUPT velocity ticks.
  K.topRows<3>().setZero();

  const Eigen::Matrix<double, 23, 1> dx = K * r;
  if (!dx.allFinite()) return false;
  state.boxplus(dx);

  const OfficialFastLioFilter::cov I_KH =
      OfficialFastLioFilter::cov::Identity() - K * H;
  OfficialFastLioFilter::cov P_next =
      I_KH * P * I_KH.transpose() + K * R * K.transpose();
  P_next = 0.5 * (P_next + P_next.transpose());
  if (!P_next.allFinite()) return false;

  filter->change_x(state);
  filter->change_P(P_next);
  return true;
}

bool FastLio2WheelEstimator::AddImu(const FastLioImuSample& sample,
                                    L1OdomEstimate* out, std::string* error) {
  const auto fail = [error](const std::string& msg) {
    if (error != nullptr) *error = msg;
    return false;
  };
  if (!configured_) return fail("estimator is not initialized");
  if (sample.measurement_time_unix_ns <= 0 || sample.sequence == 0 ||
      !sample.angular_velocity.allFinite() ||
      !sample.linear_acceleration.allFinite()) {
    return fail("invalid IMU sample");
  }
  if (has_last_imu_ &&
      sample.measurement_time_unix_ns <= last_imu_.measurement_time_unix_ns) {
    return fail("IMU measurement time is duplicate or regressing");
  }

  const auto compat_imu = ToCompat(sample);
  scan_imu_buffer_.push_back(compat_imu);
  while (scan_imu_buffer_.size() > 8192) {
    scan_imu_buffer_.pop_front();
  }

  const bool was_zupt_locked = zupt_locked_;
  state_ikfom pre_zupt_state;
  if (forward_ready_ && was_zupt_locked) {
    pre_zupt_state = forward_filter_->get_x();
  }
  if (has_last_imu_) {
    const double imu_gap_ms =
        static_cast<double>(sample.measurement_time_unix_ns -
                            last_imu_.measurement_time_unix_ns) *
        1e-6;
    if (imu_gap_ms > max_imu_gap_ms_) max_imu_gap_ms_ = imu_gap_ms;
    if (forward_ready_ && (lidar_degraded_ || shadow_dr_active_) &&
        !zupt_locked_ && has_latest_wheel_ && imu_gap_ms > 0.0 &&
        imu_gap_ms < 200.0) {
      dist_since_degraded_m_ +=
          std::abs(latest_wheel_.speed_mps) * (imu_gap_ms * 1e-3);
    } else if (!lidar_degraded_ && !shadow_dr_active_) {
      dist_since_degraded_m_ = 0.0;
    }
  }

  if (!imu_process_->initialized()) {
    const bool ready = imu_process_->FeedInitSample(compat_imu, *scan_filter_);
    last_imu_ = sample;
    last_compat_imu_ = *compat_imu;
    has_last_imu_ = true;
    if (ready) {
      auto x0 = scan_filter_->get_x();
      auto p0 = scan_filter_->get_P();
      forward_filter_->change_x(x0);
      forward_filter_->change_P(p0);
      forward_ready_ = true;
      last_scan_end_sec_ = compat_imu->header.stamp.toSec();
    } else {
      if (out != nullptr) {
        *out = BuildEstimate(sample.measurement_time_unix_ns,
                             sample.angular_velocity,
                             sample.linear_acceleration, true);
        out->initialized = false;
      }
      return true;
    }
  } else {
    imu_tail_.push_back(sample);
    while (imu_tail_.size() > 2048) {
      imu_tail_.pop_front();
    }
    imu_process_->PredictStep(last_compat_imu_, *compat_imu, *forward_filter_);
    last_imu_ = sample;
    last_compat_imu_ = *compat_imu;
    has_last_imu_ = true;
  }

  UpdateStationarity(sample);
  zupt_locked_ = config_.enable_zupt && stationary_qualified_;

  wheel_fused_ = false;
  bool wheel_fresh_valid = false;
  if (zupt_locked_) {
    const Eigen::Matrix3d r_zupt =
        Eigen::Matrix3d::Identity() * config_.zupt_velocity_variance;
    ApplyVelocityUpdate(forward_filter_.get(), Eigen::Vector3d::Zero(), r_zupt,
                        true, true, sample.angular_velocity,
                        config_.zupt_gyro_bias_variance, false);
    if (was_zupt_locked) {
      // Freeze pose, velocity, and accelerometer bias across extended stops
      // while allowing gyro bias bg and covariance P to keep updating.
      auto locked_x = forward_filter_->get_x();
      locked_x.pos = pre_zupt_state.pos;
      locked_x.rot = pre_zupt_state.rot;
      locked_x.vel.setZero();
      locked_x.ba = pre_zupt_state.ba;
      forward_filter_->change_x(locked_x);
    }
    wheel_residual_mps_ = 0.0;
    nhc_active_ = false;
    shadow_dr_active_ = false;
  } else if (config_.enable_wheel_fusion && has_latest_wheel_ &&
             !latest_wheel_.wheel_slip_detected) {
    const double wheel_age_s =
        static_cast<double>(sample.measurement_time_unix_ns -
                            latest_wheel_.measurement_time_unix_ns) *
        1e-9;
    if (wheel_age_s >= 0.0 && wheel_age_s <= config_.max_wheel_age_s) {
      wheel_fresh_valid = true;
      const auto state = forward_filter_->get_x();
      const Eigen::Vector3d pred_base = ComputeBaseVelocityFlu(
          state, sample.angular_velocity, config_.imu_from_base);
      const double scaled_wheel = wheel_scale_ * latest_wheel_.speed_mps;
      wheel_residual_mps_ = scaled_wheel - pred_base.x();
      nhc_vy_residual_ = -pred_base.y();
      const bool use_nhc = config_.enable_nhc_on_degeneracy && lidar_degraded_;
      nhc_active_ = use_nhc;
      Eigen::Matrix3d r_vel = Eigen::Matrix3d::Zero();
      r_vel(0, 0) = lidar_degraded_
                        ? std::min(latest_wheel_.variance,
                                   config_.degraded_wheel_speed_variance)
                        : latest_wheel_.variance;
      r_vel(1, 1) = config_.nhc_lateral_variance;
      r_vel(2, 2) = config_.nhc_vertical_variance;
      wheel_fused_ = ApplyVelocityUpdate(
          forward_filter_.get(), Eigen::Vector3d(scaled_wheel, 0.0, 0.0), r_vel,
          use_nhc, false, sample.angular_velocity, 0.0, true);
    }
  }

  if (config_.enable_shadow_dr && forward_ready_ && wheel_fresh_valid) {
    const auto st = forward_filter_->get_x();
    Eigen::Isometry3d l1_odom_imu = Eigen::Isometry3d::Identity();
    l1_odom_imu.translation() = st.pos;
    l1_odom_imu.linear() = st.rot.toRotationMatrix();
    const Eigen::Isometry3d l1_odom_base = l1_odom_imu * config_.imu_from_base;
    shadow_dr_.Step(sample.measurement_time_unix_ns, sample.angular_velocity,
                    st.bg, config_.imu_from_base, latest_wheel_.speed_mps,
                    wheel_scale_, zupt_locked_, l1_odom_base);
    if (!zupt_locked_ &&
        (scan_timed_out_ ||
         (lidar_degraded_ && shadow_dr_.residual_0p5s_m() >
                                 config_.shadow_residual_warn_m * 4.0))) {
      shadow_dr_active_ = true;
    }
  }

  if (out != nullptr) {
    *out =
        BuildEstimate(sample.measurement_time_unix_ns, sample.angular_velocity,
                      sample.linear_acceleration, true);
  }
  return true;
}

bool FastLio2WheelEstimator::AddWheel(const WheelSample& sample,
                                      std::string* error) {
  const auto fail = [error](const std::string& msg) {
    if (error != nullptr) *error = msg;
    return false;
  };
  if (!configured_) return fail("estimator is not initialized");
  if (!sample.valid || sample.measurement_time_unix_ns <= 0 ||
      sample.sequence == 0 || !std::isfinite(sample.speed_mps) ||
      sample.variance <= 0.0) {
    return fail("invalid wheel sample");
  }
  if (has_latest_wheel_ &&
      sample.measurement_time_unix_ns < last_wheel_time_ns_) {
    return fail("wheel measurement time regressed");
  }

  WheelSample checked = sample;
  if (!checked.wheel_slip_detected && has_prev_valid_wheel_) {
    const double dt =
        static_cast<double>(checked.measurement_time_unix_ns -
                            prev_valid_wheel_.measurement_time_unix_ns) *
        1e-9;
    if (dt >= 0.004 && dt <= 0.25) {
      const double a_wheel =
          (checked.speed_mps - prev_valid_wheel_.speed_mps) / dt;
      if (std::abs(a_wheel) > config_.wheel_max_accel_mps2) {
        if (forward_ready_ && has_last_imu_) {
          const auto st = forward_filter_->get_x();
          const Eigen::Vector3d g_vec(st.grav[0], st.grav[1], st.grav[2]);
          const Eigen::Vector3d a_imu_imu =
              last_imu_.linear_acceleration * imu_process_->acc_scale() -
              st.ba + st.rot.toRotationMatrix().transpose() * g_vec;
          const double a_imu_x =
              (config_.imu_from_base.linear().transpose() * a_imu_imu).x();
          if (std::abs(a_wheel - a_imu_x) > config_.wheel_max_accel_mps2) {
            checked.wheel_slip_detected = true;
          }
        } else {
          checked.wheel_slip_detected = true;
        }
      }
    }
  }

  latest_wheel_ = checked;
  last_wheel_time_ns_ = checked.measurement_time_unix_ns;
  has_latest_wheel_ = true;
  if (!checked.wheel_slip_detected) {
    prev_valid_wheel_ = checked;
    has_prev_valid_wheel_ = true;
  }
  wheel_history_.push_back(checked);
  while (wheel_history_.size() > 1024) {
    wheel_history_.pop_front();
  }
  return true;
}

bool FastLio2WheelEstimator::AddPointCloud(const FastLioPointCloudFrame& frame,
                                           std::string* error) {
  const auto fail = [error](const std::string& msg) {
    if (error != nullptr) *error = msg;
    return false;
  };
  if (!configured_) return fail("estimator is not initialized");
  if (!frame.points || frame.points->size() <= 5 ||
      frame.scan_start_unix_ns <= 0 ||
      frame.scan_end_unix_ns <= frame.scan_start_unix_ns ||
      frame.sequence == 0) {
    return fail("invalid pointcloud frame");
  }
  if (frame.scan_start_unix_ns < last_lidar_start_ns_) {
    scan_buffer_.clear();
  }
  last_lidar_start_ns_ = frame.scan_start_unix_ns;
  PendingScan scan;
  scan.start_sec = static_cast<double>(frame.scan_start_unix_ns) * 1e-9;
  scan.end_sec = static_cast<double>(frame.scan_end_unix_ns) * 1e-9;
  scan.sequence = frame.sequence;
  scan.points = frame.points;
  scan_buffer_.push_back(std::move(scan));
  while (scan_buffer_.size() > 4) {
    scan_buffer_.pop_front();
  }
  return true;
}

bool FastLio2WheelEstimator::LookupWheelAt(int64_t time_ns,
                                           WheelSample* out) const {
  if (out == nullptr || wheel_history_.empty() || time_ns <= 0) {
    return false;
  }
  const int64_t max_age_ns =
      static_cast<int64_t>(std::llround(config_.max_wheel_age_s * 1e9));
  auto upper =
      std::lower_bound(wheel_history_.begin(), wheel_history_.end(), time_ns,
                       [](const WheelSample& item, int64_t t) {
                         return item.measurement_time_unix_ns < t;
                       });
  if (upper == wheel_history_.end()) {
    const auto& last = wheel_history_.back();
    if (!last.valid || last.wheel_slip_detected ||
        std::abs(time_ns - last.measurement_time_unix_ns) > max_age_ns) {
      return false;
    }
    *out = last;
    return true;
  }
  if (upper->measurement_time_unix_ns == time_ns ||
      upper == wheel_history_.begin()) {
    if (!upper->valid || upper->wheel_slip_detected ||
        std::abs(time_ns - upper->measurement_time_unix_ns) > max_age_ns) {
      return false;
    }
    *out = *upper;
    return true;
  }
  const auto lower = std::prev(upper);
  const int64_t span =
      upper->measurement_time_unix_ns - lower->measurement_time_unix_ns;
  if (!lower->valid || !upper->valid || lower->wheel_slip_detected ||
      upper->wheel_slip_detected || span <= 0 || span > max_age_ns) {
    return false;
  }
  const double alpha =
      static_cast<double>(time_ns - lower->measurement_time_unix_ns) /
      static_cast<double>(span);
  WheelSample interp = *lower;
  interp.measurement_time_unix_ns = time_ns;
  interp.speed_mps =
      (1.0 - alpha) * lower->speed_mps + alpha * upper->speed_mps;
  interp.variance = std::max(lower->variance, upper->variance);
  interp.all_four_wheels_zero =
      lower->all_four_wheels_zero && upper->all_four_wheels_zero;
  interp.brake_engaged = lower->brake_engaged && upper->brake_engaged;
  interp.wheel_slip_detected = false;
  *out = interp;
  return true;
}

std::shared_ptr<const pcl::PointCloud<pcl::PointXYZ>>
FastLio2WheelEstimator::BuildDeskewedBaseScan() const {
  if (!feats_undistort_ || feats_undistort_->empty()) return nullptr;
  const Eigen::Isometry3d base_from_lidar =
      config_.imu_from_base.inverse() * config_.imu_from_lidar;
  auto out = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  out->reserve(feats_undistort_->size());
  for (const auto& pt : feats_undistort_->points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
      continue;
    }
    const Eigen::Vector3d p_base =
        base_from_lidar * Eigen::Vector3d(pt.x, pt.y, pt.z);
    if (!p_base.allFinite()) continue;
    out->emplace_back(static_cast<float>(p_base.x()),
                      static_cast<float>(p_base.y()),
                      static_cast<float>(p_base.z()));
  }
  return out->empty() ? nullptr : out;
}

bool FastLio2WheelEstimator::ProcessPendingScan(
    L1OdomEstimate* refreshed_forward, std::string* error) {
  if (!configured_ || scan_buffer_.empty() || scan_imu_buffer_.empty()) {
    return false;
  }
  const double end_sec = scan_buffer_.front().end_sec;
  if (scan_imu_buffer_.back()->header.stamp.toSec() < end_sec) {
    return false;
  }

  MeasureGroup meas;
  meas.lidar = scan_buffer_.front().points;
  meas.lidar_beg_time = scan_buffer_.front().start_sec;
  meas.lidar_end_time = end_sec;
  const uint64_t scan_seq = scan_buffer_.front().sequence;
  while (!scan_imu_buffer_.empty() &&
         scan_imu_buffer_.front()->header.stamp.toSec() <= end_sec) {
    meas.imu.push_back(scan_imu_buffer_.front());
    scan_imu_buffer_.pop_front();
  }
  scan_buffer_.pop_front();

  if (first_scan_) {
    first_lidar_time_sec_ = meas.lidar_beg_time;
    first_scan_ = false;
  }

  const auto t_scan_start = std::chrono::steady_clock::now();
  const state_ikfom pre_zupt_scan_x = scan_filter_->get_x();
  if (!imu_process_->Process(meas, *scan_filter_, feats_undistort_)) {
    return false;
  }

  last_scan_end_sec_ = meas.lidar_end_time;
  LasermapFovSegment();
  down_size_filter_surf_.setInputCloud(feats_undistort_);
  down_size_filter_surf_.filter(*feats_down_body_);
  feats_down_world_->resize(feats_down_body_->size());
  const int64_t end_ns = static_cast<int64_t>(std::llround(end_sec * 1e9));

  if (ikdtree_->Root_Node == nullptr) {
    if (feats_down_body_->size() > 5) {
      ikdtree_->set_downsample_param(config_.filter_size_map_m);
      for (std::size_t i = 0; i < feats_down_body_->size(); ++i) {
        PointBodyToWorld(&feats_down_body_->points[i],
                         &feats_down_world_->points[i]);
      }
      ikdtree_->Build(feats_down_world_->points);
    }
    last_scan_done_ns_ = end_ns;
    ResyncForwardFilterFromScan();
    if (refreshed_forward != nullptr && has_last_imu_) {
      *refreshed_forward = BuildEstimate(last_imu_.measurement_time_unix_ns,
                                         last_imu_.angular_velocity,
                                         last_imu_.linear_acceleration, true);
      const auto scan_x = scan_filter_->get_x();
      refreshed_forward->has_scan_pose = true;
      refreshed_forward->scan_end_unix_ns = end_ns;
      refreshed_forward->scan_sequence = scan_seq;
      refreshed_forward->scan_odom3d_from_imu.translation() = scan_x.pos;
      refreshed_forward->scan_odom3d_from_imu.linear() =
          scan_x.rot.toRotationMatrix();
      refreshed_forward->deskewed_scan_base = BuildDeskewedBaseScan();
    }
    return true;
  }

  last_scan_match_valid_ = false;
  effect_feat_num_ = 0;
  longitudinal_eigenvalue_ = 0.0;
  last_trans_hessian_.setZero();

  const state_ikfom predicted = scan_filter_->get_x();
  const OfficialFastLioFilter::cov predicted_cov = scan_filter_->get_P();
  bool lidar_ok = false;

  WheelSample scan_wheel;
  const bool has_scan_wheel =
      config_.enable_wheel_fusion && LookupWheelAt(end_ns, &scan_wheel);
  const Eigen::Vector3d scan_gyro =
      meas.imu.empty() ? last_imu_.angular_velocity
                       : Eigen::Vector3d(meas.imu.back()->angular_velocity.x,
                                         meas.imu.back()->angular_velocity.y,
                                         meas.imu.back()->angular_velocity.z);

  if (zupt_locked_ && config_.zupt_freeze_ikdtree) {
    // Freeze ikd-Tree and scan pose across stationary stops so passing
    // traffic cannot pollute the local map or tug stationary vehicle pose.
    ikdtree_frozen_ = true;
    lidar_degraded_ = false;
    nhc_active_ = false;
    scan_timed_out_ = false;
    shadow_dr_active_ = false;
    auto locked_scan_x = pre_zupt_scan_x;
    locked_scan_x.vel.setZero();
    scan_filter_->change_x(locked_scan_x);
    const Eigen::Matrix3d r_zupt =
        Eigen::Matrix3d::Identity() * config_.zupt_velocity_variance;
    ApplyVelocityUpdate(scan_filter_.get(), Eigen::Vector3d::Zero(), r_zupt,
                        true, true, scan_gyro, config_.zupt_gyro_bias_variance,
                        false);
    locked_scan_x = scan_filter_->get_x();
    locked_scan_x.pos = pre_zupt_scan_x.pos;
    locked_scan_x.rot = pre_zupt_scan_x.rot;
    locked_scan_x.vel.setZero();
    locked_scan_x.ba = pre_zupt_scan_x.ba;
    scan_filter_->change_x(locked_scan_x);
    last_scan_process_ms_ = std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() - t_scan_start)
                                .count();
    last_scan_done_ns_ = end_ns;
  } else {
    ikdtree_frozen_ = false;
    if (feats_down_body_->size() >= 5) {
      nearest_points_.resize(feats_down_body_->size());
      point_selected_surf_.assign(feats_down_body_->size(), true);
      normals_.resize(feats_down_body_->size());
      double solve_time = 0.0;
      scan_filter_->update_iterated_dyn_share_modified(config_.lidar_point_cov,
                                                       solve_time);
      last_scan_process_ms_ =
          std::chrono::duration<double, std::milli>(
              std::chrono::steady_clock::now() - t_scan_start)
              .count();
      scan_timed_out_ = last_scan_process_ms_ > config_.scan_process_timeout_ms;

      const state_ikfom updated = scan_filter_->get_x();
      const V3D grav(updated.grav[0], updated.grav[1], updated.grav[2]);
      const Eigen::Matrix3d r_odom_base =
          updated.rot.toRotationMatrix() * config_.imu_from_base.linear();
      const Eigen::Matrix3d j_base =
          r_odom_base.transpose() * last_trans_hessian_ * r_odom_base;
      longitudinal_eigenvalue_ = j_base(0, 0);

      bool vel_mismatch = false;
      if (has_scan_wheel) {
        const double pred_vx =
            ComputeBaseVelocityFlu(updated, scan_gyro, config_.imu_from_base)
                .x();
        wheel_residual_mps_ = wheel_scale_ * scan_wheel.speed_mps - pred_vx;
        vel_mismatch = std::abs(wheel_residual_mps_) >
                       config_.lidar_wheel_velocity_diff_threshold_mps;
      }

      const bool finite_ok =
          updated.pos.allFinite() && updated.rot.coeffs().allFinite() &&
          updated.vel.allFinite() && updated.bg.allFinite() &&
          updated.ba.allFinite() && grav.allFinite() &&
          scan_filter_->get_P().allFinite();
      const bool geom_ok =
          effect_feat_num_ >= config_.lidar_degeneracy_min_features &&
          longitudinal_eigenvalue_ >=
              config_.lidar_degeneracy_eigenvalue_threshold &&
          !vel_mismatch;
      lidar_ok =
          !scan_timed_out_ && finite_ok && effect_feat_num_ > 0 && geom_ok;
      lidar_degraded_ = scan_timed_out_ || !geom_ok;
      last_scan_match_valid_ = lidar_ok;

      if (!finite_ok || (!lidar_ok && config_.enable_wheel_fusion)) {
        // Degenerate, timed-out, or diverged scan update: revert to IMU
        // prediction and let wheel+NHC or Shadow DR anchor velocity.
        auto pred_x = predicted;
        auto pred_p = predicted_cov;
        scan_filter_->change_x(pred_x);
        scan_filter_->change_P(pred_p);
      }
    } else {
      last_scan_process_ms_ =
          std::chrono::duration<double, std::milli>(
              std::chrono::steady_clock::now() - t_scan_start)
              .count();
      scan_timed_out_ = last_scan_process_ms_ > config_.scan_process_timeout_ms;
      lidar_degraded_ = true;
    }

    if (zupt_locked_) {
      const Eigen::Matrix3d r_zupt =
          Eigen::Matrix3d::Identity() * config_.zupt_velocity_variance;
      ApplyVelocityUpdate(scan_filter_.get(), Eigen::Vector3d::Zero(), r_zupt,
                          true, true, scan_gyro,
                          config_.zupt_gyro_bias_variance, false);
    } else if (has_scan_wheel) {
      const bool use_nhc = config_.enable_nhc_on_degeneracy && lidar_degraded_;
      nhc_active_ = use_nhc;
      Eigen::Matrix3d r_vel = Eigen::Matrix3d::Zero();
      r_vel(0, 0) = lidar_degraded_
                        ? std::min(scan_wheel.variance,
                                   config_.degraded_wheel_speed_variance)
                        : scan_wheel.variance;
      r_vel(1, 1) = config_.nhc_lateral_variance;
      r_vel(2, 2) = config_.nhc_vertical_variance;
      ApplyVelocityUpdate(
          scan_filter_.get(),
          Eigen::Vector3d(wheel_scale_ * scan_wheel.speed_mps, 0.0, 0.0), r_vel,
          use_nhc, false, scan_gyro, 0.0, true);
    }

    if (lidar_ok) {
      if (config_.enable_online_wheel_scale && has_scan_wheel &&
          !zupt_locked_ && std::abs(scan_wheel.speed_mps) > 2.0 &&
          std::abs(scan_gyro.z()) < 0.05) {
        const double pred_vx =
            ComputeBaseVelocityFlu(scan_filter_->get_x(), scan_gyro,
                                   config_.imu_from_base)
                .x();
        const double ratio =
            std::clamp(pred_vx / scan_wheel.speed_mps, 0.95, 1.05);
        wheel_scale_ =
            std::clamp(0.99 * wheel_scale_ + 0.01 * ratio, 0.95, 1.05);
      }
      MapIncremental();
      last_scan_done_ns_ = end_ns;
      shadow_dr_active_ = false;
      if (config_.enable_shadow_dr) {
        const auto sx = scan_filter_->get_x();
        Eigen::Isometry3d scan_imu = Eigen::Isometry3d::Identity();
        scan_imu.translation() = sx.pos;
        scan_imu.linear() = sx.rot.toRotationMatrix();
        shadow_dr_.SyncFromL1(end_ns, scan_imu * config_.imu_from_base);
      }
    } else if (scan_timed_out_ && config_.enable_shadow_dr &&
               shadow_dr_.initialized() && has_scan_wheel) {
      shadow_dr_active_ = true;
    }
  }

  ResyncForwardFilterFromScan();
  if (refreshed_forward != nullptr && has_last_imu_) {
    *refreshed_forward = BuildEstimate(last_imu_.measurement_time_unix_ns,
                                       last_imu_.angular_velocity,
                                       last_imu_.linear_acceleration, false);
    const auto scan_x = scan_filter_->get_x();
    refreshed_forward->has_scan_pose = true;
    refreshed_forward->scan_end_unix_ns = end_ns;
    refreshed_forward->scan_sequence = scan_seq;
    refreshed_forward->scan_odom3d_from_imu.translation() = scan_x.pos;
    refreshed_forward->scan_odom3d_from_imu.linear() =
        scan_x.rot.toRotationMatrix();
    refreshed_forward->deskewed_scan_base = BuildDeskewedBaseScan();
  }
  if (error != nullptr) error->clear();
  return true;
}

void FastLio2WheelEstimator::ResyncForwardFilterFromScan() {
  auto scan_x = scan_filter_->get_x();
  auto scan_p = scan_filter_->get_P();
  forward_filter_->change_x(scan_x);
  forward_filter_->change_P(scan_p);
  forward_ready_ = true;

  const int64_t scan_end_ns =
      static_cast<int64_t>(std::llround(last_scan_end_sec_ * 1e9));
  while (!imu_tail_.empty() &&
         imu_tail_.front().measurement_time_unix_ns <= scan_end_ns) {
    imu_tail_.pop_front();
  }
  if (imu_tail_.empty()) return;

  sensor_msgs::Imu prev_compat;
  prev_compat.header.stamp = compat::Time::FromSec(last_scan_end_sec_);
  prev_compat.angular_velocity.x = imu_tail_.front().angular_velocity.x();
  prev_compat.angular_velocity.y = imu_tail_.front().angular_velocity.y();
  prev_compat.angular_velocity.z = imu_tail_.front().angular_velocity.z();
  prev_compat.linear_acceleration.x = imu_tail_.front().linear_acceleration.x();
  prev_compat.linear_acceleration.y = imu_tail_.front().linear_acceleration.y();
  prev_compat.linear_acceleration.z = imu_tail_.front().linear_acceleration.z();

  for (const auto& sample : imu_tail_) {
    const auto curr_compat = ToCompat(sample);
    imu_process_->PredictStep(prev_compat, *curr_compat, *forward_filter_);
    prev_compat = *curr_compat;
  }
  if (zupt_locked_ && has_last_imu_) {
    const auto frozen_pos = scan_x.pos;
    const auto frozen_rot = scan_x.rot;
    const auto frozen_ba = scan_x.ba;
    const Eigen::Matrix3d r_zupt =
        Eigen::Matrix3d::Identity() * config_.zupt_velocity_variance;
    ApplyVelocityUpdate(forward_filter_.get(), Eigen::Vector3d::Zero(), r_zupt,
                        true, true, last_imu_.angular_velocity,
                        config_.zupt_gyro_bias_variance, false);
    auto fx = forward_filter_->get_x();
    fx.pos = frozen_pos;
    fx.rot = frozen_rot;
    fx.vel.setZero();
    fx.ba = frozen_ba;
    forward_filter_->change_x(fx);
  } else if (config_.enable_wheel_fusion && has_latest_wheel_ &&
             !latest_wheel_.wheel_slip_detected && has_last_imu_) {
    const double wheel_age_s =
        static_cast<double>(last_imu_.measurement_time_unix_ns -
                            latest_wheel_.measurement_time_unix_ns) *
        1e-9;
    if (wheel_age_s >= 0.0 && wheel_age_s <= config_.max_wheel_age_s) {
      const bool use_nhc = config_.enable_nhc_on_degeneracy && lidar_degraded_;
      Eigen::Matrix3d r_vel = Eigen::Matrix3d::Zero();
      r_vel(0, 0) = lidar_degraded_
                        ? std::min(latest_wheel_.variance,
                                   config_.degraded_wheel_speed_variance)
                        : latest_wheel_.variance;
      r_vel(1, 1) = config_.nhc_lateral_variance;
      r_vel(2, 2) = config_.nhc_vertical_variance;
      ApplyVelocityUpdate(
          forward_filter_.get(),
          Eigen::Vector3d(wheel_scale_ * latest_wheel_.speed_mps, 0.0, 0.0),
          r_vel, use_nhc, false, last_imu_.angular_velocity, 0.0, true);
    }
  }
}

void FastLio2WheelEstimator::BuildMeasurementModel(
    state_ikfom& state, esekfom::dyn_share_datastruct<double>& data) {
  laser_cloud_ori_->clear();
  corr_normvect_->clear();
  last_trans_hessian_.setZero();

  for (std::size_t i = 0; i < feats_down_body_->size(); ++i) {
    const auto& body = feats_down_body_->points[i];
    auto& world = feats_down_world_->points[i];
    const V3D p(body.x, body.y, body.z);
    const V3D transformed =
        state.rot * (state.offset_R_L_I * p + state.offset_T_L_I) + state.pos;
    world.x = static_cast<float>(transformed.x());
    world.y = static_cast<float>(transformed.y());
    world.z = static_cast<float>(transformed.z());
    world.intensity = body.intensity;
    auto& near = nearest_points_[i];
    if (data.converge) {
      std::vector<float> distances(NUM_MATCH_POINTS);
      ikdtree_->Nearest_Search(world, NUM_MATCH_POINTS, near, distances);
      point_selected_surf_[i] =
          static_cast<int>(near.size()) >= NUM_MATCH_POINTS &&
          distances[NUM_MATCH_POINTS - 1] <= 5.0F;
    }
    if (!point_selected_surf_[i]) continue;
    point_selected_surf_[i] = false;
    Eigen::Vector4f plane;
    if (!esti_plane(plane, near, 0.1F)) continue;
    float distance = 0.0F;
    if (!SelectPlaneCorrespondence(world, p, plane, &distance)) continue;
    point_selected_surf_[i] = true;
    auto& normal = normals_[i];
    normal.x = plane.x();
    normal.y = plane.y();
    normal.z = plane.z();
    normal.intensity = distance;
    laser_cloud_ori_->push_back(body);
    corr_normvect_->push_back(normal);
  }

  effect_feat_num_ = static_cast<int>(laser_cloud_ori_->size());
  if (effect_feat_num_ == 0) {
    data.valid = false;
    return;
  }

  data.h_x = Eigen::MatrixXd::Zero(effect_feat_num_, 12);
  data.h.resize(effect_feat_num_);
  for (int i = 0; i < effect_feat_num_; ++i) {
    const auto& point = laser_cloud_ori_->points[i];
    const V3D p(point.x, point.y, point.z);
    const V3D in_imu = state.offset_R_L_I * p + state.offset_T_L_I;
    M3D cross_imu;
    cross_imu << SKEW_SYM_MATRX(in_imu);
    const auto& normal = corr_normvect_->points[i];
    const V3D n(normal.x, normal.y, normal.z);
    const V3D c = state.rot.conjugate() * n;
    const V3D a = cross_imu * c;
    data.h_x.block<1, 6>(i, 0) << n.transpose(), a.transpose();
    if (config_.extrinsic_est_en) {
      M3D cross_lidar;
      cross_lidar << SKEW_SYM_MATRX(p);
      const V3D b = cross_lidar * state.offset_R_L_I.conjugate() * c;
      data.h_x.block<1, 6>(i, 6) << b.transpose(), c.transpose();
    }
    data.h(i) = -normal.intensity;
    last_trans_hessian_.noalias() += n * n.transpose();
  }
}

void FastLio2WheelEstimator::LasermapFovSegment() {
  cub_needrm_.clear();
  const auto state = scan_filter_->get_x();
  const V3D pos = state.pos + state.rot * state.offset_T_L_I;
  const double cube = config_.cube_side_length_m;
  const float range = static_cast<float>(config_.det_range_m);
  if (!localmap_initialized_) {
    for (int i = 0; i < 3; ++i) {
      local_map_points_.vertex_min[i] = static_cast<float>(pos[i] - cube / 2.0);
      local_map_points_.vertex_max[i] = static_cast<float>(pos[i] + cube / 2.0);
    }
    localmap_initialized_ = true;
    return;
  }
  float edges[3][2];
  bool move = false;
  for (int i = 0; i < 3; ++i) {
    edges[i][0] =
        std::abs(static_cast<float>(pos[i]) - local_map_points_.vertex_min[i]);
    edges[i][1] =
        std::abs(static_cast<float>(pos[i]) - local_map_points_.vertex_max[i]);
    move = move || edges[i][0] <= kMoveThreshold * range ||
           edges[i][1] <= kMoveThreshold * range;
  }
  if (!move) return;
  auto next = local_map_points_;
  const float distance = std::max(
      (static_cast<float>(cube) - 2.0F * kMoveThreshold * range) * 0.5F * 0.9F,
      range * (kMoveThreshold - 1.0F));
  for (int i = 0; i < 3; ++i) {
    auto box = local_map_points_;
    if (edges[i][0] <= kMoveThreshold * range) {
      next.vertex_min[i] -= distance;
      next.vertex_max[i] -= distance;
      box.vertex_min[i] = local_map_points_.vertex_max[i] - distance;
      cub_needrm_.push_back(box);
    } else if (edges[i][1] <= kMoveThreshold * range) {
      next.vertex_min[i] += distance;
      next.vertex_max[i] += distance;
      box.vertex_max[i] = local_map_points_.vertex_min[i] + distance;
      cub_needrm_.push_back(box);
    }
  }
  local_map_points_ = next;
  PointVector removed;
  ikdtree_->acquire_removed_points(removed);
  ikdtree_->Delete_Point_Boxes(cub_needrm_);
}

void FastLio2WheelEstimator::MapIncremental() {
  PointVector to_add, no_downsample;
  const double voxel = config_.filter_size_map_m;
  for (std::size_t i = 0; i < feats_down_body_->size(); ++i) {
    PointBodyToWorld(&feats_down_body_->points[i],
                     &feats_down_world_->points[i]);
    const auto& world = feats_down_world_->points[i];
    const auto& near = nearest_points_[i];
    if (near.empty() || last_scan_end_sec_ - first_lidar_time_sec_ < 0.1) {
      to_add.push_back(world);
      continue;
    }
    PointType middle;
    middle.x =
        static_cast<float>(std::floor(world.x / voxel) * voxel + 0.5 * voxel);
    middle.y =
        static_cast<float>(std::floor(world.y / voxel) * voxel + 0.5 * voxel);
    middle.z =
        static_cast<float>(std::floor(world.z / voxel) * voxel + 0.5 * voxel);
    if (std::abs(near[0].x - middle.x) > 0.5 * voxel &&
        std::abs(near[0].y - middle.y) > 0.5 * voxel &&
        std::abs(near[0].z - middle.z) > 0.5 * voxel) {
      no_downsample.push_back(world);
      continue;
    }
    bool add = true;
    if (static_cast<int>(near.size()) >= NUM_MATCH_POINTS) {
      for (int j = 0; j < NUM_MATCH_POINTS; ++j) {
        if (SquaredDist(near[j], middle) < SquaredDist(world, middle)) {
          add = false;
          break;
        }
      }
    }
    if (add) to_add.push_back(world);
  }
  ikdtree_->Add_Points(to_add, true);
  ikdtree_->Add_Points(no_downsample, false);
}

void FastLio2WheelEstimator::PointBodyToWorld(const PointType* in,
                                              PointType* out) const {
  const auto state = scan_filter_->get_x();
  const V3D p(in->x, in->y, in->z);
  const V3D world =
      state.rot * (state.offset_R_L_I * p + state.offset_T_L_I) + state.pos;
  *out = *in;
  out->x = static_cast<float>(world.x());
  out->y = static_cast<float>(world.y());
  out->z = static_cast<float>(world.z());
}

L1OdomEstimate FastLio2WheelEstimator::BuildEstimate(
    int64_t time_ns, const Eigen::Vector3d& raw_gyro,
    const Eigen::Vector3d& raw_acc, bool is_imu_predicted) {
  L1OdomEstimate out;
  out.measurement_time_unix_ns = time_ns;
  out.source_sequence = ++estimate_seq_;
  out.initialized = forward_ready_;
  out.is_imu_predicted = is_imu_predicted;
  out.scan_match_valid = last_scan_match_valid_;
  out.lidar_degraded = lidar_degraded_;
  out.nhc_active = nhc_active_;
  out.wheel_fused = wheel_fused_;
  out.zupt_locked = zupt_locked_;
  out.stationary = stationary_qualified_;
  out.effective_features = effect_feat_num_;
  out.longitudinal_eigenvalue = longitudinal_eigenvalue_;
  out.wheel_residual_mps = wheel_residual_mps_;
  out.nhc_vy_residual = nhc_vy_residual_;
  out.wheel_scale = wheel_scale_;
  out.shadow_residual_m = shadow_dr_.residual_0p5s_m();
  out.last_scan_process_ms = last_scan_process_ms_;
  out.max_imu_gap_ms = max_imu_gap_ms_;
  out.dist_since_degraded_m = dist_since_degraded_m_;
  out.ikdtree_frozen = ikdtree_frozen_;
  out.shadow_dr_active = shadow_dr_active_;

  uint32_t mask = OdomHealth::REASON_NONE;
  if (max_imu_gap_ms_ > 50.0) mask |= OdomHealth::INPUT_TIMESTAMP_GAP;
  if (!first_scan_ &&
      effect_feat_num_ < config_.lidar_degeneracy_min_features) {
    mask |= OdomHealth::LOW_EFFECTIVE_POINTS;
  }
  if (!first_scan_ && longitudinal_eigenvalue_ <
                          config_.lidar_degeneracy_eigenvalue_threshold) {
    mask |= OdomHealth::DEGENERATE_TRANS;
  }
  if (has_latest_wheel_ && latest_wheel_.wheel_slip_detected) {
    mask |= OdomHealth::WHEEL_SLIP_OR_DIFF;
  }
  if (shadow_dr_.residual_0p5s_m() > config_.shadow_residual_warn_m) {
    mask |= OdomHealth::WHEEL_SLIP_OR_DIFF;
  }
  if (shadow_dr_active_) mask |= OdomHealth::SHADOW_DR_FALLBACK;
  if (scan_timed_out_) mask |= OdomHealth::PROCESS_TIMEOUT;
  out.health_reason_mask = mask;

  if (zupt_locked_) {
    out.motion_state = OdomHealth::ZUPT_LOCKED;
  } else if (stationary_count_ > 0) {
    out.motion_state = OdomHealth::STANDSTILL_PENDING;
  } else {
    out.motion_state = OdomHealth::MOVING;
  }

  if (!forward_ready_) {
    out.health_level = OdomHealth::INITIALIZING;
  } else if (shadow_dr_active_ || nhc_active_ || lidar_degraded_) {
    out.health_level = OdomHealth::DEGRADED;
  } else {
    out.health_level = OdomHealth::OK;
  }

  if (!forward_ready_) return out;

  const auto state = forward_filter_->get_x();
  const auto cov = forward_filter_->get_P();
  if (shadow_dr_active_ && shadow_dr_.initialized()) {
    const Eigen::Isometry3d odom_imu =
        shadow_dr_.odom3d_from_base() * config_.imu_from_base.inverse();
    out.odom3d_from_imu = odom_imu;
    const Eigen::Vector3d omega_imu = raw_gyro - state.bg;
    const Eigen::Vector3d omega_odom = odom_imu.linear() * omega_imu;
    const Eigen::Vector3d imu_to_base_odom =
        shadow_dr_.odom3d_from_base().translation() - odom_imu.translation();
    out.velocity_odom3d_imu =
        shadow_dr_.velocity_odom3d_base() - omega_odom.cross(imu_to_base_odom);
    out.angular_velocity_imu = omega_imu;
  } else {
    out.odom3d_from_imu.translation() = state.pos;
    out.odom3d_from_imu.linear() = state.rot.toRotationMatrix();
    out.velocity_odom3d_imu = state.vel;
    out.angular_velocity_imu = raw_gyro - state.bg;
  }
  out.linear_acceleration_imu =
      raw_acc * imu_process_->acc_scale() - state.ba +
      out.odom3d_from_imu.linear().transpose() *
          Eigen::Vector3d(state.grav[0], state.grav[1], state.grav[2]);
  out.gravity_odom3d =
      Eigen::Vector3d(state.grav[0], state.grav[1], state.grav[2]);
  const double pos_trace = std::max(0.0, cov.block<3, 3>(0, 0).trace());
  out.position_error_bound_m = std::max(0.01, std::sqrt(pos_trace));
  return out;
}

}  // namespace apollo::localization::fast_lio2
