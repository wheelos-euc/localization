// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#include "modules/localization/odom/sliding_window_odom_buffer.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <stdexcept>
#include <string>
#include <vector>

#include "modules/common/math/euler_angles_zxy.h"
#include "modules/common/math/math_utils.h"
#include "modules/common/math/quaternion.h"

namespace apollo::localization::local_odom {
namespace {

bool IsRigid(const Eigen::Isometry3d& transform) {
  const Eigen::Matrix3d rotation = transform.linear();
  return transform.matrix().allFinite() &&
         (rotation.transpose() * rotation - Eigen::Matrix3d::Identity())
                 .norm() < 1e-6 &&
         std::abs(rotation.determinant() - 1.0) < 1e-6;
}

double NormalizeAngle(double angle) {
  return apollo::common::math::NormalizeAngle(angle);
}

void ComputeGravityPitchRoll(const Eigen::Matrix3d& r_odom3d_base,
                             const Eigen::Vector3d& gravity_odom3d,
                             double* pitch, double* roll) {
  const double grav_norm = gravity_odom3d.norm();
  const Eigen::Vector3d u_up = grav_norm > 1e-6
                                   ? (-gravity_odom3d / grav_norm).eval()
                                   : Eigen::Vector3d::UnitZ();
  const double f_z = r_odom3d_base.col(0).dot(u_up);
  const double l_z = r_odom3d_base.col(1).dot(u_up);
  const double u_z = r_odom3d_base.col(2).dot(u_up);
  *pitch = std::atan2(f_z, std::hypot(l_z, u_z));
  *roll = std::atan2(l_z, u_z);
}

void WritePoint(const Eigen::Vector3d& value, apollo::common::Point3D* point) {
  point->set_x(value.x());
  point->set_y(value.y());
  point->set_z(value.z());
}

void WritePointEnu(const Eigen::Vector3d& value, apollo::common::PointENU* pt) {
  pt->set_x(value.x());
  pt->set_y(value.y());
  pt->set_z(value.z());
}

void WriteQuaternion(const Eigen::Quaterniond& value,
                     apollo::common::Quaternion* quaternion) {
  quaternion->set_qx(value.x());
  quaternion->set_qy(value.y());
  quaternion->set_qz(value.z());
  quaternion->set_qw(value.w());
}

}  // namespace

SlidingWindowOdomBuffer::SlidingWindowOdomBuffer(
    const SlidingWindowBufferOptions& options)
    : options_(options) {
  if (options_.history_duration_ns <= 0 || options_.history_capacity < 2 ||
      options_.maximum_interpolation_gap_ns == 0) {
    throw std::invalid_argument("invalid sliding-window ODOM bounds");
  }
}

bool SlidingWindowOdomBuffer::AddL1Estimate(
    const fast_lio2::L1OdomEstimate& l1,
    const Eigen::Isometry3d& sensor_from_base,
    const std::string& producer_session, uint64_t generation,
    bool diagnostic_only, OdomSample* committed, std::string* error) {
  const auto fail = [error](const std::string& reason) {
    if (error != nullptr) *error = reason;
    return false;
  };
  if (!l1.initialized || l1.measurement_time_unix_ns <= 0 ||
      l1.source_sequence == 0 || producer_session.empty() || generation == 0 ||
      !IsRigid(sensor_from_base) || !IsRigid(l1.odom3d_from_imu) ||
      !l1.velocity_odom3d_imu.allFinite() ||
      !l1.angular_velocity_imu.allFinite() ||
      !l1.linear_acceleration_imu.allFinite() ||
      !l1.gravity_odom3d.allFinite()) {
    return fail("invalid L1 estimate or calibration transform");
  }

  const Eigen::Isometry3d odom3d_from_base =
      l1.odom3d_from_imu * sensor_from_base;
  const Eigen::Vector3d omega_odom3d =
      l1.odom3d_from_imu.linear() * l1.angular_velocity_imu;
  const Eigen::Vector3d imu_to_base_odom3d =
      odom3d_from_base.translation() - l1.odom3d_from_imu.translation();
  const Eigen::Vector3d vel_odom3d_base =
      l1.velocity_odom3d_imu + omega_odom3d.cross(imu_to_base_odom3d);
  const Eigen::Matrix3d r_base_imu = sensor_from_base.linear().transpose();
  const Eigen::Vector3d omega_base = r_base_imu * l1.angular_velocity_imu;
  const Eigen::Vector3d p_ib = sensor_from_base.translation();
  const Eigen::Vector3d acc_base =
      r_base_imu *
      (l1.linear_acceleration_imu +
       l1.angular_velocity_imu.cross(l1.angular_velocity_imu.cross(p_ib)));
  const Eigen::Vector3d vel_base_flu =
      odom3d_from_base.linear().transpose() * vel_odom3d_base;

  OdomSample sample;
  sample.measurement_time_unix_ns = l1.measurement_time_unix_ns;
  sample.source_sequence = l1.source_sequence;
  sample.producer_session = producer_session;
  sample.generation = generation;
  sample.odom3d_from_base = odom3d_from_base;
  sample.velocity_odom3d_base = vel_odom3d_base;
  sample.angular_velocity_base = omega_base;
  sample.linear_acceleration_base = acc_base;
  sample.gravity_odom3d = l1.gravity_odom3d;
  sample.position_error_bound_m = std::isfinite(l1.position_error_bound_m)
                                      ? l1.position_error_bound_m
                                      : 0.05;
  sample.zupt_locked = l1.zupt_locked;
  sample.lidar_degraded = l1.lidar_degraded;
  sample.nhc_active = l1.nhc_active;
  sample.wheel_fused = l1.wheel_fused;
  sample.stationary = l1.stationary;
  sample.ikdtree_frozen = l1.ikdtree_frozen;
  sample.longitudinal_eigenvalue = l1.longitudinal_eigenvalue;
  sample.effective_features = l1.effective_features;
  sample.wheel_scale = l1.wheel_scale;
  sample.shadow_residual_m = l1.shadow_residual_m;
  sample.wheel_residual_mps = l1.wheel_residual_mps;
  sample.nhc_vy_residual = l1.nhc_vy_residual;
  sample.last_scan_process_ms = l1.last_scan_process_ms;
  sample.max_imu_gap_ms = l1.max_imu_gap_ms;
  sample.dist_since_degraded_m = l1.dist_since_degraded_m;
  sample.health_level = l1.health_level;
  sample.motion_state = l1.motion_state;
  sample.health_reason_mask = l1.health_reason_mask;
  sample.wheel_slip =
      (l1.health_reason_mask & OdomHealth::WHEEL_SLIP_OR_DIFF) != 0;
  sample.diagnostic_only = diagnostic_only;

  double pitch = 0.0;
  double roll = 0.0;
  ComputeGravityPitchRoll(odom3d_from_base.linear(), l1.gravity_odom3d, &pitch,
                          &roll);

  std::lock_guard<std::mutex> lock(mutex_);
  if (!samples_.empty()) {
    const auto& last = samples_.back();
    if (sample.producer_session != last.producer_session ||
        sample.generation != last.generation) {
      return fail("ODOM producer epoch changed without buffer reset");
    }
    if (sample.source_sequence <= last.source_sequence) {
      return fail("ODOM source sequence is duplicate or regressing");
    }
    if (sample.measurement_time_unix_ns <= last.measurement_time_unix_ns) {
      return fail("ODOM measurement time is duplicate or regressing");
    }
  }

  if (!has_last_unlatched_3d_) {
    accumulated_odom_2d_ = Odom2dState{};
    accumulated_odom_2d_.pitch = pitch;
    accumulated_odom_2d_.roll = roll;
    last_3d_pose_ = odom3d_from_base;
    has_last_unlatched_3d_ = true;
  } else if (l1.zupt_locked) {
    // Hard-lock planar increment while standstill is verified; keep updating
    // last_3d_pose_ so releasing brakes does not introduce a step
    // discontinuity.
    last_3d_pose_ = odom3d_from_base;
    sample.velocity_odom3d_base.setZero();
    sample.angular_velocity_base.setZero();
    sample.linear_acceleration_base.setZero();
  } else {
    const Eigen::Isometry3d delta_3d =
        last_3d_pose_.inverse() * odom3d_from_base;
    const double dx_flu = delta_3d.translation().x();
    const double dy_flu = delta_3d.translation().y();
    const double dyaw_flu =
        std::atan2(delta_3d.rotation()(1, 0), delta_3d.rotation()(0, 0));

    const double grav_norm = l1.gravity_odom3d.norm();
    const Eigen::Vector3d u_up = grav_norm > 1e-6
                                     ? (-l1.gravity_odom3d / grav_norm).eval()
                                     : Eigen::Vector3d::UnitZ();
    const double dz =
        (odom3d_from_base.translation() - last_3d_pose_.translation())
            .dot(u_up);

    const double cos_h = std::cos(accumulated_odom_2d_.heading);
    const double sin_h = std::sin(accumulated_odom_2d_.heading);
    accumulated_odom_2d_.x += cos_h * dx_flu - sin_h * dy_flu;
    accumulated_odom_2d_.y += sin_h * dx_flu + cos_h * dy_flu;
    accumulated_odom_2d_.z += dz;
    accumulated_odom_2d_.heading =
        NormalizeAngle(accumulated_odom_2d_.heading + dyaw_flu);
    last_3d_pose_ = odom3d_from_base;
  }

  accumulated_odom_2d_.pitch = pitch;
  accumulated_odom_2d_.roll = roll;
  if (l1.zupt_locked) {
    accumulated_odom_2d_.vx_flu = 0.0;
    accumulated_odom_2d_.vy_flu = 0.0;
    accumulated_odom_2d_.wz_base = 0.0;
    accumulated_odom_2d_.ax_flu = 0.0;
  } else {
    accumulated_odom_2d_.vx_flu = vel_base_flu.x();
    accumulated_odom_2d_.vy_flu = vel_base_flu.y();
    accumulated_odom_2d_.wz_base = omega_base.z();
    accumulated_odom_2d_.ax_flu = acc_base.x();
  }

  // Online extrinsic yaw misalignment diagnostic (<0.3 deg check on straight
  // runs).
  if (!l1.zupt_locked &&
      std::abs(vel_base_flu.x()) >=
          options_.calibration_yaw_check_min_speed_mps &&
      std::abs(omega_base.z()) <= options_.calibration_yaw_check_max_wz_radps) {
    const double beta =
        std::atan2(vel_base_flu.y(), std::abs(vel_base_flu.x()));
    if (!has_yaw_bias_estimate_) {
      filtered_yaw_bias_rad_ = beta;
      has_yaw_bias_estimate_ = true;
    } else {
      filtered_yaw_bias_rad_ = 0.95 * filtered_yaw_bias_rad_ + 0.05 * beta;
    }
  }
  sample.calibration_yaw_bias_rad = filtered_yaw_bias_rad_;
  sample.calibration_yaw_warning =
      has_yaw_bias_estimate_ && std::abs(filtered_yaw_bias_rad_) >
                                    options_.calibration_yaw_warn_threshold_rad;

  if (l1.zupt_locked) {
    sample.health = ODOM_ZUPT_LOCKED;
  } else if (l1.lidar_degraded) {
    sample.health = ODOM_LIDAR_DEGRADED_WHEEL_NHC;
  } else if (sample.calibration_yaw_warning) {
    sample.health = ODOM_CALIBRATION_WARNING;
  } else {
    sample.health = ODOM_HEALTHY;
  }

  sample.odom_2d = accumulated_odom_2d_;
  samples_.push_back(sample);
  const int64_t cutoff =
      sample.measurement_time_unix_ns - options_.history_duration_ns;
  while (samples_.size() > 1 &&
         (samples_.size() > options_.history_capacity ||
          samples_.front().measurement_time_unix_ns < cutoff)) {
    samples_.pop_front();
  }
  if (committed != nullptr) *committed = sample;
  if (error != nullptr) error->clear();
  return true;
}

bool SlidingWindowOdomBuffer::AddSample(const OdomSample& sample,
                                        std::string* error) {
  const auto fail = [error](const std::string& reason) {
    if (error != nullptr) *error = reason;
    return false;
  };
  if (sample.measurement_time_unix_ns <= 0 || sample.source_sequence == 0 ||
      sample.producer_session.empty() || sample.generation == 0 ||
      !IsRigid(sample.odom3d_from_base) ||
      !sample.velocity_odom3d_base.allFinite() ||
      !sample.angular_velocity_base.allFinite()) {
    return fail("invalid ODOM sample");
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!samples_.empty()) {
    const auto& last = samples_.back();
    if (sample.producer_session != last.producer_session ||
        sample.generation != last.generation) {
      return fail("ODOM producer epoch changed without buffer reset");
    }
    if (sample.source_sequence <= last.source_sequence) {
      return fail("ODOM source sequence is duplicate or regressing");
    }
    if (sample.measurement_time_unix_ns <= last.measurement_time_unix_ns) {
      return fail("ODOM measurement time is duplicate or regressing");
    }
  }
  samples_.push_back(sample);
  last_3d_pose_ = sample.odom3d_from_base;
  accumulated_odom_2d_ = sample.odom_2d;
  has_last_unlatched_3d_ = true;
  const int64_t cutoff =
      sample.measurement_time_unix_ns - options_.history_duration_ns;
  while (samples_.size() > 1 &&
         (samples_.size() > options_.history_capacity ||
          samples_.front().measurement_time_unix_ns < cutoff)) {
    samples_.pop_front();
  }
  return true;
}

bool SlidingWindowOdomBuffer::SampleAt(int64_t time_unix_ns, OdomSample* sample,
                                       RelativePoseQueryStatus* status,
                                       std::string* detail) const {
  if (time_unix_ns > samples_.back().measurement_time_unix_ns) {
    *status = RELATIVE_POSE_FUTURE_TIME;
    *detail = "query time is newer than the latest measurement";
    return false;
  }
  if (time_unix_ns < samples_.front().measurement_time_unix_ns) {
    *status = RELATIVE_POSE_OUTSIDE_HISTORY;
    *detail = "query time has aged out of ODOM history";
    return false;
  }
  const auto upper =
      std::lower_bound(samples_.begin(), samples_.end(), time_unix_ns,
                       [](const OdomSample& item, int64_t t) {
                         return item.measurement_time_unix_ns < t;
                       });
  if (upper == samples_.end()) {
    *status = RELATIVE_POSE_FUTURE_TIME;
    *detail = "query time is newer than the latest measurement";
    return false;
  }
  if (upper->measurement_time_unix_ns == time_unix_ns) {
    *sample = *upper;
    return true;
  }
  if (upper == samples_.begin()) {
    *status = RELATIVE_POSE_OUTSIDE_HISTORY;
    *detail = "query time has no preceding measurement";
    return false;
  }
  const auto lower = std::prev(upper);
  const uint64_t gap = static_cast<uint64_t>(upper->measurement_time_unix_ns -
                                             lower->measurement_time_unix_ns);
  if (gap > options_.maximum_interpolation_gap_ns) {
    *status = RELATIVE_POSE_GAP_TOO_LARGE;
    *detail = "interpolation interval exceeds configured maximum";
    return false;
  }

  const double w =
      static_cast<double>(time_unix_ns - lower->measurement_time_unix_ns) /
      static_cast<double>(gap);

  OdomSample interp = *lower;
  interp.measurement_time_unix_ns = time_unix_ns;
  interp.odom3d_from_base = Eigen::Isometry3d::Identity();
  interp.odom3d_from_base.translation() =
      lower->odom3d_from_base.translation() * (1.0 - w) +
      upper->odom3d_from_base.translation() * w;
  const Eigen::Quaterniond q_lo(lower->odom3d_from_base.linear());
  const Eigen::Quaterniond q_hi(upper->odom3d_from_base.linear());
  interp.odom3d_from_base.linear() =
      q_lo.slerp(w, q_hi).normalized().toRotationMatrix();

  interp.odom_2d.x = lower->odom_2d.x * (1.0 - w) + upper->odom_2d.x * w;
  interp.odom_2d.y = lower->odom_2d.y * (1.0 - w) + upper->odom_2d.y * w;
  interp.odom_2d.z = lower->odom_2d.z * (1.0 - w) + upper->odom_2d.z * w;
  interp.odom_2d.heading = NormalizeAngle(
      lower->odom_2d.heading +
      w * NormalizeAngle(upper->odom_2d.heading - lower->odom_2d.heading));
  interp.odom_2d.pitch = NormalizeAngle(
      lower->odom_2d.pitch +
      w * NormalizeAngle(upper->odom_2d.pitch - lower->odom_2d.pitch));
  interp.odom_2d.roll = NormalizeAngle(
      lower->odom_2d.roll +
      w * NormalizeAngle(upper->odom_2d.roll - lower->odom_2d.roll));
  interp.odom_2d.vx_flu =
      lower->odom_2d.vx_flu * (1.0 - w) + upper->odom_2d.vx_flu * w;
  interp.odom_2d.vy_flu =
      lower->odom_2d.vy_flu * (1.0 - w) + upper->odom_2d.vy_flu * w;
  interp.odom_2d.wz_base =
      lower->odom_2d.wz_base * (1.0 - w) + upper->odom_2d.wz_base * w;
  interp.odom_2d.ax_flu =
      lower->odom_2d.ax_flu * (1.0 - w) + upper->odom_2d.ax_flu * w;
  interp.position_error_bound_m =
      std::max(lower->position_error_bound_m, upper->position_error_bound_m);
  interp.stationary = lower->stationary && upper->stationary;
  *sample = interp;
  return true;
}

Odom2dQueryResult SlidingWindowOdomBuffer::QueryOdom2dPose(
    int64_t time_unix_ns, const std::string& producer_session,
    uint64_t generation) const {
  Odom2dQueryResult result;
  if (time_unix_ns <= 0 || producer_session.empty() || generation == 0) {
    result.status = RELATIVE_POSE_INVALID_REQUEST;
    result.detail = "query time and ODOM epoch are required";
    return result;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (samples_.empty()) {
    result.status = RELATIVE_POSE_OUTSIDE_HISTORY;
    result.detail = "ODOM history is empty";
    return result;
  }
  if (producer_session != samples_.back().producer_session ||
      generation != samples_.back().generation) {
    result.status = RELATIVE_POSE_EPOCH_MISMATCH;
    result.detail = "query epoch does not match the active ODOM epoch";
    return result;
  }
  if (time_unix_ns <
      samples_.back().measurement_time_unix_ns - options_.history_duration_ns) {
    result.status = RELATIVE_POSE_OUTSIDE_HISTORY;
    result.detail = "query time is older than the configured 10s horizon";
    return result;
  }
  OdomSample at_time;
  if (!SampleAt(time_unix_ns, &at_time, &result.status, &result.detail)) {
    return result;
  }
  result.status = RELATIVE_POSE_OK;
  result.detail.clear();
  result.odom_2d = at_time.odom_2d;
  result.orientation_odom3d_base =
      Eigen::Quaterniond(at_time.odom3d_from_base.linear()).normalized();
  result.position_error_bound_m = at_time.position_error_bound_m;
  result.health = at_time.health;
  result.stationary = at_time.stationary;
  return result;
}

Odom3dQueryResult SlidingWindowOdomBuffer::QueryOdom3dPose(
    int64_t time_unix_ns, const std::string& producer_session,
    uint64_t generation) const {
  Odom3dQueryResult result;
  if (time_unix_ns <= 0 || producer_session.empty() || generation == 0) {
    result.status = RELATIVE_POSE_INVALID_REQUEST;
    result.detail = "query time and ODOM epoch are required";
    return result;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (samples_.empty()) {
    result.status = RELATIVE_POSE_OUTSIDE_HISTORY;
    result.detail = "ODOM history is empty";
    return result;
  }
  if (producer_session != samples_.back().producer_session ||
      generation != samples_.back().generation) {
    result.status = RELATIVE_POSE_EPOCH_MISMATCH;
    result.detail = "query epoch does not match the active ODOM epoch";
    return result;
  }
  if (time_unix_ns <
      samples_.back().measurement_time_unix_ns - options_.history_duration_ns) {
    result.status = RELATIVE_POSE_OUTSIDE_HISTORY;
    result.detail = "query time is older than the configured 10s horizon";
    return result;
  }
  OdomSample at_time;
  if (!SampleAt(time_unix_ns, &at_time, &result.status, &result.detail)) {
    return result;
  }
  result.status = RELATIVE_POSE_OK;
  result.detail.clear();
  result.producer_session = at_time.producer_session;
  result.generation = at_time.generation;
  result.odom3d_from_base = at_time.odom3d_from_base;
  result.odom_2d = at_time.odom_2d;
  result.position_error_bound_m = at_time.position_error_bound_m;
  result.health = at_time.health;
  result.stationary = at_time.stationary;
  return result;
}

Odom3dQueryResult SlidingWindowOdomBuffer::QueryOdom3dPoseLatestEpoch(
    int64_t time_unix_ns) const {
  std::string session;
  uint64_t generation = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (samples_.empty()) {
      Odom3dQueryResult empty;
      empty.status = RELATIVE_POSE_OUTSIDE_HISTORY;
      empty.detail = "ODOM history is empty";
      return empty;
    }
    session = samples_.back().producer_session;
    generation = samples_.back().generation;
  }
  return QueryOdom3dPose(time_unix_ns, session, generation);
}

std::vector<Odom2dState> SlidingWindowOdomBuffer::QueryRecentTrajectory2d(
    double max_length_m, double min_step_m, int64_t max_time_unix_ns,
    std::string* producer_session_out, uint64_t* generation_out) const {
  std::vector<Odom2dState> result;
  if (max_length_m <= 0.0 || min_step_m <= 0.0) return result;
  std::lock_guard<std::mutex> lock(mutex_);
  if (samples_.empty()) return result;

  if (producer_session_out != nullptr) {
    *producer_session_out = samples_.back().producer_session;
  }
  if (generation_out != nullptr) {
    *generation_out = samples_.back().generation;
  }

  std::size_t end_idx = samples_.size();
  if (max_time_unix_ns > 0) {
    auto upper =
        std::upper_bound(samples_.begin(), samples_.end(), max_time_unix_ns,
                         [](int64_t t, const OdomSample& s) {
                           return t < s.measurement_time_unix_ns;
                         });
    end_idx = static_cast<std::size_t>(std::distance(samples_.begin(), upper));
  }
  if (end_idx == 0) return result;

  std::vector<Odom2dState> reversed;
  const auto& last = samples_[end_idx - 1];
  reversed.push_back(last.odom_2d);
  double accum_len = 0.0;
  Odom2dState prev_kept = last.odom_2d;
  Odom2dState prev_step = last.odom_2d;

  for (std::size_t i = end_idx - 1; i > 0; --i) {
    const auto& cur = samples_[i - 1].odom_2d;
    accum_len += std::hypot(prev_step.x - cur.x, prev_step.y - cur.y);
    prev_step = cur;
    if (std::hypot(prev_kept.x - cur.x, prev_kept.y - cur.y) >= min_step_m) {
      reversed.push_back(cur);
      prev_kept = cur;
    }
    if (accum_len >= max_length_m) break;
  }
  if (reversed.size() == 1 && end_idx >= 2) {
    const auto& first = samples_.front().odom_2d;
    if (std::hypot(prev_kept.x - first.x, prev_kept.y - first.y) > 1e-4) {
      reversed.push_back(first);
    }
  }
  result.assign(reversed.rbegin(), reversed.rend());
  return result;
}

RelativePoseResult SlidingWindowOdomBuffer::GetRelativePose(
    int64_t time_from_unix_ns, int64_t time_to_unix_ns,
    const std::string& producer_session, uint64_t generation) const {
  RelativePoseResult result;
  if (time_from_unix_ns <= 0 || time_to_unix_ns <= 0 ||
      producer_session.empty() || generation == 0) {
    result.status = RELATIVE_POSE_INVALID_REQUEST;
    result.detail = "query times and ODOM epoch are required";
    return result;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (samples_.empty()) {
    result.status = RELATIVE_POSE_OUTSIDE_HISTORY;
    result.detail = "ODOM history is empty";
    return result;
  }
  if (producer_session != samples_.back().producer_session ||
      generation != samples_.back().generation) {
    result.status = RELATIVE_POSE_EPOCH_MISMATCH;
    result.detail = "query epoch does not match the active ODOM epoch";
    return result;
  }
  const int64_t oldest_allowed =
      samples_.back().measurement_time_unix_ns - options_.history_duration_ns;
  if (time_from_unix_ns < oldest_allowed || time_to_unix_ns < oldest_allowed) {
    result.status = RELATIVE_POSE_OUTSIDE_HISTORY;
    result.detail = "query time is older than the configured 10s horizon";
    return result;
  }
  OdomSample from_sample;
  OdomSample to_sample;
  if (!SampleAt(time_from_unix_ns, &from_sample, &result.status,
                &result.detail) ||
      !SampleAt(time_to_unix_ns, &to_sample, &result.status, &result.detail)) {
    return result;
  }
  result.status = RELATIVE_POSE_OK;
  result.base_to_from =
      to_sample.odom3d_from_base.inverse() * from_sample.odom3d_from_base;
  const double dx_world = to_sample.odom_2d.x - from_sample.odom_2d.x;
  const double dy_world = to_sample.odom_2d.y - from_sample.odom_2d.y;
  const double c = std::cos(to_sample.odom_2d.heading);
  const double s = std::sin(to_sample.odom_2d.heading);
  result.dx_2d = c * dx_world + s * dy_world;
  result.dy_2d = -s * dx_world + c * dy_world;
  result.dheading_2d =
      NormalizeAngle(to_sample.odom_2d.heading - from_sample.odom_2d.heading);
  result.detail.clear();
  return result;
}

bool SlidingWindowOdomBuffer::Latest(OdomSample* out) const {
  if (out == nullptr) return false;
  std::lock_guard<std::mutex> lock(mutex_);
  if (samples_.empty()) return false;
  *out = samples_.back();
  return true;
}

std::size_t SlidingWindowOdomBuffer::size() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return samples_.size();
}

LocalOdometryState EncodeLocalOdometryState(const OdomSample& sample,
                                            const std::string& odom_frame,
                                            const std::string& base_frame,
                                            const std::string& clock_id,
                                            int64_t receive_time_unix_ns,
                                            int64_t publish_time_unix_ns,
                                            int64_t validity_horizon_ns) {
  LocalOdometryState state;
  state.set_measurement_time_unix_ns(sample.measurement_time_unix_ns);
  state.set_source_sequence(sample.source_sequence);
  state.set_producer_session(sample.producer_session);
  state.set_generation(sample.generation);
  state.set_odom_frame(odom_frame);
  state.set_base_frame(base_frame);
  WritePoint(sample.odom3d_from_base.translation(),
             state.mutable_position_odom_base());
  WriteQuaternion(Eigen::Quaterniond(sample.odom3d_from_base.linear()),
                  state.mutable_orientation_odom_base());
  WritePoint(sample.velocity_odom3d_base, state.mutable_velocity_odom_base());
  WritePoint(sample.angular_velocity_base,
             state.mutable_angular_velocity_base());
  state.set_diagnostic_only(sample.diagnostic_only);
  state.set_receive_time_unix_ns(receive_time_unix_ns);
  state.set_publish_time_unix_ns(publish_time_unix_ns);
  state.set_clock_id(clock_id);
  state.set_valid_until_unix_ns(publish_time_unix_ns +
                                std::max<int64_t>(1, validity_horizon_ns));

  auto* pose_2d = state.mutable_odom_2d_pose();
  pose_2d->set_x(sample.odom_2d.x);
  pose_2d->set_y(sample.odom_2d.y);
  pose_2d->set_z(sample.odom_2d.z);
  pose_2d->set_heading(sample.odom_2d.heading);
  pose_2d->set_pitch(sample.odom_2d.pitch);
  pose_2d->set_roll(sample.odom_2d.roll);
  pose_2d->set_vx_flu(sample.odom_2d.vx_flu);
  pose_2d->set_vy_flu(sample.odom_2d.vy_flu);
  pose_2d->set_wz_base(sample.odom_2d.wz_base);
  pose_2d->set_ax_flu(sample.odom_2d.ax_flu);

  WritePoint(sample.gravity_odom3d, state.mutable_gravity_odom3d());
  state.set_position_error_bound_m(sample.position_error_bound_m);
  state.set_health(sample.health);
  state.set_zupt_locked(sample.zupt_locked);
  state.set_lidar_degraded(sample.lidar_degraded);
  state.set_nhc_active(sample.nhc_active);
  state.set_wheel_fused(sample.wheel_fused);
  state.set_stationary(sample.stationary);
  state.set_calibration_yaw_warning(sample.calibration_yaw_warning);
  state.set_calibration_yaw_bias_rad(sample.calibration_yaw_bias_rad);
  return state;
}

apollo::localization::LocalizationEstimate EncodeLocalizationEstimate(
    const OdomSample& sample, const std::string& odom_frame,
    uint32_t sequence_num, double publish_time_sec) {
  apollo::localization::LocalizationEstimate msg;
  auto* header = msg.mutable_header();
  header->set_module_name("localization");
  header->set_timestamp_sec(publish_time_sec);
  header->set_sequence_num(sequence_num);
  header->set_frame_id(odom_frame);
  msg.set_measurement_time(
      static_cast<double>(sample.measurement_time_unix_ns) * 1e-9);

  const auto& o2d = sample.odom_2d;
  auto* pose = msg.mutable_pose();
  WritePointEnu({o2d.x, o2d.y, o2d.z}, pose->mutable_position());

  // Apollo Pose orientation is RFU-to-world (yaw = heading - pi/2 in ZXY).
  const double yaw_zxy = NormalizeAngle(o2d.heading - M_PI_2);
  const apollo::common::math::EulerAnglesZXYd euler(o2d.roll, o2d.pitch,
                                                    yaw_zxy);
  const Eigen::Quaterniond q_odom2d_rfu = euler.ToQuaternion();
  WriteQuaternion(q_odom2d_rfu, pose->mutable_orientation());
  pose->set_heading(o2d.heading);
  WritePoint({o2d.pitch, o2d.roll, yaw_zxy}, pose->mutable_euler_angles());

  const double c = std::cos(o2d.heading);
  const double s = std::sin(o2d.heading);
  const Eigen::Vector3d vel_odom2d(c * o2d.vx_flu - s * o2d.vy_flu,
                                   s * o2d.vx_flu + c * o2d.vy_flu, 0.0);
  WritePoint(vel_odom2d, pose->mutable_linear_velocity());

  // FLU (F, L, U) -> RFU (R = -L, F = F, U = U)
  const Eigen::Vector3d omega_rfu(-sample.angular_velocity_base.y(),
                                  sample.angular_velocity_base.x(),
                                  sample.angular_velocity_base.z());
  const Eigen::Vector3d acc_rfu(-sample.linear_acceleration_base.y(),
                                sample.linear_acceleration_base.x(),
                                sample.linear_acceleration_base.z());
  WritePoint(omega_rfu, pose->mutable_angular_velocity_vrf());
  WritePoint(acc_rfu, pose->mutable_linear_acceleration_vrf());
  WritePoint(q_odom2d_rfu * omega_rfu, pose->mutable_angular_velocity());
  WritePoint(q_odom2d_rfu * acc_rfu, pose->mutable_linear_acceleration());

  auto* unc = msg.mutable_uncertainty();
  WritePoint({sample.position_error_bound_m, sample.position_error_bound_m,
              sample.position_error_bound_m},
             unc->mutable_position_std_dev());
  return msg;
}

apollo::localization::OdomHealth EncodeOdomHealth(const OdomSample& sample,
                                                  int64_t now_ns) {
  apollo::localization::OdomHealth health;
  health.set_timestamp_sec(static_cast<double>(now_ns) * 1e-9);
  health.set_level(sample.health_level);
  health.set_motion_state(sample.motion_state);
  health.set_reason_mask(sample.health_reason_mask);
  const bool ok_or_fallback = sample.health_level == OdomHealth::OK ||
                              sample.health_level == OdomHealth::DEGRADED;
  health.set_longitudinal_valid(ok_or_fallback);
  health.set_lateral_valid(ok_or_fallback);
  health.set_yaw_valid(ok_or_fallback);
  health.set_effective_points(sample.effective_features);
  health.set_min_eig_trans(sample.longitudinal_eigenvalue);
  health.set_shadow_pos_residual_500ms(sample.shadow_residual_m);
  health.set_wheel_vx_residual(sample.wheel_residual_mps);
  health.set_nhc_vy_residual(sample.nhc_vy_residual);
  health.set_max_imu_gap_ms(sample.max_imu_gap_ms);
  health.set_process_time_ms(sample.last_scan_process_ms);
  health.set_dist_since_degraded_m(sample.dist_since_degraded_m);
  return health;
}

}  // namespace apollo::localization::local_odom
