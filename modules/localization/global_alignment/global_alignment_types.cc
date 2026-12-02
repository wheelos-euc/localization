// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#include "modules/localization/global_alignment/global_alignment_types.h"

#include <cmath>

#include "modules/common/math/math_utils.h"

namespace apollo::localization::global_alignment {
namespace {

bool IsRigid(const Eigen::Isometry3d& tf) {
  const Eigen::Matrix3d r = tf.linear();
  return tf.matrix().allFinite() &&
         (r.transpose() * r - Eigen::Matrix3d::Identity()).norm() < 1e-6 &&
         std::abs(r.determinant() - 1.0) < 1e-6;
}

void WritePose2d(const Se2Transform& t, local_odom::Pose2dTransform* out) {
  out->set_x(t.x);
  out->set_y(t.y);
  out->set_yaw(t.yaw);
}

void WritePose3d(const Eigen::Isometry3d& tf,
                 local_odom::Pose3dTransform* out) {
  out->set_x(tf.translation().x());
  out->set_y(tf.translation().y());
  out->set_z(tf.translation().z());
  const Eigen::Quaterniond q(tf.linear());
  out->set_qx(q.x());
  out->set_qy(q.y());
  out->set_qz(q.z());
  out->set_qw(q.w());
}

}  // namespace

double NormalizeYaw(double angle_rad) {
  return apollo::common::math::NormalizeAngle(angle_rad);
}

Se2Transform InvertSe2(const Se2Transform& t) {
  const double inv_yaw = NormalizeYaw(-t.yaw);
  const double c = std::cos(inv_yaw);
  const double s = std::sin(inv_yaw);
  return {-(c * t.x - s * t.y), -(s * t.x + c * t.y), inv_yaw};
}

Eigen::Vector2d ApplySe2(const Se2Transform& t, const Eigen::Vector2d& point) {
  const double c = std::cos(t.yaw);
  const double s = std::sin(t.yaw);
  return {c * point.x() - s * point.y() + t.x,
          s * point.x() + c * point.y() + t.y};
}

bool ComputeOdom2dGlobalPair(const local_odom::Odom2dState& odom_2d,
                             double global_x, double global_y,
                             double global_yaw,
                             Se2Transform* odom2d_from_global,
                             Se2Transform* global_from_odom2d) {
  if (odom2d_from_global == nullptr || global_from_odom2d == nullptr ||
      !std::isfinite(odom_2d.x) || !std::isfinite(odom_2d.y) ||
      !std::isfinite(odom_2d.heading) || !std::isfinite(global_x) ||
      !std::isfinite(global_y) || !std::isfinite(global_yaw)) {
    return false;
  }
  const double dyaw_g_o = NormalizeYaw(global_yaw - odom_2d.heading);
  const double c = std::cos(dyaw_g_o);
  const double s = std::sin(dyaw_g_o);
  global_from_odom2d->x = global_x - (c * odom_2d.x - s * odom_2d.y);
  global_from_odom2d->y = global_y - (s * odom_2d.x + c * odom_2d.y);
  global_from_odom2d->yaw = dyaw_g_o;
  *odom2d_from_global = InvertSe2(*global_from_odom2d);
  return true;
}

bool ProjectGlobal3dToOdom2dPair(const Eigen::Isometry3d& odom3d_from_base,
                                 const local_odom::Odom2dState& odom_2d,
                                 const Eigen::Isometry3d& global_from_odom3d,
                                 Se2Transform* odom2d_from_global,
                                 Se2Transform* global_from_odom2d,
                                 Eigen::Isometry3d* global_from_base) {
  if (!IsRigid(odom3d_from_base) || !IsRigid(global_from_odom3d)) {
    return false;
  }
  const Eigen::Isometry3d g_from_b = global_from_odom3d * odom3d_from_base;
  const double horiz =
      std::hypot(g_from_b.linear()(0, 0), g_from_b.linear()(1, 0));
  if (horiz < 1e-6) {
    return false;
  }
  const double global_yaw =
      std::atan2(g_from_b.linear()(1, 0), g_from_b.linear()(0, 0));
  if (!ComputeOdom2dGlobalPair(odom_2d, g_from_b.translation().x(),
                               g_from_b.translation().y(), global_yaw,
                               odom2d_from_global, global_from_odom2d)) {
    return false;
  }
  if (global_from_base != nullptr) {
    *global_from_base = g_from_b;
  }
  return true;
}

local_odom::GlobalAlignment EncodeGlobalAlignmentProto(
    const GlobalAlignmentEstimate& estimate, int64_t publish_time_unix_ns) {
  local_odom::GlobalAlignment msg;
  msg.set_measurement_time_unix_ns(estimate.measurement_time_unix_ns);
  msg.set_publish_time_unix_ns(publish_time_unix_ns);
  msg.set_odom_session(estimate.odom_session);
  msg.set_odom_generation(estimate.odom_generation);
  msg.set_global_frame(estimate.global_frame);
  msg.set_odom_frame(estimate.odom_frame);
  msg.set_source_type(estimate.source_type);
  WritePose2d(estimate.odom2d_from_global, msg.mutable_odom2d_from_global());
  WritePose2d(estimate.global_from_odom2d, msg.mutable_global_from_odom2d());
  if (estimate.global_from_odom3d.has_value()) {
    WritePose3d(*estimate.global_from_odom3d, msg.mutable_global_from_odom3d());
  }
  if (estimate.global_from_base.has_value()) {
    WritePose3d(*estimate.global_from_base, msg.mutable_global_from_base());
  }
  msg.set_valid_radius_m(estimate.valid_radius_m);
  msg.set_confidence(estimate.confidence);
  msg.set_valid(estimate.valid);
  msg.set_jumped(estimate.jumped);
  msg.set_outlier_rejected(estimate.outlier_rejected);
  msg.set_diagnostic_only(estimate.diagnostic_only);
  if (!estimate.reason.empty()) msg.set_reason(estimate.reason);
  if (!estimate.source_detail.empty()) {
    msg.set_source_detail(estimate.source_detail);
  }
  if (estimate.has_posterior_cov) {
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        msg.add_global_from_odom2d_cov(estimate.posterior_cov(r, c));
      }
    }
  }
  return msg;
}

}  // namespace apollo::localization::global_alignment
