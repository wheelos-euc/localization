// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include <Eigen/Geometry>

#include "modules/localization/proto/local_odometry.pb.h"
#include "modules/localization/proto/localization_health.pb.h"

#include "modules/localization/odom/sliding_window_odom_buffer.h"

namespace apollo::localization::global_alignment {

struct Se2Transform {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

struct GlobalAlignmentEstimate {
  int64_t measurement_time_unix_ns = 0;
  std::string odom_session;
  uint64_t odom_generation = 0;
  std::string global_frame;
  std::string odom_frame = "odom_2d";
  local_odom::GlobalAlignmentSourceType source_type =
      local_odom::GLOBAL_ALIGNMENT_NONE;
  Se2Transform odom2d_from_global;
  Se2Transform global_from_odom2d;
  std::optional<Eigen::Isometry3d> global_from_odom3d;
  std::optional<Eigen::Isometry3d> global_from_base;
  double valid_radius_m = 100.0;
  double confidence = 0.0;
  bool valid = false;
  bool jumped = false;
  bool outlier_rejected = false;
  bool diagnostic_only = true;
  std::string reason;
  std::string source_detail;

  // Source observation fields consumed by GlobalAlignmentKalmanFilter.
  local_odom::Odom2dState odom_2d_anchor;
  double global_base_x = 0.0;
  double global_base_y = 0.0;
  double global_base_yaw = 0.0;
  bool has_antenna_position = false;
  Eigen::Vector2d global_antenna = Eigen::Vector2d::Zero();
  // Horizontal antenna lever in a yaw-aligned local body frame.
  Eigen::Vector2d antenna_lever = Eigen::Vector2d::Zero();
  bool has_yaw_observation = false;
  bool high_confidence_reanchor = false;
  bool stationary = false;
  Eigen::Matrix2d observation_cov_xy = Eigen::Matrix2d::Identity();
  double observation_yaw_var_rad2 = 1.0;

  bool has_posterior_cov = false;
  Eigen::Matrix3d posterior_cov = Eigen::Matrix3d::Identity();

  // Local-Pivot KF diagnostics (mapped to GlobalAlignmentHealth).
  local_odom::GlobalAlignmentSourceType filter_source =
      local_odom::GLOBAL_ALIGNMENT_NONE;
  double last_nis = 0.0;
  bool yaw_initialized = false;
  uint32_t jump_count = 0;
  double time_since_last_accept_sec = 0.0;
  double dist_since_last_accept_m = 0.0;
  bool sdmap_corridor_consistent = true;
};

// Pure-interface read-only bypass source. Implementations query ODOM history
// and never mutate, reset, or feed back into FAST-LIO2 or
// SlidingWindowOdomBuffer.
class GlobalAlignmentSource {
 public:
  virtual ~GlobalAlignmentSource() = default;
  virtual local_odom::GlobalAlignmentSourceType source_type() const = 0;
  virtual std::string name() const = 0;
  virtual bool enabled() const = 0;
  virtual void Reset() = 0;
};

double NormalizeYaw(double angle_rad);
Se2Transform InvertSe2(const Se2Transform& t);
Eigen::Vector2d ApplySe2(const Se2Transform& t, const Eigen::Vector2d& point);

// Computes both T_odom2d_from_global (maps global -> odom2d) and
// T_global_from_odom2d (maps odom2d -> global) that align (global_x, global_y,
// global_yaw) with (odom_2d.x, odom_2d.y, odom_2d.heading) at the same instant.
bool ComputeOdom2dGlobalPair(const local_odom::Odom2dState& odom_2d,
                             double global_x, double global_y,
                             double global_yaw,
                             Se2Transform* odom2d_from_global,
                             Se2Transform* global_from_odom2d);

// Projects a 6-DoF global_from_odom3d alignment at an anchor ODOM sample onto
// the local tangent-plane ODOM2D pair.
bool ProjectGlobal3dToOdom2dPair(const Eigen::Isometry3d& odom3d_from_base,
                                 const local_odom::Odom2dState& odom_2d,
                                 const Eigen::Isometry3d& global_from_odom3d,
                                 Se2Transform* odom2d_from_global,
                                 Se2Transform* global_from_odom2d,
                                 Eigen::Isometry3d* global_from_base);

local_odom::GlobalAlignment EncodeGlobalAlignmentProto(
    const GlobalAlignmentEstimate& estimate, int64_t publish_time_unix_ns);

}  // namespace apollo::localization::global_alignment
