// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#pragma once

#include <cstdint>
#include <deque>
#include <string>

#include <Eigen/Dense>

#include "modules/localization/proto/localization_config.pb.h"
#include "modules/localization/proto/localization_health.pb.h"

#include "modules/localization/global_alignment/global_alignment_types.h"

namespace apollo::localization::global_alignment {

// Read-only Local-Pivot (ego-anchored) 3-DOF SE(2) Kalman Filter fusing RTK,
// Scan2Map, and SDMapMatch observations into T_global_from_odom2d /
// T_odom2d_from_global.
//
// State vector x_ = [t_gx, t_gy, psi]^T represents the current ego anchor's
// global coordinates (t_gx, t_gy) and odom_2d->global yaw (psi) at
// anchor_odom_. Measurement Jacobians are pure identity ([I_2|0] or I_3),
// eliminating multi-km lever-arm rotation blowup.
class GlobalAlignmentKalmanFilter {
 public:
  GlobalAlignmentKalmanFilter() = default;

  bool Init(const local_odom::KalmanFusionConfig& config, std::string* error);

  void Reset();

  bool Update(const GlobalAlignmentEstimate& obs, bool force_reanchor,
              GlobalAlignmentEstimate* fused_out);

  bool PredictEstimate(const local_odom::OdomSample& latest_odom,
                       GlobalAlignmentEstimate* out);

  apollo::localization::GlobalAlignmentHealth::State health_state() const;
  bool initialized() const { return initialized_; }
  bool yaw_initialized() const { return yaw_initialized_; }
  const std::string& active_global_frame() const {
    return active_global_frame_;
  }
  Eigen::Vector3d pivot_state_xy_yaw() const { return x_; }
  Se2Transform origin_global_from_odom2d() const;
  Eigen::Matrix3d covariance() const { return P_; }
  double last_nis() const { return last_nis_; }
  uint32_t jump_count() const { return jump_count_; }
  double dist_since_last_accept_m() const { return dist_since_last_accept_m_; }
  double time_since_last_accept_sec() const {
    return time_since_last_accept_sec_;
  }

 private:
  struct ReanchorCandidate {
    int64_t time_ns = 0;
    double gx = 0.0;
    double gy = 0.0;
    double gyaw = 0.0;
    bool has_yaw = false;
    local_odom::Odom2dState odom_2d;
  };

  void InitializeState(const GlobalAlignmentEstimate& obs);
  void PredictPivot(const local_odom::Odom2dState& target_odom,
                    int64_t target_time_ns, bool add_process_noise,
                    bool stationary);
  void FillEstimate(const GlobalAlignmentEstimate& template_obs, bool jumped,
                    bool outlier_rejected, const std::string& reason,
                    GlobalAlignmentEstimate* out) const;

  local_odom::KalmanFusionConfig config_;
  bool initialized_ = false;
  bool yaw_initialized_ = false;
  std::string odom_session_;
  uint64_t odom_generation_ = 0;
  std::string active_global_frame_;

  // Local-Pivot state x_ = [t_gx, t_gy, psi]^T at anchor_odom_.
  Eigen::Vector3d x_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d P_ = Eigen::Matrix3d::Identity();

  local_odom::Odom2dState anchor_odom_;
  int64_t anchor_time_ns_ = 0;
  int64_t max_time_ns_ = 0;

  int64_t last_accept_time_ns_ = 0;
  double time_since_last_accept_sec_ = 0.0;
  double dist_since_last_accept_m_ = 0.0;
  double last_nis_ = 0.0;
  uint32_t jump_count_ = 0;

  double init_anchor_gx_ = 0.0;
  double init_anchor_gy_ = 0.0;
  double init_anchor_ox_ = 0.0;
  double init_anchor_oy_ = 0.0;

  std::deque<ReanchorCandidate> reanchor_candidates_;
};

}  // namespace apollo::localization::global_alignment
