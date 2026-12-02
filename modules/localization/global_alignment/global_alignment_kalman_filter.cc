// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#include "modules/localization/global_alignment/global_alignment_kalman_filter.h"

#include <algorithm>
#include <cmath>
#include <string>

#include <Eigen/Cholesky>

namespace apollo::localization::global_alignment {
namespace {

constexpr double kPi = 3.14159265358979323846;

bool IsSpd2(const Eigen::Matrix2d& m) {
  return m.allFinite() && m.isApprox(m.transpose(), 1e-9) && m(0, 0) > 0.0 &&
         m(1, 1) > 0.0 && (m.determinant() > 1e-12);
}

}  // namespace

bool GlobalAlignmentKalmanFilter::Init(
    const local_odom::KalmanFusionConfig& config, std::string* error) {
  config_ = config;
  Reset();
  if (!std::isfinite(config_.process_drift_xy_per_m()) ||
      config_.process_drift_xy_per_m() < 0.0 ||
      !std::isfinite(config_.process_drift_yaw_per_m()) ||
      config_.process_drift_yaw_per_m() < 0.0 ||
      !std::isfinite(config_.process_drift_yaw_per_rad()) ||
      config_.process_drift_yaw_per_rad() < 0.0 ||
      !std::isfinite(config_.random_walk_xy_m_per_sqrt_m()) ||
      config_.random_walk_xy_m_per_sqrt_m() < 0.0 ||
      !std::isfinite(config_.random_walk_yaw_rad_per_sqrt_m()) ||
      config_.random_walk_yaw_rad_per_sqrt_m() < 0.0 ||
      !std::isfinite(config_.min_process_noise_xy_m()) ||
      config_.min_process_noise_xy_m() < 0.0 ||
      !std::isfinite(config_.chi2_gate_2dof()) ||
      config_.chi2_gate_2dof() <= 0.0 ||
      !std::isfinite(config_.chi2_gate_3dof()) ||
      config_.chi2_gate_3dof() <= 0.0 ||
      !std::isfinite(config_.reanchor_min_duration_s()) ||
      config_.reanchor_min_duration_s() < 0.0 ||
      !std::isfinite(config_.reanchor_min_distance_m()) ||
      config_.reanchor_min_distance_m() < 0.0 ||
      !std::isfinite(config_.reanchor_odom_consistency_m()) ||
      config_.reanchor_odom_consistency_m() <= 0.0 ||
      !std::isfinite(config_.max_coasting_distance_m()) ||
      config_.max_coasting_distance_m() <= 0.0) {
    if (error != nullptr) *error = "invalid KalmanFusionConfig";
    return false;
  }
  if (error != nullptr) error->clear();
  return true;
}

void GlobalAlignmentKalmanFilter::Reset() {
  initialized_ = false;
  yaw_initialized_ = false;
  odom_session_.clear();
  odom_generation_ = 0;
  active_global_frame_.clear();
  x_.setZero();
  P_.setIdentity();
  anchor_odom_ = local_odom::Odom2dState{};
  anchor_time_ns_ = 0;
  max_time_ns_ = 0;
  last_accept_time_ns_ = 0;
  time_since_last_accept_sec_ = 0.0;
  dist_since_last_accept_m_ = 0.0;
  last_nis_ = 0.0;
  jump_count_ = 0;
  init_anchor_gx_ = 0.0;
  init_anchor_gy_ = 0.0;
  init_anchor_ox_ = 0.0;
  init_anchor_oy_ = 0.0;
  reanchor_candidates_.clear();
}

Se2Transform GlobalAlignmentKalmanFilter::origin_global_from_odom2d() const {
  if (!initialized_) return {};
  const double c = std::cos(x_(2));
  const double s = std::sin(x_(2));
  return {x_(0) - (c * anchor_odom_.x - s * anchor_odom_.y),
          x_(1) - (s * anchor_odom_.x + c * anchor_odom_.y), x_(2)};
}

apollo::localization::GlobalAlignmentHealth::State
GlobalAlignmentKalmanFilter::health_state() const {
  if (!initialized_) return GlobalAlignmentHealth::UNINITIALIZED;
  if (!yaw_initialized_) return GlobalAlignmentHealth::CONVERGING;
  if (dist_since_last_accept_m_ > config_.max_coasting_distance_m()) {
    return GlobalAlignmentHealth::LOST;
  }
  if (time_since_last_accept_sec_ > 1.0 && dist_since_last_accept_m_ > 0.5) {
    return GlobalAlignmentHealth::COASTING;
  }
  return GlobalAlignmentHealth::TRACKING;
}

void GlobalAlignmentKalmanFilter::InitializeState(
    const GlobalAlignmentEstimate& obs) {
  odom_session_ = obs.odom_session;
  odom_generation_ = obs.odom_generation;
  active_global_frame_ = obs.global_frame;

  const auto& o2d = obs.odom_2d_anchor;
  const Eigen::Matrix2d r_xy = IsSpd2(obs.observation_cov_xy)
                                   ? obs.observation_cov_xy
                                   : Eigen::Matrix2d::Identity();

  x_(0) = obs.global_base_x;
  x_(1) = obs.global_base_y;
  x_(2) = obs.has_yaw_observation
              ? NormalizeYaw(obs.global_base_yaw - o2d.heading)
              : 0.0;

  P_.setZero();
  P_.topLeftCorner<2, 2>() = r_xy;
  P_(2, 2) = obs.has_yaw_observation
                 ? std::max(1e-6, obs.observation_yaw_var_rad2)
                 : (kPi * kPi);
  if (obs.has_antenna_position) {
    const double yaw = x_(2) + o2d.heading;
    const Eigen::Rotation2Dd rotation(yaw);
    const Eigen::Vector2d lever = rotation * obs.antenna_lever;
    x_.head<2>() = obs.global_antenna - lever;
    const Eigen::Vector2d derivative(-lever.y(), lever.x());
    P_.topLeftCorner<2, 2>() += P_(2, 2) * derivative * derivative.transpose();
    P_.block<2, 1>(0, 2) = -P_(2, 2) * derivative;
    P_.block<1, 2>(2, 0) = P_.block<2, 1>(0, 2).transpose();
  }

  anchor_odom_ = o2d;
  anchor_time_ns_ = obs.measurement_time_unix_ns;
  max_time_ns_ = obs.measurement_time_unix_ns;
  last_accept_time_ns_ = obs.measurement_time_unix_ns;
  time_since_last_accept_sec_ = 0.0;
  dist_since_last_accept_m_ = 0.0;
  last_nis_ = 0.0;
  yaw_initialized_ = obs.has_yaw_observation;
  const Eigen::Vector2d odom_antenna =
      Eigen::Vector2d(o2d.x, o2d.y) +
      Eigen::Rotation2Dd(o2d.heading) * obs.antenna_lever;
  init_anchor_gx_ = obs.has_antenna_position ? obs.global_antenna.x() : x_(0);
  init_anchor_gy_ = obs.has_antenna_position ? obs.global_antenna.y() : x_(1);
  init_anchor_ox_ = obs.has_antenna_position ? odom_antenna.x() : o2d.x;
  init_anchor_oy_ = obs.has_antenna_position ? odom_antenna.y() : o2d.y;
  reanchor_candidates_.clear();
  initialized_ = true;
}

void GlobalAlignmentKalmanFilter::PredictPivot(
    const local_odom::Odom2dState& target_odom, int64_t target_time_ns,
    bool add_process_noise, bool stationary) {
  const double dx = target_odom.x - anchor_odom_.x;
  const double dy = target_odom.y - anchor_odom_.y;
  const double dtheta =
      std::abs(NormalizeYaw(target_odom.heading - anchor_odom_.heading));
  const double ds = std::hypot(dx, dy);

  const double c = std::cos(x_(2));
  const double s = std::sin(x_(2));
  x_(0) += c * dx - s * dy;
  x_(1) += s * dx + c * dy;

  Eigen::Matrix3d F = Eigen::Matrix3d::Identity();
  F(0, 2) = -s * dx - c * dy;
  F(1, 2) = c * dx - s * dy;
  P_ = F * P_ * F.transpose();

  if (add_process_noise && !stationary && target_time_ns > max_time_ns_ &&
      (ds > 1e-6 || dtheta > 1e-6)) {
    const double s_xy = std::max(config_.min_process_noise_xy_m(),
                                 config_.process_drift_xy_per_m() * ds);
    const double rw_xy = config_.random_walk_xy_m_per_sqrt_m();
    const double var_xy = s_xy * s_xy + rw_xy * rw_xy * ds;

    const double s_yaw = config_.process_drift_yaw_per_m() * ds +
                         config_.process_drift_yaw_per_rad() * dtheta;
    const double rw_yaw = config_.random_walk_yaw_rad_per_sqrt_m();
    const double var_yaw = s_yaw * s_yaw + rw_yaw * rw_yaw * ds;

    P_(0, 0) += var_xy;
    P_(1, 1) += var_xy;
    P_(2, 2) += var_yaw;
    dist_since_last_accept_m_ += ds;
  }

  P_ = 0.5 * (P_ + P_.transpose());
  anchor_odom_ = target_odom;
  anchor_time_ns_ = target_time_ns;
  if (target_time_ns > max_time_ns_) {
    max_time_ns_ = target_time_ns;
  }
  if (last_accept_time_ns_ > 0 && target_time_ns >= last_accept_time_ns_) {
    time_since_last_accept_sec_ =
        static_cast<double>(target_time_ns - last_accept_time_ns_) * 1e-9;
  }
}

void GlobalAlignmentKalmanFilter::FillEstimate(
    const GlobalAlignmentEstimate& template_obs, bool jumped,
    bool outlier_rejected, const std::string& reason,
    GlobalAlignmentEstimate* out) const {
  *out = template_obs;
  out->global_from_odom2d = origin_global_from_odom2d();
  out->odom2d_from_global = InvertSe2(out->global_from_odom2d);
  out->posterior_cov = P_;
  out->has_posterior_cov = true;
  out->jumped = jumped;
  out->outlier_rejected = outlier_rejected;
  out->reason = reason;
  out->last_nis = last_nis_;
  out->yaw_initialized = yaw_initialized_;
  out->jump_count = jump_count_;
  out->time_since_last_accept_sec = time_since_last_accept_sec_;
  out->dist_since_last_accept_m = dist_since_last_accept_m_;
  const double sigma_xy = std::sqrt(std::max(0.0, P_(0, 0) + P_(1, 1)));
  out->confidence = std::clamp(1.0 / (1.0 + sigma_xy), 0.1, 0.99);
}

bool GlobalAlignmentKalmanFilter::Update(const GlobalAlignmentEstimate& obs,
                                         bool force_reanchor,
                                         GlobalAlignmentEstimate* fused_out) {
  if (fused_out == nullptr || !obs.valid || obs.odom_session.empty() ||
      obs.odom_generation == 0 || !std::isfinite(obs.global_base_x) ||
      !std::isfinite(obs.global_base_y) ||
      (obs.has_antenna_position &&
       (!obs.global_antenna.allFinite() || !obs.antenna_lever.allFinite())) ||
      !IsSpd2(obs.observation_cov_xy) ||
      (obs.has_yaw_observation &&
       (!std::isfinite(obs.global_base_yaw) ||
        !std::isfinite(obs.observation_yaw_var_rad2) ||
        obs.observation_yaw_var_rad2 <= 0.0))) {
    return false;
  }

  if (initialized_ && (obs.odom_session != odom_session_ ||
                       obs.odom_generation != odom_generation_ ||
                       (!config_.allow_cross_frame_fusion() &&
                        obs.global_frame != active_global_frame_))) {
    if (obs.odom_session != odom_session_ ||
        obs.odom_generation != odom_generation_ || force_reanchor) {
      Reset();
    } else {
      return false;
    }
  }

  if (!initialized_) {
    InitializeState(obs);
    if (force_reanchor) ++jump_count_;
    FillEstimate(obs, force_reanchor, false,
                 force_reanchor ? "kalman_frame_switched"
                                : (yaw_initialized_ ? "kalman_initialized"
                                                    : "kalman_converging"),
                 fused_out);
    return true;
  }

  const bool delayed_obs = obs.measurement_time_unix_ns < max_time_ns_;
  const local_odom::Odom2dState latest_pivot_odom = anchor_odom_;
  const int64_t latest_pivot_time = anchor_time_ns_;

  // 1. Shift ego pivot to obs measurement anchor (adding Q only when moving
  // forward in time and not stationary).
  PredictPivot(obs.odom_2d_anchor, obs.measurement_time_unix_ns, !delayed_obs,
               obs.stationary);

  // Stationary guard: when TRACKING is established and vehicle is stationary,
  // skip repeated position-only GNSS updates so multipath cannot crush P.
  if (config_.skip_stationary_pos_only_when_tracking() && obs.stationary &&
      yaw_initialized_ && !obs.has_yaw_observation) {
    if (delayed_obs) {
      PredictPivot(latest_pivot_odom, latest_pivot_time, false, true);
    }
    FillEstimate(obs, false, false, "kalman_stationary_held", fused_out);
    return true;
  }

  // Bootstrap yaw geometrically if started position-only.
  if (!yaw_initialized_) {
    if (!obs.has_yaw_observation) {
      const Eigen::Vector2d odom_antenna =
          Eigen::Vector2d(obs.odom_2d_anchor.x, obs.odom_2d_anchor.y) +
          Eigen::Rotation2Dd(obs.odom_2d_anchor.heading) * obs.antenna_lever;
      const double dgx = (obs.has_antenna_position ? obs.global_antenna.x()
                                                   : obs.global_base_x) -
                         init_anchor_gx_;
      const double dgy = (obs.has_antenna_position ? obs.global_antenna.y()
                                                   : obs.global_base_y) -
                         init_anchor_gy_;
      const double dox =
          (obs.has_antenna_position ? odom_antenna.x() : obs.odom_2d_anchor.x) -
          init_anchor_ox_;
      const double doy =
          (obs.has_antenna_position ? odom_antenna.y() : obs.odom_2d_anchor.y) -
          init_anchor_oy_;
      const double g_dist = std::hypot(dgx, dgy);
      const double o_dist = std::hypot(dox, doy);
      if (g_dist >= 1.0 && o_dist >= 1.0) {
        const double psi =
            NormalizeYaw(std::atan2(dgy, dgx) - std::atan2(doy, dox));
        x_(0) = obs.global_base_x;
        x_(1) = obs.global_base_y;
        x_(2) = psi;
        const Eigen::Matrix2d r_xy = IsSpd2(obs.observation_cov_xy)
                                         ? obs.observation_cov_xy
                                         : Eigen::Matrix2d::Identity();
        const double sigma_pos = std::sqrt(std::max(1e-4, r_xy.trace()));
        const double yaw_std = std::min(kPi / 4.0, 2.0 * sigma_pos / o_dist);
        P_.setZero();
        P_.topLeftCorner<2, 2>() = r_xy;
        P_(2, 2) = yaw_std * yaw_std;
        if (obs.has_antenna_position) {
          const Eigen::Vector2d lever =
              Eigen::Rotation2Dd(psi + obs.odom_2d_anchor.heading) *
              obs.antenna_lever;
          x_.head<2>() = obs.global_antenna - lever;
          const Eigen::Vector2d derivative(-lever.y(), lever.x());
          P_.topLeftCorner<2, 2>() +=
              P_(2, 2) * derivative * derivative.transpose();
          P_.block<2, 1>(0, 2) = -P_(2, 2) * derivative;
          P_.block<1, 2>(2, 0) = P_.block<2, 1>(0, 2).transpose();
        }
        yaw_initialized_ = true;
        last_accept_time_ns_ =
            std::max(last_accept_time_ns_, obs.measurement_time_unix_ns);
        time_since_last_accept_sec_ = 0.0;
        dist_since_last_accept_m_ = 0.0;
        if (delayed_obs) {
          PredictPivot(latest_pivot_odom, latest_pivot_time, false,
                       obs.stationary);
        }
        FillEstimate(obs, false, false, "kalman_chord_yaw_initialized",
                     fused_out);
        return true;
      }
    }
  }

  // 2. Linear measurement update at current ego pivot (H = [I_2|0] or I_3).
  const bool update_yaw = obs.has_yaw_observation;
  const int dim = update_yaw ? 3 : 2;
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(dim, 3);
  Eigen::VectorXd r = Eigen::VectorXd::Zero(dim);
  Eigen::MatrixXd R = Eigen::MatrixXd::Zero(dim, dim);

  H(0, 0) = 1.0;
  H(1, 1) = 1.0;
  r(0) = obs.global_base_x - x_(0);
  r(1) = obs.global_base_y - x_(1);
  if (obs.has_antenna_position) {
    const double yaw = x_(2) + obs.odom_2d_anchor.heading;
    const Eigen::Vector2d lever = Eigen::Rotation2Dd(yaw) * obs.antenna_lever;
    r.head<2>() = obs.global_antenna - x_.head<2>() - lever;
    H(0, 2) = -lever.y();
    H(1, 2) = lever.x();
  }

  const Eigen::Matrix2d r_xy = IsSpd2(obs.observation_cov_xy)
                                   ? obs.observation_cov_xy
                                   : Eigen::Matrix2d::Identity();
  R.topLeftCorner<2, 2>() = r_xy;

  if (update_yaw) {
    H(2, 2) = 1.0;
    r(2) = NormalizeYaw(
        NormalizeYaw(obs.global_base_yaw - obs.odom_2d_anchor.heading) - x_(2));
    R(2, 2) = std::max(1e-6, obs.observation_yaw_var_rad2);
  }

  const Eigen::MatrixXd S = H * P_ * H.transpose() + R;
  Eigen::LLT<Eigen::MatrixXd> llt(S);
  if (llt.info() != Eigen::Success) {
    if (delayed_obs) {
      PredictPivot(latest_pivot_odom, latest_pivot_time, false, obs.stationary);
    }
    return false;
  }
  const double nis = r.dot(llt.solve(r));
  last_nis_ = std::isfinite(nis) ? nis : 1e9;
  const double gate =
      update_yaw ? config_.chi2_gate_3dof() : config_.chi2_gate_2dof();

  if (!std::isfinite(nis) || nis > gate) {
    if (obs.high_confidence_reanchor && !obs.stationary) {
      ReanchorCandidate cand{obs.measurement_time_unix_ns,
                             obs.global_base_x,
                             obs.global_base_y,
                             obs.global_base_yaw,
                             obs.has_yaw_observation,
                             obs.odom_2d_anchor};
      if (!reanchor_candidates_.empty()) {
        const auto& prev = reanchor_candidates_.back();
        const double dg = std::hypot(cand.gx - prev.gx, cand.gy - prev.gy);
        const double do2 = std::hypot(cand.odom_2d.x - prev.odom_2d.x,
                                      cand.odom_2d.y - prev.odom_2d.y);
        if (cand.time_ns <= prev.time_ns ||
            std::abs(dg - do2) > config_.reanchor_odom_consistency_m()) {
          reanchor_candidates_.clear();
        }
      }
      reanchor_candidates_.push_back(cand);
      while (reanchor_candidates_.size() > 64) {
        reanchor_candidates_.pop_front();
      }
      if (reanchor_candidates_.size() >= 2) {
        const auto& first = reanchor_candidates_.front();
        const double span_s =
            static_cast<double>(cand.time_ns - first.time_ns) * 1e-9;
        const double span_dist = std::hypot(cand.odom_2d.x - first.odom_2d.x,
                                            cand.odom_2d.y - first.odom_2d.y);
        const double span_g_dist =
            std::hypot(cand.gx - first.gx, cand.gy - first.gy);
        if (span_s >= config_.reanchor_min_duration_s() &&
            span_dist >= config_.reanchor_min_distance_m() &&
            std::abs(span_g_dist - span_dist) <=
                config_.reanchor_odom_consistency_m()) {
          InitializeState(obs);
          ++jump_count_;
          if (delayed_obs) {
            PredictPivot(latest_pivot_odom, latest_pivot_time, false,
                         obs.stationary);
          }
          FillEstimate(obs, true, false, "kalman_reanchored", fused_out);
          return true;
        }
      }
    } else if (!obs.high_confidence_reanchor) {
      reanchor_candidates_.clear();
    }

    if (delayed_obs) {
      PredictPivot(latest_pivot_odom, latest_pivot_time, false, obs.stationary);
    }
    FillEstimate(obs, false, true, "kalman_outlier_rejected", fused_out);
    return true;
  }

  reanchor_candidates_.clear();

  // 3. Joseph-form Kalman update.
  const Eigen::MatrixXd K = llt.solve(H * P_).transpose();
  const Eigen::Vector3d dx = K * r;
  if (!dx.allFinite()) {
    if (delayed_obs) {
      PredictPivot(latest_pivot_odom, latest_pivot_time, false, obs.stationary);
    }
    return false;
  }
  x_ += dx;
  x_(2) = NormalizeYaw(x_(2));

  const Eigen::Matrix3d I_KH = Eigen::Matrix3d::Identity() - K * H;
  Eigen::Matrix3d P_next = I_KH * P_ * I_KH.transpose() + K * R * K.transpose();
  P_next = 0.5 * (P_next + P_next.transpose());
  if (!P_next.allFinite()) {
    if (delayed_obs) {
      PredictPivot(latest_pivot_odom, latest_pivot_time, false, obs.stationary);
    }
    return false;
  }
  P_ = P_next;
  if (update_yaw) yaw_initialized_ = true;
  last_accept_time_ns_ =
      std::max(last_accept_time_ns_, obs.measurement_time_unix_ns);
  time_since_last_accept_sec_ = 0.0;
  dist_since_last_accept_m_ = 0.0;

  if (delayed_obs) {
    PredictPivot(latest_pivot_odom, latest_pivot_time, false, obs.stationary);
  }
  FillEstimate(obs, force_reanchor, false,
               yaw_initialized_ ? "kalman_fused" : "kalman_converging",
               fused_out);
  return true;
}

bool GlobalAlignmentKalmanFilter::PredictEstimate(
    const local_odom::OdomSample& latest_odom, GlobalAlignmentEstimate* out) {
  if (out == nullptr || !initialized_ ||
      latest_odom.producer_session != odom_session_ ||
      latest_odom.generation != odom_generation_) {
    return false;
  }
  if (latest_odom.measurement_time_unix_ns > max_time_ns_) {
    PredictPivot(latest_odom.odom_2d, latest_odom.measurement_time_unix_ns,
                 true, latest_odom.stationary || latest_odom.zupt_locked);
  }
  GlobalAlignmentEstimate tmpl;
  tmpl.measurement_time_unix_ns = anchor_time_ns_;
  tmpl.odom_session = odom_session_;
  tmpl.odom_generation = odom_generation_;
  tmpl.global_frame = active_global_frame_;
  tmpl.valid = true;
  FillEstimate(tmpl, false, false,
               health_state() == GlobalAlignmentHealth::LOST
                   ? "kalman_lost"
                   : "kalman_coasting",
               out);
  return true;
}

}  // namespace apollo::localization::global_alignment
