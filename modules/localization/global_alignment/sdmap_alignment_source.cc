// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#include "modules/localization/global_alignment/sdmap_alignment_source.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace apollo::localization::global_alignment {
namespace {

constexpr double kPi = 3.14159265358979323846;

int64_t SecToNs(double sec) {
  return static_cast<int64_t>(std::llround(sec * 1e9));
}

double PointToSegment(double px, double py, const SdMapRoadSegment& seg,
                      double* qx_out, double* qy_out) {
  const double dx = seg.x2 - seg.x1;
  const double dy = seg.y2 - seg.y1;
  const double len2 = dx * dx + dy * dy;
  if (len2 < 1e-6) {
    *qx_out = seg.x1;
    *qy_out = seg.y1;
    return std::hypot(px - seg.x1, py - seg.y1);
  }
  const double t =
      std::clamp(((px - seg.x1) * dx + (py - seg.y1) * dy) / len2, 0.0, 1.0);
  *qx_out = seg.x1 + t * dx;
  *qy_out = seg.y1 + t * dy;
  return std::hypot(px - *qx_out, py - *qy_out);
}

}  // namespace

bool SdMapAlignmentSource::Init(const local_odom::SdMapMatchConfig& config,
                                const std::string& odom_frame,
                                bool diagnostic_only, std::string* error) {
  config_ = config;
  odom_frame_ = odom_frame;
  diagnostic_only_ = diagnostic_only;
  road_segments_.clear();
  for (const auto& seg : config.road_segments()) {
    road_segments_.push_back({seg.id(), seg.x1(), seg.y1(), seg.x2(), seg.y2(),
                              seg.bidirectional()});
  }
  Reset();
  if (!config_.enabled()) {
    if (error != nullptr) error->clear();
    return true;
  }
  if (config_.global_frame().empty() || config_.gnss_min_satellites() < 1 ||
      !std::isfinite(config_.gnss_max_horizontal_std_m()) ||
      config_.gnss_max_horizontal_std_m() <= 0.0 ||
      !std::isfinite(config_.max_snap_distance_m()) ||
      config_.max_snap_distance_m() <= 0.0 ||
      !std::isfinite(config_.trajectory_window_m()) ||
      config_.trajectory_window_m() <= 0.0 ||
      !std::isfinite(config_.search_radius_m()) ||
      config_.search_radius_m() <= 0.0 ||
      !std::isfinite(config_.road_half_width_m()) ||
      config_.road_half_width_m() <= 0.0 ||
      !std::isfinite(config_.map_uncertainty_m()) ||
      config_.map_uncertainty_m() < 0.0 ||
      !std::isfinite(config_.ambiguity_margin_m()) ||
      config_.ambiguity_margin_m() < 0.0 ||
      !std::isfinite(config_.max_corridor_offset_m()) ||
      config_.max_corridor_offset_m() <= 0.0 ||
      !std::isfinite(config_.heading_weight()) ||
      config_.heading_weight() < 0.0 ||
      !std::isfinite(config_.continuity_bonus_m()) ||
      config_.continuity_bonus_m() < 0.0 ||
      !std::isfinite(config_.min_course_distance_m()) ||
      config_.min_course_distance_m() <= 0.0 ||
      !std::isfinite(config_.valid_radius_m()) ||
      config_.valid_radius_m() <= 0.0) {
    if (error != nullptr) *error = "invalid SDMap match configuration";
    return false;
  }
  return projector_.Init(config_.utm_zone(), config_.northern_hemisphere(),
                         config_.origin_easting_m(),
                         config_.origin_northing_m(), error);
}

void SdMapAlignmentSource::SetRoadSegments(
    std::vector<SdMapRoadSegment> segments) {
  road_segments_ = std::move(segments);
  last_matched_segment_id_ = 0;
}

void SdMapAlignmentSource::Reset() {
  has_yaw_offset_ = false;
  yaw_global_from_odom_ = 0.0;
  active_session_.clear();
  active_generation_ = 0;
  last_matched_segment_id_ = 0;
  has_last_gnss_ = false;
  last_gnss_time_ns_ = 0;
  has_prev_course_ = false;
}

GlobalAlignmentEstimate SdMapAlignmentSource::UpdateGnss(
    const apollo::drivers::gnss::GnssBestPose& gnss,
    const local_odom::SlidingWindowOdomBuffer& odom_buffer) {
  const int64_t t_ns =
      (gnss.has_measurement_time() && std::isfinite(gnss.measurement_time()) &&
       gnss.measurement_time() > 0.0)
          ? SecToNs(gnss.measurement_time())
          : 0;
  return Update(t_ns, odom_buffer, nullptr, &gnss, nullptr);
}

GlobalAlignmentEstimate SdMapAlignmentSource::Update(
    int64_t ref_time_ns, const local_odom::SlidingWindowOdomBuffer& odom_buffer,
    const GlobalAlignmentEstimate* kf_prior,
    const apollo::drivers::gnss::GnssBestPose* coarse_gnss,
    bool* corridor_consistent_out) {
  GlobalAlignmentEstimate out;
  out.source_type = local_odom::GLOBAL_ALIGNMENT_SDMAP_MATCH;
  out.global_frame = config_.global_frame();
  out.odom_frame = odom_frame_;
  out.valid_radius_m = config_.valid_radius_m();
  out.diagnostic_only = diagnostic_only_;
  if (corridor_consistent_out != nullptr) *corridor_consistent_out = true;

  if (!config_.enabled()) {
    out.reason = "sdmap_disabled";
    return out;
  }

  local_odom::OdomSample latest_odom;
  if (!odom_buffer.Latest(&latest_odom)) {
    out.reason = "waiting_for_odom";
    return out;
  }
  const int64_t query_ns =
      ref_time_ns > 0 ? ref_time_ns : latest_odom.measurement_time_unix_ns;
  out.measurement_time_unix_ns = query_ns;

  const auto odom_res = odom_buffer.QueryOdom3dPoseLatestEpoch(query_ns);
  if (odom_res.status != local_odom::RELATIVE_POSE_OK) {
    out.reason = "odom_query_failed:" + odom_res.detail;
    return out;
  }
  if (odom_res.producer_session != active_session_ ||
      odom_res.generation != active_generation_) {
    has_yaw_offset_ = false;
    has_prev_course_ = false;
    last_matched_segment_id_ = 0;
    active_session_ = odom_res.producer_session;
    active_generation_ = odom_res.generation;
  }
  out.odom_session = active_session_;
  out.odom_generation = active_generation_;
  const auto& o2d = odom_res.odom_2d;

  // Build search prior: prefer initialized KF prior; fallback to coarse GNSS.
  bool has_prior = false;
  bool has_prior_yaw = false;
  Se2Transform prior_se2;
  double gnss_horiz_std = 5.0;

  if (kf_prior != nullptr && kf_prior->valid && kf_prior->yaw_initialized &&
      kf_prior->odom_session == active_session_ &&
      kf_prior->odom_generation == active_generation_) {
    prior_se2 = kf_prior->global_from_odom2d;
    has_prior = true;
    has_prior_yaw = true;
  }

  if (coarse_gnss != nullptr && coarse_gnss->has_measurement_time() &&
      std::isfinite(coarse_gnss->measurement_time()) &&
      coarse_gnss->measurement_time() > 0.0 && coarse_gnss->has_sol_status() &&
      coarse_gnss->sol_status() == apollo::drivers::gnss::SOL_COMPUTED &&
      coarse_gnss->has_latitude() && coarse_gnss->has_longitude() &&
      coarse_gnss->has_num_sats_in_solution() &&
      static_cast<int>(coarse_gnss->num_sats_in_solution()) >=
          config_.gnss_min_satellites()) {
    const double hstd = std::hypot(
        coarse_gnss->has_latitude_std_dev() ? coarse_gnss->latitude_std_dev()
                                            : 99.0,
        coarse_gnss->has_longitude_std_dev() ? coarse_gnss->longitude_std_dev()
                                             : 99.0);
    const int64_t gnss_ns = SecToNs(coarse_gnss->measurement_time());
    if (std::isfinite(hstd) && hstd <= config_.gnss_max_horizontal_std_m() &&
        (!has_last_gnss_ || gnss_ns > last_gnss_time_ns_)) {
      double gx_ant = 0.0;
      double gy_ant = 0.0;
      if (projector_.ProjectWgs84ToLocal(coarse_gnss->latitude(),
                                         coarse_gnss->longitude(), &gx_ant,
                                         &gy_ant)) {
        gnss_horiz_std = hstd;
        has_last_gnss_ = true;
        last_gnss_time_ns_ = gnss_ns;

        const double cos_o = std::cos(o2d.heading);
        const double sin_o = std::sin(o2d.heading);
        const double odom_ant_x =
            o2d.x + (cos_o * config_.lever_x_m() - sin_o * config_.lever_y_m());
        const double odom_ant_y =
            o2d.y + (sin_o * config_.lever_x_m() + cos_o * config_.lever_y_m());
        if (has_prev_course_) {
          const double dgx = gx_ant - prev_gnss_x_;
          const double dgy = gy_ant - prev_gnss_y_;
          const double dox = odom_ant_x - prev_odom_ant_x_;
          const double doy = odom_ant_y - prev_odom_ant_y_;
          if (std::hypot(dgx, dgy) >= config_.min_course_distance_m() &&
              std::hypot(dox, doy) >= config_.min_course_distance_m()) {
            yaw_global_from_odom_ =
                NormalizeYaw(std::atan2(dgy, dgx) - std::atan2(doy, dox));
            prev_gnss_x_ = gx_ant;
            prev_gnss_y_ = gy_ant;
            prev_odom_ant_x_ = odom_ant_x;
            prev_odom_ant_y_ = odom_ant_y;
            has_yaw_offset_ = true;
          }
        } else {
          prev_gnss_x_ = gx_ant;
          prev_gnss_y_ = gy_ant;
          prev_odom_ant_x_ = odom_ant_x;
          prev_odom_ant_y_ = odom_ant_y;
          has_prev_course_ = true;
        }

        if (!has_prior) {
          const double prior_yaw =
              has_yaw_offset_
                  ? NormalizeYaw(o2d.heading + yaw_global_from_odom_)
                  : o2d.heading;
          const double cg = std::cos(prior_yaw);
          const double sg = std::sin(prior_yaw);
          const double bx =
              gx_ant - (cg * config_.lever_x_m() - sg * config_.lever_y_m());
          const double by =
              gy_ant - (sg * config_.lever_x_m() + cg * config_.lever_y_m());
          Se2Transform tmp_o2g;
          if (ComputeOdom2dGlobalPair(o2d, bx, by, prior_yaw, &tmp_o2g,
                                      &prior_se2)) {
            has_prior = true;
            has_prior_yaw = has_yaw_offset_;
          }
        }
      }
    }
  }

  if (!has_prior) {
    out.reason = "sdmap_no_search_prior";
    return out;
  }

  const Eigen::Vector2d prior_g = ApplySe2(prior_se2, {o2d.x, o2d.y});
  const double prior_yaw = NormalizeYaw(o2d.heading + prior_se2.yaw);
  if (road_segments_.empty()) {
    out.reason = "sdmap_no_segments";
    return out;
  }

  std::string traj_sess;
  uint64_t traj_gen = 0;
  auto traj_o2d = odom_buffer.QueryRecentTrajectory2d(
      config_.trajectory_window_m(), 2.0, query_ns, &traj_sess, &traj_gen);
  if (traj_o2d.empty()) {
    traj_o2d.push_back(o2d);
  }
  const double traj_chord_m =
      traj_o2d.size() >= 2 ? std::hypot(traj_o2d.back().x - traj_o2d.front().x,
                                        traj_o2d.back().y - traj_o2d.front().y)
                           : 0.0;

  std::vector<Eigen::Vector2d> traj_global;
  traj_global.reserve(traj_o2d.size());
  for (const auto& pt : traj_o2d) {
    traj_global.push_back(ApplySe2(prior_se2, {pt.x, pt.y}));
  }

  struct Candidate {
    double score = 0.0;
    double curr_dist = 0.0;
    uint64_t id = 0;
    double qx = 0.0;
    double qy = 0.0;
    double yaw = 0.0;
  };
  std::vector<Candidate> candidates;
  const double max_dist_gate =
      std::max(config_.max_snap_distance_m(), config_.search_radius_m());

  for (const auto& seg : road_segments_) {
    const double dx = seg.x2 - seg.x1;
    const double dy = seg.y2 - seg.y1;
    if (dx * dx + dy * dy < 1e-6) continue;

    double curr_qx = 0.0;
    double curr_qy = 0.0;
    const double curr_dist =
        PointToSegment(prior_g.x(), prior_g.y(), seg, &curr_qx, &curr_qy);
    if (curr_dist > max_dist_gate) continue;

    double sum_d2 = 0.0;
    for (const auto& gp : traj_global) {
      double qx_i = 0.0;
      double qy_i = 0.0;
      const double d_i = PointToSegment(gp.x(), gp.y(), seg, &qx_i, &qy_i);
      sum_d2 += d_i * d_i;
    }
    const double rms_shape_dist =
        std::sqrt(sum_d2 / static_cast<double>(traj_global.size()));

    double seg_yaw = std::atan2(dy, dx);
    double heading_diff = std::abs(NormalizeYaw(prior_yaw - seg_yaw));
    if (seg.bidirectional) {
      const double rev_yaw = NormalizeYaw(seg_yaw + kPi);
      const double rev_diff = std::abs(NormalizeYaw(prior_yaw - rev_yaw));
      if (rev_diff < heading_diff) {
        heading_diff = rev_diff;
        seg_yaw = rev_yaw;
      }
    }

    double score =
        rms_shape_dist +
        (has_prior_yaw ? config_.heading_weight() * heading_diff : 0.0);
    if (seg.id != 0 && seg.id == last_matched_segment_id_) {
      score -= config_.continuity_bonus_m();
    }
    candidates.push_back({score, curr_dist, seg.id, curr_qx, curr_qy, seg_yaw});
  }

  if (candidates.empty()) {
    if (corridor_consistent_out != nullptr) *corridor_consistent_out = false;
    out.reason = "sdmap_no_candidate_within_radius";
    return out;
  }

  std::sort(
      candidates.begin(), candidates.end(),
      [](const Candidate& a, const Candidate& b) { return a.score < b.score; });
  const auto& best = candidates.front();
  if (best.curr_dist > config_.max_corridor_offset_m()) {
    if (corridor_consistent_out != nullptr) *corridor_consistent_out = false;
    out.reason = "sdmap_off_corridor";
    return out;
  }
  if (corridor_consistent_out != nullptr) *corridor_consistent_out = true;

  // Reject ambiguous fork when an alternative distinct branch has nearly equal
  // shape score.
  for (std::size_t i = 1; i < candidates.size(); ++i) {
    const auto& alt = candidates[i];
    const bool distinct_branch =
        std::hypot(alt.qx - best.qx, alt.qy - best.qy) >
            config_.road_half_width_m() ||
        std::abs(NormalizeYaw(alt.yaw - best.yaw)) > 0.25;
    if (distinct_branch &&
        (alt.score - best.score) < config_.ambiguity_margin_m()) {
      out.reason = "sdmap_ambiguous_fork";
      return out;
    }
  }

  last_matched_segment_id_ = best.id;
  yaw_global_from_odom_ = NormalizeYaw(best.yaw - o2d.heading);
  has_yaw_offset_ = true;

  if (!ComputeOdom2dGlobalPair(o2d, best.qx, best.qy, best.yaw,
                               &out.odom2d_from_global,
                               &out.global_from_odom2d)) {
    out.reason = "nonfinite_sdmap_se2";
    return out;
  }

  const double sigma_perp = std::max(
      4.5,
      std::hypot(config_.road_half_width_m(), config_.map_uncertainty_m()));
  const double sigma_para = std::max(100.0, config_.trajectory_window_m());
  const double cb = std::cos(best.yaw);
  const double sb = std::sin(best.yaw);
  Eigen::Matrix2d rot;
  rot << cb, -sb, sb, cb;
  Eigen::Matrix2d local_cov = Eigen::Matrix2d::Zero();
  local_cov(0, 0) = sigma_para * sigma_para;
  local_cov(1, 1) = sigma_perp * sigma_perp;

  out.confidence =
      std::clamp(1.0 / (1.0 + gnss_horiz_std + best.curr_dist), 0.05, 0.70);
  out.valid = true;
  out.reason = "sdmap_road_snapped";
  out.source_detail = "segment_id=" + std::to_string(best.id);
  out.odom_2d_anchor = o2d;
  out.global_base_x = best.qx;
  out.global_base_y = best.qy;
  out.global_base_yaw = best.yaw;
  out.has_yaw_observation = (traj_chord_m >= 10.0) || has_prior_yaw;
  out.high_confidence_reanchor = false;
  out.observation_cov_xy = rot * local_cov * rot.transpose();
  const double syaw = std::max(0.08, config_.snap_yaw_std_rad());
  out.observation_yaw_var_rad2 = syaw * syaw;
  out.sdmap_corridor_consistent = true;
  return out;
}

}  // namespace apollo::localization::global_alignment
