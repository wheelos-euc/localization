// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#include "modules/localization/global_alignment/rtk_alignment_source.h"

#include <algorithm>
#include <cmath>
#include <string>

#include <Eigen/Dense>
#include <Eigen/SVD>

namespace apollo::localization::global_alignment {
namespace {

constexpr double kPi = 3.14159265358979323846;

bool IsRtkFixedType(apollo::drivers::gnss::SolutionType sol_type) {
  return sol_type == apollo::drivers::gnss::NARROW_INT ||
         sol_type == apollo::drivers::gnss::L1_INT ||
         sol_type == apollo::drivers::gnss::WIDE_INT ||
         sol_type == apollo::drivers::gnss::INS_RTKFIXED;
}

bool IsRtkFixedHeading(uint32_t pos_type) {
  return pos_type == static_cast<uint32_t>(apollo::drivers::gnss::NARROW_INT) ||
         pos_type == static_cast<uint32_t>(apollo::drivers::gnss::L1_INT) ||
         pos_type == static_cast<uint32_t>(apollo::drivers::gnss::WIDE_INT) ||
         pos_type == static_cast<uint32_t>(apollo::drivers::gnss::INS_RTKFIXED);
}

apollo::localization::GnssHealth::FixType MapSolutionStatus(
    apollo::drivers::gnss::SolutionType sol_type) {
  if (IsRtkFixedType(sol_type)) {
    return apollo::localization::GnssHealth::FIXED;
  }
  switch (sol_type) {
    case apollo::drivers::gnss::FLOATCONV:
    case apollo::drivers::gnss::L1_FLOAT:
    case apollo::drivers::gnss::IONOFREE_FLOAT:
    case apollo::drivers::gnss::NARROW_FLOAT:
    case apollo::drivers::gnss::INS_RTKFLOAT:
    case apollo::drivers::gnss::PPP:
    case apollo::drivers::gnss::PPP_CONVERGING:
    case apollo::drivers::gnss::INS_PPP:
    case apollo::drivers::gnss::INS_PPP_CONVERGING:
      return apollo::localization::GnssHealth::FLOAT;
    case apollo::drivers::gnss::PSRDIFF:
    case apollo::drivers::gnss::WAAS:
      return apollo::localization::GnssHealth::DGPS;
    case apollo::drivers::gnss::NONE:
      return apollo::localization::GnssHealth::NONE;
    default:
      return apollo::localization::GnssHealth::SINGLE;
  }
}

int64_t SecToNs(double sec) {
  return static_cast<int64_t>(std::llround(sec * 1e9));
}

}  // namespace

bool RtkAlignmentSource::Init(const local_odom::RtkAlignmentConfig& config,
                              const std::string& odom_frame,
                              bool diagnostic_only, std::string* error) {
  config_ = config;
  odom_frame_ = odom_frame;
  diagnostic_only_ = diagnostic_only;
  Reset();
  if (!config_.enabled()) {
    if (error != nullptr) error->clear();
    return true;
  }
  if (config_.global_frame().empty() || config_.gnss_min_satellites() < 1 ||
      !std::isfinite(config_.gnss_max_horizontal_std_m()) ||
      config_.gnss_max_horizontal_std_m() <= 0.0 ||
      !std::isfinite(config_.lever_x_m()) ||
      !std::isfinite(config_.lever_y_m()) ||
      !std::isfinite(config_.lever_z_m()) ||
      !std::isfinite(config_.expected_baseline_length_m()) ||
      config_.expected_baseline_length_m() < 0.0 ||
      !std::isfinite(config_.baseline_length_tolerance_m()) ||
      (config_.expected_baseline_length_m() > 0.0 &&
       config_.baseline_length_tolerance_m() <= 0.0) ||
      !std::isfinite(config_.min_course_distance_m()) ||
      config_.min_course_distance_m() <= 0.0 ||
      !std::isfinite(config_.svd_min_chord_m()) ||
      config_.svd_min_chord_m() <= 0.0 ||
      !std::isfinite(config_.svd_sigma_multiplier()) ||
      config_.svd_sigma_multiplier() <= 0.0 ||
      config_.svd_max_window_samples() < 3 ||
      !std::isfinite(config_.odom_consistency_window_s()) ||
      config_.odom_consistency_window_s() <= 0.0 ||
      config_.has_diagnostic_vector_max_residual_m() !=
          config_.has_diagnostic_vector_min_window_s() ||
      (config_.has_diagnostic_vector_max_residual_m() &&
       (!std::isfinite(config_.diagnostic_vector_max_residual_m()) ||
        config_.diagnostic_vector_max_residual_m() <= 0.0 ||
        !std::isfinite(config_.diagnostic_vector_min_window_s()) ||
        config_.diagnostic_vector_min_window_s() <= 0.0 ||
        config_.diagnostic_vector_min_window_s() >
            config_.odom_consistency_window_s())) ||
      !std::isfinite(config_.valid_radius_m()) ||
      config_.valid_radius_m() <= 0.0) {
    if (error != nullptr) *error = "invalid RTK alignment configuration";
    return false;
  }
  return projector_.Init(config_.utm_zone(), config_.northern_hemisphere(),
                         config_.origin_easting_m(),
                         config_.origin_northing_m(), error);
}

void RtkAlignmentSource::Reset() {
  has_heading_ = false;
  heading_time_ns_ = 0;
  last_emitted_heading_time_ns_ = 0;
  latest_heading_enu_rad_ = 0.0;
  latest_heading_std_rad_ = 0.05;
  latest_baseline_valid_ = true;
  latest_baseline_length_m_ = 0.0;
  latest_baseline_error_m_ = 0.0;
  has_yaw_offset_ = false;
  yaw_global_from_odom_ = 0.0;
  active_session_.clear();
  active_generation_ = 0;
  has_last_gnss_ = false;
  last_gnss_time_ns_ = 0;
  consistency_window_.clear();
  pending_reseed_window_.clear();
  svd_pairs_.clear();
  latest_health_.Clear();
  latest_health_.set_fix_type(apollo::localization::GnssHealth::NONE);
  latest_health_.set_usable_position(false);
  latest_health_.set_usable_heading(false);
}

void RtkAlignmentSource::InvalidateHeading(int64_t measurement_time_ns) {
  if (measurement_time_ns < heading_time_ns_) return;
  heading_time_ns_ = measurement_time_ns;
  has_heading_ = false;
  latest_baseline_valid_ = false;
  latest_health_.set_dual_antenna_heading_valid(false);
  latest_health_.set_usable_heading(false);
}

bool RtkAlignmentSource::UpdateHeading(
    const apollo::drivers::gnss::Heading& heading) {
  if (!config_.enabled() || !config_.use_dual_antenna_heading()) return false;
  if (heading.has_measurement_time() &&
      std::isfinite(heading.measurement_time()) &&
      heading.measurement_time() > 0.0 && heading_time_ns_ > 0 &&
      SecToNs(heading.measurement_time()) <= heading_time_ns_) {
    return false;
  }
  if (heading.has_measurement_time() &&
      std::isfinite(heading.measurement_time()) &&
      heading.measurement_time() > 0.0) {
    heading_time_ns_ = SecToNs(heading.measurement_time());
  }
  has_heading_ = false;
  latest_baseline_valid_ = false;
  latest_health_.set_dual_antenna_heading_valid(false);
  latest_health_.set_usable_heading(false);
  if (!heading.has_measurement_time() ||
      !std::isfinite(heading.measurement_time()) ||
      heading.measurement_time() <= 0.0 || !heading.has_solution_status() ||
      heading.solution_status() !=
          static_cast<uint32_t>(apollo::drivers::gnss::SOL_COMPUTED) ||
      !heading.has_heading() || !std::isfinite(heading.heading()) ||
      heading.heading() < 0.0 || heading.heading() >= 360.0) {
    return false;
  }
  if (config_.require_rtk_fixed() &&
      (!heading.has_position_type() ||
       !IsRtkFixedHeading(heading.position_type()))) {
    return false;
  }
  const double std_deg =
      heading.has_heading_std_dev() ? heading.heading_std_dev() : 99.0;
  if (!std::isfinite(std_deg) || std_deg <= 0.0 ||
      std_deg > config_.heading_max_std_deg()) {
    return false;
  }

  // Dual-antenna baseline length cross-check if configured and populated.
  latest_baseline_valid_ = config_.expected_baseline_length_m() <= 0.0;
  latest_baseline_error_m_ = 0.0;
  if (heading.has_baseline_length() &&
      std::isfinite(heading.baseline_length())) {
    latest_baseline_length_m_ = heading.baseline_length();
    if (config_.expected_baseline_length_m() > 0.0) {
      latest_baseline_error_m_ = std::abs(latest_baseline_length_m_ -
                                          config_.expected_baseline_length_m());
      if (latest_baseline_error_m_ > config_.baseline_length_tolerance_m()) {
        latest_baseline_valid_ = false;
        latest_health_.set_dual_antenna_heading_valid(false);
        latest_health_.set_baseline_length_err_m(latest_baseline_error_m_);
        latest_health_.set_usable_heading(false);
        return false;
      }
      latest_baseline_valid_ = true;
    }
  }
  if (!latest_baseline_valid_) return false;

  const int64_t t_ns = SecToNs(heading.measurement_time());
  heading_time_ns_ = t_ns;
  latest_heading_enu_rad_ = NormalizeYaw(config_.heading_true_north_yaw_rad() -
                                         heading.heading() * kPi / 180.0);
  latest_heading_std_rad_ = std::max(0.002, std_deg * kPi / 180.0);
  has_heading_ = true;
  latest_health_.set_dual_antenna_heading_valid(true);
  latest_health_.set_baseline_length_err_m(latest_baseline_error_m_);
  latest_health_.set_usable_heading(latest_baseline_valid_);
  return true;
}

bool RtkAlignmentSource::TryUmeyamaSvdYaw(double* yaw_out, double* rms_out) {
  if (svd_pairs_.size() < 3) return false;
  const double chord_o =
      std::hypot(svd_pairs_.back().ox - svd_pairs_.front().ox,
                 svd_pairs_.back().oy - svd_pairs_.front().oy);
  double avg_std = 0.0;
  Eigen::Vector2d mean_g = Eigen::Vector2d::Zero();
  Eigen::Vector2d mean_o = Eigen::Vector2d::Zero();
  for (const auto& p : svd_pairs_) {
    mean_g += Eigen::Vector2d(p.gx, p.gy);
    mean_o += Eigen::Vector2d(p.ox, p.oy);
    avg_std += p.horiz_std;
  }
  const double n = static_cast<double>(svd_pairs_.size());
  mean_g /= n;
  mean_o /= n;
  avg_std /= n;

  const double required_chord = std::max(
      config_.svd_min_chord_m(), config_.svd_sigma_multiplier() * avg_std);
  if (chord_o < required_chord) {
    return false;
  }

  Eigen::Matrix2d H = Eigen::Matrix2d::Zero();
  for (const auto& p : svd_pairs_) {
    const Eigen::Vector2d gp(p.gx - mean_g.x(), p.gy - mean_g.y());
    const Eigen::Vector2d op(p.ox - mean_o.x(), p.oy - mean_o.y());
    H.noalias() += gp * op.transpose();
  }

  Eigen::JacobiSVD<Eigen::Matrix2d> svd(
      H, Eigen::ComputeFullU | Eigen::ComputeFullV);
  const auto& svals = svd.singularValues();
  constexpr double kMinSingularValueM2 = 0.25;
  if (svals(0) < kMinSingularValueM2) {
    return false;
  }

  Eigen::Matrix2d D = Eigen::Matrix2d::Identity();
  if ((svd.matrixU() * svd.matrixV().transpose()).determinant() < 0.0) {
    D(1, 1) = -1.0;
  }
  const Eigen::Matrix2d R = svd.matrixU() * D * svd.matrixV().transpose();
  const double psi = std::atan2(R(1, 0), R(0, 0));

  double sq_err = 0.0;
  for (const auto& p : svd_pairs_) {
    const Eigen::Vector2d gp(p.gx - mean_g.x(), p.gy - mean_g.y());
    const Eigen::Vector2d op(p.ox - mean_o.x(), p.oy - mean_o.y());
    sq_err += (gp - R * op).squaredNorm();
  }
  const double rms = std::sqrt(sq_err / n);
  if (!std::isfinite(psi) || !std::isfinite(rms) ||
      rms > std::max(0.5, 3.0 * avg_std)) {
    return false;
  }
  *yaw_out = psi;
  if (rms_out != nullptr) *rms_out = rms;
  return true;
}

GlobalAlignmentEstimate RtkAlignmentSource::UpdateGnss(
    const apollo::drivers::gnss::GnssBestPose& gnss,
    const local_odom::SlidingWindowOdomBuffer& odom_buffer) {
  GlobalAlignmentEstimate out;
  out.source_type = local_odom::GLOBAL_ALIGNMENT_RTK;
  out.global_frame = config_.global_frame();
  out.odom_frame = odom_frame_;
  out.valid_radius_m = config_.valid_radius_m();
  out.diagnostic_only = diagnostic_only_;
  latest_health_.set_usable_position(false);
  latest_health_.set_usable_heading(false);
  latest_health_.clear_timestamp_sec();
  if (gnss.has_measurement_time() && std::isfinite(gnss.measurement_time()) &&
      gnss.measurement_time() > 0.0) {
    latest_health_.set_timestamp_sec(gnss.measurement_time());
  }
  latest_health_.clear_disp_consistency_err_m();
  latest_health_.clear_odom_displacement_residual_e_m();
  latest_health_.clear_odom_displacement_residual_n_m();
  latest_health_.clear_odom_displacement_residual_window_s();
  latest_health_.clear_odom_vector_consistency();

  if (!config_.enabled()) {
    out.reason = "rtk_disabled";
    return out;
  }
  if (!gnss.has_measurement_time() || !std::isfinite(gnss.measurement_time()) ||
      gnss.measurement_time() <= 0.0 || !gnss.has_sol_status() ||
      gnss.sol_status() != apollo::drivers::gnss::SOL_COMPUTED ||
      !gnss.has_latitude() || !gnss.has_longitude() ||
      !gnss.has_num_sats_in_solution() ||
      static_cast<int>(gnss.num_sats_in_solution()) <
          config_.gnss_min_satellites()) {
    latest_health_.set_fix_type(apollo::localization::GnssHealth::NONE);
    latest_health_.set_usable_position(false);
    out.reason = "gnss_solution_below_gate";
    return out;
  }
  if (gnss.has_datum_id() && gnss.datum_id() != apollo::drivers::gnss::WGS84) {
    latest_health_.set_usable_position(false);
    out.reason = "unsupported_gnss_datum";
    return out;
  }
  const auto sol_type =
      gnss.has_sol_type() ? gnss.sol_type() : apollo::drivers::gnss::NONE;
  latest_health_.set_num_sats(gnss.num_sats_in_solution());
  latest_health_.set_fix_type(MapSolutionStatus(sol_type));
  if (gnss.has_differential_age()) {
    latest_health_.set_diff_age_sec(gnss.differential_age());
  }

  if (config_.require_rtk_fixed() &&
      (!gnss.has_sol_type() || !IsRtkFixedType(gnss.sol_type()))) {
    latest_health_.set_usable_position(false);
    out.reason = "gnss_not_rtk_fixed";
    return out;
  }
  const double horiz_std = std::hypot(
      gnss.has_latitude_std_dev() ? gnss.latitude_std_dev() : 99.0,
      gnss.has_longitude_std_dev() ? gnss.longitude_std_dev() : 99.0);
  latest_health_.set_reported_sigma_h(horiz_std);
  if (!std::isfinite(horiz_std) ||
      horiz_std > config_.gnss_max_horizontal_std_m()) {
    latest_health_.set_usable_position(false);
    out.reason = "gnss_horizontal_std_exceeded";
    return out;
  }

  const int64_t t_ns = SecToNs(gnss.measurement_time());
  out.measurement_time_unix_ns = t_ns;
  if (has_last_gnss_ && t_ns <= last_gnss_time_ns_) {
    out.reason = "gnss_time_not_monotonic";
    return out;
  }

  const auto odom_res = odom_buffer.QueryOdom3dPoseLatestEpoch(t_ns);
  if (odom_res.status != local_odom::RELATIVE_POSE_OK) {
    out.reason = "odom_query_failed:" + odom_res.detail;
    return out;
  }
  if (odom_res.producer_session != active_session_ ||
      odom_res.generation != active_generation_) {
    has_yaw_offset_ = false;
    consistency_window_.clear();
    pending_reseed_window_.clear();
    svd_pairs_.clear();
    active_session_ = odom_res.producer_session;
    active_generation_ = odom_res.generation;
  }
  out.odom_session = active_session_;
  out.odom_generation = active_generation_;

  double gx_ant = 0.0;
  double gy_ant = 0.0;
  if (!projector_.ProjectWgs84ToLocal(gnss.latitude(), gnss.longitude(),
                                      &gx_ant, &gy_ant)) {
    out.reason = "gnss_utm_projection_failed";
    return out;
  }

  const auto& o2d = odom_res.odom_2d;
  const auto& rotation = odom_res.odom3d_from_base.linear();
  const double yaw_3d = std::atan2(rotation(1, 0), rotation(0, 0));
  const Eigen::Vector3d tilted_lever =
      Eigen::AngleAxisd(-yaw_3d, Eigen::Vector3d::UnitZ()) * rotation *
      Eigen::Vector3d(config_.lever_x_m(), config_.lever_y_m(),
                      config_.lever_z_m());
  if (!tilted_lever.allFinite()) {
    out.reason = "invalid_antenna_lever_orientation";
    return out;
  }
  const double lever_x = tilted_lever.x();
  const double lever_y = tilted_lever.y();
  const double cos_o = std::cos(o2d.heading);
  const double sin_o = std::sin(o2d.heading);
  const double odom_ant_x = o2d.x + (cos_o * lever_x - sin_o * lever_y);
  const double odom_ant_y = o2d.y + (sin_o * lever_x + cos_o * lever_y);

  // 2 s ODOM-vs-GNSS displacement cross-check.
  const int64_t win_ns = static_cast<int64_t>(
      std::llround(config_.odom_consistency_window_s() * 1e9));
  while (!consistency_window_.empty() &&
         t_ns - consistency_window_.front().time_ns > win_ns) {
    consistency_window_.pop_front();
  }

  if (has_yaw_offset_ && !consistency_window_.empty()) {
    const auto& prev = consistency_window_.front();
    const double c = std::cos(yaw_global_from_odom_);
    const double s = std::sin(yaw_global_from_odom_);
    const double dx = odom_ant_x - prev.ox;
    const double dy = odom_ant_y - prev.oy;
    latest_health_.set_odom_displacement_residual_e_m(gx_ant - prev.gx -
                                                      (c * dx - s * dy));
    latest_health_.set_odom_displacement_residual_n_m(gy_ant - prev.gy -
                                                      (s * dx + c * dy));
    latest_health_.set_odom_displacement_residual_window_s(
        static_cast<double>(t_ns - prev.time_ns) * 1e-9);
    if (config_.has_diagnostic_vector_max_residual_m() &&
        latest_health_.odom_displacement_residual_window_s() >=
            config_.diagnostic_vector_min_window_s() &&
        odom_res.health == local_odom::ODOM_HEALTHY &&
        std::all_of(consistency_window_.begin(), consistency_window_.end(),
                    [](const ConsistencyAnchor& anchor) {
                      return anchor.odom_healthy;
                    })) {
      const double residual =
          std::hypot(latest_health_.odom_displacement_residual_e_m(),
                     latest_health_.odom_displacement_residual_n_m());
      latest_health_.set_odom_vector_consistency(
          residual > config_.diagnostic_vector_max_residual_m()
              ? apollo::drivers::gnss::GnssDiagnostics::FAIL
              : apollo::drivers::gnss::GnssDiagnostics::PASS);
    }
  }

  double max_consistency_err = 0.0;
  bool consistency_failed = false;
  for (const auto& prev : consistency_window_) {
    const double dg = std::hypot(gx_ant - prev.gx, gy_ant - prev.gy);
    const double do2 = std::hypot(odom_ant_x - prev.ox, odom_ant_y - prev.oy);
    const double err = std::abs(dg - do2);
    const double tol =
        std::max(0.5, 4.0 * (horiz_std + prev.horiz_std) + 0.05 * do2);
    max_consistency_err = std::max(max_consistency_err, err);
    if (err > tol) {
      consistency_failed = true;
      break;
    }
  }
  latest_health_.set_disp_consistency_err_m(max_consistency_err);

  const ConsistencyAnchor curr_anchor{
      t_ns,
      gx_ant,
      gy_ant,
      odom_ant_x,
      odom_ant_y,
      horiz_std,
      odom_res.health == local_odom::ODOM_HEALTHY};

  if (consistency_failed) {
    // Allow re-seeding if a shifted post-outage stream remains internally
    // consistent across >= 5 consecutive updates over >= 1.0s & >= 2.0m.
    if (!pending_reseed_window_.empty()) {
      const auto& pprev = pending_reseed_window_.back();
      const double dg = std::hypot(gx_ant - pprev.gx, gy_ant - pprev.gy);
      const double do2 =
          std::hypot(odom_ant_x - pprev.ox, odom_ant_y - pprev.oy);
      const double tol =
          std::max(0.5, 4.0 * (horiz_std + pprev.horiz_std) + 0.05 * do2);
      if (std::abs(dg - do2) > tol) {
        pending_reseed_window_.clear();
      }
    }
    pending_reseed_window_.push_back(curr_anchor);
    if (pending_reseed_window_.size() >= 5 &&
        (pending_reseed_window_.back().time_ns -
         pending_reseed_window_.front().time_ns) >= 1'000'000'000LL &&
        std::hypot(pending_reseed_window_.back().ox -
                       pending_reseed_window_.front().ox,
                   pending_reseed_window_.back().oy -
                       pending_reseed_window_.front().oy) >= 2.0) {
      consistency_window_ = pending_reseed_window_;
      pending_reseed_window_.clear();
    } else {
      latest_health_.set_usable_position(false);
      out.reason = "gnss_odom_consistency_failed";
      return out;
    }
  } else {
    pending_reseed_window_.clear();
    consistency_window_.push_back(curr_anchor);
  }

  bool used_dual_heading = false;
  if (has_heading_ && config_.use_dual_antenna_heading()) {
    const double heading_age_s =
        static_cast<double>(t_ns - heading_time_ns_) * 1e-9;
    if (heading_age_s >= 0.0 && heading_age_s <= config_.heading_max_age_s() &&
        latest_baseline_valid_) {
      const auto heading_odom =
          odom_buffer.QueryOdom3dPoseLatestEpoch(heading_time_ns_);
      if (heading_odom.status == local_odom::RELATIVE_POSE_OK &&
          heading_odom.producer_session == active_session_ &&
          heading_odom.generation == active_generation_) {
        yaw_global_from_odom_ = NormalizeYaw(latest_heading_enu_rad_ -
                                             heading_odom.odom_2d.heading);
        has_yaw_offset_ = true;
        used_dual_heading = heading_time_ns_ > last_emitted_heading_time_ns_;
      }
    } else {
      latest_health_.set_dual_antenna_heading_valid(false);
    }
  }

  if (!used_dual_heading) {
    if (svd_pairs_.empty() ||
        std::hypot(odom_ant_x - svd_pairs_.back().ox,
                   odom_ant_y - svd_pairs_.back().oy) >= 0.25) {
      svd_pairs_.push_back(curr_anchor);
      const std::size_t max_win = static_cast<std::size_t>(
          std::max(3, config_.svd_max_window_samples()));
      while (svd_pairs_.size() > max_win) {
        svd_pairs_.pop_front();
      }
    }
    if (!has_yaw_offset_) {
      double svd_yaw = 0.0;
      double svd_rms = 0.0;
      if (TryUmeyamaSvdYaw(&svd_yaw, &svd_rms)) {
        yaw_global_from_odom_ = svd_yaw;
        has_yaw_offset_ = true;
      }
    }
  }

  const double global_yaw =
      has_yaw_offset_ ? NormalizeYaw(o2d.heading + yaw_global_from_odom_)
                      : o2d.heading;
  const double cg = std::cos(global_yaw);
  const double sg = std::sin(global_yaw);
  const double gx_base = gx_ant - (cg * lever_x - sg * lever_y);
  const double gy_base = gy_ant - (sg * lever_x + cg * lever_y);

  if (!ComputeOdom2dGlobalPair(o2d, gx_base, gy_base, global_yaw,
                               &out.odom2d_from_global,
                               &out.global_from_odom2d)) {
    out.reason = "nonfinite_se2_transform";
    return out;
  }
  has_last_gnss_ = true;
  last_gnss_time_ns_ = t_ns;

  const bool fixed = gnss.has_sol_type() && IsRtkFixedType(gnss.sol_type());
  double conf = 1.0 / (1.0 + horiz_std);
  if (fixed) conf = std::min(0.99, std::max(conf, 0.90));
  if (!has_yaw_offset_) conf *= 0.6;
  out.confidence = std::clamp(conf, 0.1, 0.99);
  out.valid = true;
  latest_health_.set_usable_position(true);
  latest_health_.set_usable_heading(used_dual_heading);
  out.reason = used_dual_heading ? "rtk_dual_heading"
                                 : (has_yaw_offset_ ? "rtk_cached_alignment"
                                                    : "rtk_position_only");
  out.source_detail = fixed ? "rtk_fixed" : "gnss_float_or_dgps";

  out.odom_2d_anchor = o2d;
  out.global_base_x = gx_base;
  out.global_base_y = gy_base;
  out.global_base_yaw = global_yaw;
  out.has_antenna_position = true;
  out.global_antenna = Eigen::Vector2d(gx_ant, gy_ant);
  out.antenna_lever = Eigen::Vector2d(lever_x, lever_y);
  out.has_yaw_observation = used_dual_heading;
  if (used_dual_heading) last_emitted_heading_time_ns_ = heading_time_ns_;
  out.high_confidence_reanchor = fixed;
  const double std_e =
      std::max(0.02, gnss.has_longitude_std_dev() ? gnss.longitude_std_dev()
                                                  : horiz_std);
  const double std_n = std::max(
      0.02, gnss.has_latitude_std_dev() ? gnss.latitude_std_dev() : horiz_std);
  out.observation_cov_xy = Eigen::Matrix2d::Zero();
  out.observation_cov_xy(0, 0) = std_e * std_e;
  out.observation_cov_xy(1, 1) = std_n * std_n;
  out.observation_yaw_var_rad2 =
      used_dual_heading ? (latest_heading_std_rad_ * latest_heading_std_rad_)
                        : (0.12 * 0.12);
  return out;
}

}  // namespace apollo::localization::global_alignment
