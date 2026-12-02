// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#include "modules/localization/global_alignment/global_alignment_manager.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace apollo::localization::global_alignment {

bool GlobalAlignmentManager::Init(
    const local_odom::GlobalAlignmentConfig& config,
    const std::string& odom_frame, const std::string& base_frame,
    bool diagnostic_only, std::string* error,
    scan2map::map::DiagnosticRegistrationFactory scan2map_factory) {
  config_ = config;
  odom_frame_ = odom_frame;
  diagnostic_only_ = diagnostic_only;
  Reset();

  priority_order_.clear();
  for (int i = 0; i < config_.source_priority_size(); ++i) {
    const auto s = config_.source_priority(i);
    if (s != local_odom::GLOBAL_ALIGNMENT_NONE &&
        std::find(priority_order_.begin(), priority_order_.end(), s) ==
            priority_order_.end()) {
      priority_order_.push_back(s);
    }
  }
  if (priority_order_.empty()) {
    priority_order_ = {local_odom::GLOBAL_ALIGNMENT_SCAN2MAP,
                       local_odom::GLOBAL_ALIGNMENT_RTK,
                       local_odom::GLOBAL_ALIGNMENT_SDMAP_MATCH};
  }

  if (!config_.enabled()) {
    if (error != nullptr) error->clear();
    return true;
  }

  if (!std::isfinite(config_.source_holdover_s()) ||
      config_.source_holdover_s() <= 0.0 ||
      !std::isfinite(config_.jump_translation_threshold_m()) ||
      config_.jump_translation_threshold_m() <= 0.0 ||
      !std::isfinite(config_.jump_yaw_threshold_rad()) ||
      config_.jump_yaw_threshold_rad() <= 0.0) {
    if (error != nullptr) *error = "invalid GlobalAlignmentManager thresholds";
    return false;
  }

  if (!rtk_.Init(config_.rtk(), odom_frame_, diagnostic_only_, error)) {
    return false;
  }
  if (!sdmap_.Init(config_.sdmap(), odom_frame_, diagnostic_only_, error)) {
    return false;
  }
  if (!scan2map_.Init(config_.scan2map(), odom_frame_, base_frame,
                      diagnostic_only_, error, std::move(scan2map_factory))) {
    return false;
  }
  if (!kf_.Init(config_.kalman(), error)) {
    return false;
  }
  if (error != nullptr) error->clear();
  return true;
}

void GlobalAlignmentManager::SetSdMapRoadSegments(
    std::vector<SdMapRoadSegment> segments) {
  std::lock_guard<std::mutex> lock(mutex_);
  sdmap_.SetRoadSegments(std::move(segments));
}

bool GlobalAlignmentManager::SubmitScan2MapManualSeed(
    int64_t timestamp_ns, const std::string& clock_domain,
    const Eigen::Isometry3d& map_from_base) {
  return scan2map_.SubmitManualSeed(timestamp_ns, clock_domain, map_from_base);
}

void GlobalAlignmentManager::Reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  rtk_.Reset();
  sdmap_.Reset();
  scan2map_.Reset();
  kf_.Reset();
  latest_by_source_.clear();
  has_last_selected_ = false;
  last_selected_ = GlobalAlignmentEstimate{};
  sdmap_corridor_consistent_ = true;
  last_sdmap_eval_ns_ = 0;
  driver_diagnostics_.clear();
}

void GlobalAlignmentManager::UpdateHeading(
    const apollo::drivers::gnss::Heading& heading) {
  if (!config_.enabled() || !rtk_.enabled()) return;
  std::lock_guard<std::mutex> lock(mutex_);
  rtk_.UpdateHeading(heading);
}

bool GlobalAlignmentManager::UpdateGnssDiagnostics(
    const apollo::drivers::gnss::GnssDiagnostics& msg) {
  using Diagnostic = apollo::drivers::gnss::GnssDiagnostics;
  using Gnss = apollo::drivers::gnss::Gnss;
  if (!config_.enabled() || !rtk_.enabled() || !msg.has_measurement_time() ||
      !std::isfinite(msg.measurement_time()) || msg.measurement_time() <= 0.0 ||
      msg.measurement_time() >=
          static_cast<double>(std::numeric_limits<int64_t>::max()) * 1e-9 ||
      !msg.has_event() || msg.event() == Diagnostic::EVENT_UNKNOWN ||
      (msg.event() == Diagnostic::POSITION &&
       (!msg.has_position_source() ||
        msg.position_source() != Gnss::BEST_GNSS_POSITION))) {
    return false;
  }
  const int64_t time = std::llround(msg.measurement_time() * 1e9);
  std::lock_guard<std::mutex> lock(mutex_);
  if (msg.event() == Diagnostic::HEADING && msg.has_heading_solution() &&
      msg.heading_solution() == Diagnostic::FAIL) {
    rtk_.InvalidateHeading(time);
  }
  driver_diagnostics_[time][static_cast<int>(msg.event())] = msg;
  while (driver_diagnostics_.size() > 128) {
    driver_diagnostics_.erase(driver_diagnostics_.begin());
  }
  const auto& health = rtk_.latest_health();
  return health.has_timestamp_sec() &&
         std::llround(health.timestamp_sec() * 1e9) == time;
}

GlobalAlignmentEstimate GlobalAlignmentManager::ProcessGnss(
    const apollo::drivers::gnss::GnssBestPose& gnss,
    const local_odom::SlidingWindowOdomBuffer& odom_buffer) {
  if (!config_.enabled()) {
    GlobalAlignmentEstimate disabled;
    disabled.odom_frame = odom_frame_;
    disabled.global_frame = "global";
    disabled.odom_session = "uninitialized";
    disabled.reason = "global_alignment_disabled";
    return disabled;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  int64_t ref_ns = 0;
  if (gnss.has_measurement_time() && std::isfinite(gnss.measurement_time()) &&
      gnss.measurement_time() > 0.0) {
    ref_ns = static_cast<int64_t>(std::llround(gnss.measurement_time() * 1e9));
  }
  std::vector<GlobalAlignmentEstimate> fresh;
  if (rtk_.enabled()) {
    auto est = rtk_.UpdateGnss(gnss, odom_buffer);
    if (est.valid) {
      ref_ns = std::max(ref_ns, est.measurement_time_unix_ns);
      latest_by_source_[local_odom::GLOBAL_ALIGNMENT_RTK] = est;
      fresh.push_back(est);
    }
  }
  if (sdmap_.enabled()) {
    bool corridor_ok = true;
    const GlobalAlignmentEstimate* prior =
        (kf_.initialized() && kf_.yaw_initialized() && has_last_selected_)
            ? &last_selected_
            : nullptr;
    auto est = sdmap_.Update(ref_ns, odom_buffer, prior, &gnss, &corridor_ok);
    sdmap_corridor_consistent_ = corridor_ok;
    last_sdmap_eval_ns_ = ref_ns;
    const bool rtk_fixed_suppress =
        config_.sdmap().suppress_when_rtk_fixed() && rtk_.enabled() &&
        rtk_.latest_health().fix_type() == GnssHealth::FIXED &&
        rtk_.latest_health().usable_position();
    if (est.valid && !rtk_fixed_suppress) {
      ref_ns = std::max(ref_ns, est.measurement_time_unix_ns);
      latest_by_source_[local_odom::GLOBAL_ALIGNMENT_SDMAP_MATCH] = est;
      fresh.push_back(est);
    }
  }
  return SelectBestLocked(ref_ns, odom_buffer, fresh);
}

GlobalAlignmentEstimate GlobalAlignmentManager::ProcessScan(
    const local_odom::OdomSample& odom_at_scan,
    const scan2map::map::PointCloud::ConstPtr& deskewed_scan_base,
    uint64_t scan_sequence, const std::string& clock_domain,
    const local_odom::SlidingWindowOdomBuffer& odom_buffer,
    local_odom::Scan2MapDiagnostic* diagnostic_out) {
  if (!config_.enabled() || !scan2map_.enabled()) {
    GlobalAlignmentEstimate disabled;
    disabled.odom_frame = odom_frame_;
    disabled.global_frame = "global";
    disabled.odom_session = "uninitialized";
    disabled.reason = "scan2map_disabled";
    return disabled;
  }
  auto est =
      scan2map_.ProcessScan(odom_at_scan, deskewed_scan_base, scan_sequence,
                            clock_domain, odom_buffer, diagnostic_out);
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<GlobalAlignmentEstimate> fresh;
  if (est.valid) {
    latest_by_source_[local_odom::GLOBAL_ALIGNMENT_SCAN2MAP] = est;
    fresh.push_back(est);
  }
  return SelectBestLocked(est.measurement_time_unix_ns, odom_buffer, fresh);
}

GlobalAlignmentEstimate GlobalAlignmentManager::CurrentEstimate(
    int64_t reference_time_ns,
    const local_odom::SlidingWindowOdomBuffer& odom_buffer) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<GlobalAlignmentEstimate> fresh;
  if (config_.enabled() && sdmap_.enabled() && kf_.initialized() &&
      kf_.yaw_initialized() && has_last_selected_ && reference_time_ns > 0 &&
      (last_sdmap_eval_ns_ == 0 ||
       reference_time_ns - last_sdmap_eval_ns_ >= 200'000'000LL)) {
    bool corridor_ok = true;
    auto est = sdmap_.Update(reference_time_ns, odom_buffer, &last_selected_,
                             nullptr, &corridor_ok);
    sdmap_corridor_consistent_ = corridor_ok;
    last_sdmap_eval_ns_ = reference_time_ns;
    const bool rtk_fresh_fixed =
        config_.sdmap().suppress_when_rtk_fixed() && rtk_.enabled() &&
        rtk_.latest_health().fix_type() == GnssHealth::FIXED &&
        rtk_.latest_health().usable_position() &&
        latest_by_source_.count(local_odom::GLOBAL_ALIGNMENT_RTK) > 0 &&
        (reference_time_ns - latest_by_source_[local_odom::GLOBAL_ALIGNMENT_RTK]
                                 .measurement_time_unix_ns <=
         static_cast<int64_t>(std::llround(config_.source_holdover_s() * 1e9)));
    if (est.valid && !rtk_fresh_fixed) {
      latest_by_source_[local_odom::GLOBAL_ALIGNMENT_SDMAP_MATCH] = est;
      fresh.push_back(est);
    }
  }
  return SelectBestLocked(reference_time_ns, odom_buffer, fresh);
}

GlobalAlignmentEstimate GlobalAlignmentManager::SelectBestLocked(
    int64_t reference_time_ns,
    const local_odom::SlidingWindowOdomBuffer& odom_buffer,
    const std::vector<GlobalAlignmentEstimate>& fresh_observations) {
  GlobalAlignmentEstimate unavailable;
  unavailable.odom_frame = odom_frame_;
  unavailable.global_frame =
      config_.scan2map().enabled()
          ? config_.scan2map().global_frame()
          : (config_.rtk().enabled()
                 ? config_.rtk().global_frame()
                 : (config_.sdmap().enabled() ? config_.sdmap().global_frame()
                                              : "global"));
  unavailable.odom_session = "uninitialized";
  unavailable.diagnostic_only = diagnostic_only_;
  unavailable.measurement_time_unix_ns = reference_time_ns;

  local_odom::OdomSample latest_odom;
  if (!odom_buffer.Latest(&latest_odom)) {
    unavailable.reason = "waiting_for_odom";
    return unavailable;
  }
  unavailable.odom_session = latest_odom.producer_session;
  unavailable.odom_generation = latest_odom.generation;
  if (reference_time_ns <= 0) {
    reference_time_ns = latest_odom.measurement_time_unix_ns;
    unavailable.measurement_time_unix_ns = reference_time_ns;
  }

  const int64_t holdover_ns =
      static_cast<int64_t>(std::llround(config_.source_holdover_s() * 1e9));

  const GlobalAlignmentEstimate* top_candidate = nullptr;
  for (const auto src : priority_order_) {
    // The current SDMap matcher derives its pose and segment selection from
    // this filter's prior or from the same GNSS fix. It is not independent
    // evidence and must not be fed back as a Kalman observation.
    if (config_.kalman().enable_kalman_fusion() &&
        src == local_odom::GLOBAL_ALIGNMENT_SDMAP_MATCH) {
      continue;
    }
    const auto it = latest_by_source_.find(src);
    if (it == latest_by_source_.end() || !it->second.valid) continue;
    const auto& cand = it->second;
    if (cand.odom_session != latest_odom.producer_session ||
        cand.odom_generation != latest_odom.generation) {
      continue;
    }
    if (reference_time_ns - cand.measurement_time_unix_ns > holdover_ns) {
      continue;
    }
    top_candidate = &cand;
    break;
  }

  if (top_candidate == nullptr) {
    if (config_.kalman().enable_kalman_fusion() && kf_.initialized()) {
      GlobalAlignmentEstimate coasting;
      if (kf_.PredictEstimate(latest_odom, &coasting)) {
        coasting.source_type = has_last_selected_
                                   ? last_selected_.source_type
                                   : local_odom::GLOBAL_ALIGNMENT_NONE;
        coasting.sdmap_corridor_consistent = sdmap_corridor_consistent_;
        coasting.valid = (kf_.health_state() != GlobalAlignmentHealth::LOST);
        has_last_selected_ = true;
        last_selected_ = coasting;
        return coasting;
      }
    }
    unavailable.reason = "no_fresh_valid_global_alignment";
    return unavailable;
  }

  GlobalAlignmentEstimate chosen = *top_candidate;

  if (config_.kalman().enable_kalman_fusion()) {
    const bool frame_switch =
        kf_.initialized() && !config_.kalman().allow_cross_frame_fusion() &&
        top_candidate->global_frame != kf_.active_global_frame();

    bool updated = false;
    if (!kf_.initialized() || frame_switch) {
      updated = kf_.Update(*top_candidate, frame_switch, &chosen);
    }

    if (!fresh_observations.empty()) {
      for (const auto& obs : fresh_observations) {
        if (obs.source_type == local_odom::GLOBAL_ALIGNMENT_SDMAP_MATCH) {
          continue;
        }
        if (obs.odom_session != latest_odom.producer_session ||
            obs.odom_generation != latest_odom.generation) {
          continue;
        }
        if (!config_.kalman().allow_cross_frame_fusion() &&
            obs.global_frame != top_candidate->global_frame) {
          continue;
        }
        if (kf_.initialized() &&
            obs.measurement_time_unix_ns ==
                top_candidate->measurement_time_unix_ns &&
            obs.source_type == top_candidate->source_type && updated) {
          continue;
        }
        GlobalAlignmentEstimate kf_res;
        if (kf_.Update(obs, false, &kf_res)) {
          chosen = kf_res;
          updated = true;
        }
      }
    } else if (kf_.initialized() && !updated) {
      kf_.PredictEstimate(latest_odom, &chosen);
    }

    if (updated) {
      chosen.source_type = top_candidate->source_type;
      chosen.global_frame = kf_.active_global_frame();
      chosen.valid_radius_m = top_candidate->valid_radius_m;
      chosen.sdmap_corridor_consistent = sdmap_corridor_consistent_;
      if (top_candidate->global_from_odom3d.has_value()) {
        chosen.global_from_odom3d = top_candidate->global_from_odom3d;
        chosen.global_from_base = top_candidate->global_from_base;
      }
    }
  }

  bool step_jumped = false;
  if (has_last_selected_ &&
      last_selected_.odom_session == chosen.odom_session &&
      last_selected_.odom_generation == chosen.odom_generation) {
    const double step_m = std::hypot(
        chosen.global_from_odom2d.x - last_selected_.global_from_odom2d.x,
        chosen.global_from_odom2d.y - last_selected_.global_from_odom2d.y);
    const double step_yaw = std::abs(NormalizeYaw(
        chosen.global_from_odom2d.yaw - last_selected_.global_from_odom2d.yaw));
    step_jumped = step_m > config_.jump_translation_threshold_m() ||
                  step_yaw > config_.jump_yaw_threshold_rad();
  }
  chosen.jumped = chosen.jumped || step_jumped;
  has_last_selected_ = true;
  last_selected_ = chosen;
  return chosen;
}

apollo::localization::GlobalAlignmentHealth GlobalAlignmentManager::GetHealth(
    int64_t now_ns) const {
  std::lock_guard<std::mutex> lock(mutex_);
  GlobalAlignmentHealth health;
  health.set_timestamp_sec(static_cast<double>(now_ns) * 1e-9);
  health.set_state(config_.kalman().enable_kalman_fusion()
                       ? kf_.health_state()
                       : (has_last_selected_ && last_selected_.valid
                              ? GlobalAlignmentHealth::TRACKING
                              : GlobalAlignmentHealth::UNINITIALIZED));
  if (has_last_selected_) {
    health.set_global_frame(last_selected_.global_frame);
    health.set_active_source(
        local_odom::GlobalAlignmentSourceType_Name(last_selected_.source_type));
    health.set_jumped(last_selected_.jumped);
  } else {
    health.set_active_source("NONE");
  }
  if (kf_.initialized()) {
    const auto cov = kf_.covariance();
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        health.add_global_from_odom2d_cov(cov(r, c));
      }
    }
    health.set_last_nis(kf_.last_nis());
    health.set_jump_count(kf_.jump_count());
    health.set_time_since_last_accept_sec(kf_.time_since_last_accept_sec());
    health.set_dist_since_last_accept_m(kf_.dist_since_last_accept_m());
  }
  health.set_sdmap_corridor_consistent(sdmap_corridor_consistent_);
  return health;
}

apollo::localization::GnssHealth GlobalAlignmentManager::GetGnssHealth() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!rtk_.enabled()) {
    GnssHealth health;
    health.set_fix_type(GnssHealth::NONE);
    health.set_usable_position(false);
    health.set_usable_heading(false);
    return health;
  }
  auto health = rtk_.latest_health();
  if (health.has_timestamp_sec() && std::isfinite(health.timestamp_sec()) &&
      health.timestamp_sec() > 0.0 &&
      health.timestamp_sec() <
          static_cast<double>(std::numeric_limits<int64_t>::max()) * 1e-9) {
    const auto found =
        driver_diagnostics_.find(std::llround(health.timestamp_sec() * 1e9));
    if (found != driver_diagnostics_.end()) {
      for (const auto& event : found->second) {
        *health.add_driver_diagnostics() = event.second;
      }
    }
  }
  return health;
}

}  // namespace apollo::localization::global_alignment
