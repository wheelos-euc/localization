// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#pragma once

#include <cmath>
#include <cstdint>
#include <string>

#include "modules/localization/proto/local_odometry.pb.h"
#include "modules/localization/proto/localization_health.pb.h"

#include "modules/localization/odom/sliding_window_odom_buffer.h"

namespace apollo::localization::local_odom {

// Policy controlling whether degraded-but-continuous local ODOM states (e.g.,
// tunnel Wheel+NHC fallback or >0.3 deg yaw-alignment warning) are admitted as
// HEALTHY by downstream local_map/local_planning gates that require HEALTHY.
struct OdomAdapterPolicy {
  bool admit_wheel_nhc_fallback = false;
  bool admit_calibration_warning = false;
};

// Isomorphic pure-C++ bridge helpers for world_model/local_map and
// planning/local_planning without creating reverse Bazel dependencies on those
// downstream packages.
//
// Target contract requirements verified against:
// - pkgs/world_model/modules/world_model/local_map/{local_scene.h,lane_types.h}
// - pkgs/planning/modules/local_planning/planning_context/input_contract.h

inline bool IsHealthyForLocalMap(LocalOdometryHealth health,
                                 const OdomAdapterPolicy& policy = {}) {
  switch (health) {
    case ODOM_HEALTHY:
    case ODOM_ZUPT_LOCKED:
      return true;
    case ODOM_LIDAR_DEGRADED_WHEEL_NHC:
      return policy.admit_wheel_nhc_fallback;
    case ODOM_CALIBRATION_WARNING:
      return policy.admit_calibration_warning;
    case ODOM_UNINITIALIZED:
    case ODOM_FAULTED:
    default:
      return false;
  }
}

template <typename SceneSourceT, typename SceneHealthEnum>
bool ToWorldModelSceneSource(const LocalOdometryState& state, SceneSourceT* out,
                             const OdomAdapterPolicy& policy = {}) {
  if (out == nullptr || !state.IsInitialized() ||
      state.producer_session().empty() || state.generation() == 0 ||
      state.source_sequence() == 0) {
    return false;
  }
  out->frame_id = state.odom_frame();
  out->clock_id = state.has_clock_id() ? state.clock_id() : "unix";
  out->session = state.producer_session();
  out->generation = state.generation();
  out->sequence = state.source_sequence();
  out->measurement_time =
      static_cast<double>(state.measurement_time_unix_ns()) * 1e-9;
  out->publication_time =
      static_cast<double>(state.publish_time_unix_ns()) * 1e-9;
  out->valid_until =
      state.has_valid_until_unix_ns()
          ? static_cast<double>(state.valid_until_unix_ns()) * 1e-9
          : (out->publication_time + 0.1);
  out->health = IsHealthyForLocalMap(state.health(), policy)
                    ? SceneHealthEnum::HEALTHY
                    : SceneHealthEnum::INVALID;
  return out->health == SceneHealthEnum::HEALTHY;
}

template <typename RelativePoseT>
bool ToWorldModelRelativePose(const LocalOdometryState& state,
                              RelativePoseT* out) {
  if (out == nullptr || !state.has_odom_2d_pose()) return false;
  const auto& p = state.odom_2d_pose();
  if (!std::isfinite(p.x()) || !std::isfinite(p.y()) ||
      !std::isfinite(p.heading())) {
    return false;
  }
  out->time = static_cast<double>(state.measurement_time_unix_ns()) * 1e-9;
  out->x = p.x();
  out->y = p.y();
  out->heading = p.heading();
  out->position_error = state.has_position_error_bound_m()
                            ? state.position_error_bound_m()
                            : 0.05;
  return true;
}

template <typename RelativePoseT>
bool ToWorldModelRelativePose(int64_t time_unix_ns,
                              const Odom2dQueryResult& query,
                              RelativePoseT* out) {
  if (out == nullptr || query.status != RELATIVE_POSE_OK) return false;
  out->time = static_cast<double>(time_unix_ns) * 1e-9;
  out->x = query.odom_2d.x;
  out->y = query.odom_2d.y;
  out->heading = query.odom_2d.heading;
  out->position_error = query.position_error_bound_m;
  return true;
}

template <typename SourceStampT, typename InputHealthEnum>
bool ToPlanningSourceStamp(const LocalOdometryState& state, SourceStampT* out,
                           const OdomAdapterPolicy& policy = {}) {
  if (out == nullptr || !state.IsInitialized() ||
      state.producer_session().empty() || state.generation() == 0 ||
      state.source_sequence() == 0) {
    return false;
  }
  out->frame_id = state.odom_frame();
  out->clock_id = state.has_clock_id() ? state.clock_id() : "unix";
  out->epoch.producer_session = state.producer_session();
  out->epoch.generation = state.generation();
  out->sequence = state.source_sequence();
  out->measurement_time =
      static_cast<double>(state.measurement_time_unix_ns()) * 1e-9;
  out->publication_time =
      static_cast<double>(state.publish_time_unix_ns()) * 1e-9;
  out->valid_until =
      state.has_valid_until_unix_ns()
          ? static_cast<double>(state.valid_until_unix_ns()) * 1e-9
          : (out->publication_time + 0.1);
  switch (state.health()) {
    case ODOM_HEALTHY:
    case ODOM_ZUPT_LOCKED:
      out->health = InputHealthEnum::HEALTHY;
      break;
    case ODOM_LIDAR_DEGRADED_WHEEL_NHC:
      out->health = policy.admit_wheel_nhc_fallback ? InputHealthEnum::HEALTHY
                                                    : InputHealthEnum::DEGRADED;
      break;
    case ODOM_CALIBRATION_WARNING:
      out->health = policy.admit_calibration_warning
                        ? InputHealthEnum::HEALTHY
                        : InputHealthEnum::DEGRADED;
      break;
    case ODOM_FAULTED:
      out->health = InputHealthEnum::INVALID;
      break;
    case ODOM_UNINITIALIZED:
    default:
      out->health = InputHealthEnum::UNKNOWN;
      break;
  }
  return out->health != InputHealthEnum::INVALID &&
         out->health != InputHealthEnum::UNKNOWN;
}

template <typename OdometryInputT, typename InputHealthEnum>
bool ToPlanningOdometryInput(const LocalOdometryState& state,
                             OdometryInputT* out,
                             const OdomAdapterPolicy& policy = {}) {
  if (out == nullptr || !state.has_odom_2d_pose()) return false;
  if (!ToPlanningSourceStamp<decltype(out->stamp), InputHealthEnum>(
          state, &out->stamp, policy)) {
    return false;
  }
  const auto& p = state.odom_2d_pose();
  out->x = p.x();
  out->y = p.y();
  out->heading = p.heading();
  out->speed_mps = p.vx_flu();
  return std::isfinite(out->x) && std::isfinite(out->y) &&
         std::isfinite(out->heading) && std::isfinite(out->speed_mps);
}

// Pure stateless health/alignment summary helpers for downstream local_map
// (near-field reference lock on jump) and local_planning (speed limit / MRM).
struct GlobalAlignmentJumpSummary {
  bool valid = false;
  bool jumped = false;
  bool coasting = false;
  bool lost = false;
  double dist_since_last_accept_m = 0.0;
  bool sdmap_corridor_consistent = true;
};

inline bool IsOdomHealthAcceptable(
    const apollo::localization::OdomHealth& health,
    const OdomAdapterPolicy& policy = {}) {
  switch (health.level()) {
    case apollo::localization::OdomHealth::OK:
      return true;
    case apollo::localization::OdomHealth::DEGRADED:
      return policy.admit_wheel_nhc_fallback;
    case apollo::localization::OdomHealth::INITIALIZING:
    case apollo::localization::OdomHealth::INVALID:
    default:
      return false;
  }
}

inline GlobalAlignmentJumpSummary SummarizeGlobalAlignmentHealth(
    const apollo::localization::GlobalAlignmentHealth& health) {
  GlobalAlignmentJumpSummary summary;
  summary.valid = health.state() !=
                  apollo::localization::GlobalAlignmentHealth::UNINITIALIZED;
  summary.jumped = health.jumped();
  summary.coasting =
      health.state() == apollo::localization::GlobalAlignmentHealth::COASTING;
  summary.lost =
      health.state() == apollo::localization::GlobalAlignmentHealth::LOST;
  summary.dist_since_last_accept_m = health.dist_since_last_accept_m();
  summary.sdmap_corridor_consistent = health.sdmap_corridor_consistent();
  return summary;
}

}  // namespace apollo::localization::local_odom
