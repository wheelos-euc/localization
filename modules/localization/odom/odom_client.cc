// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#include "modules/localization/odom/odom_client.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <memory>
#include <string>

#include <Eigen/Geometry>

#include "modules/common/math/math_utils.h"

namespace apollo::localization::local_odom {

OdomClient::OdomClient(int64_t history_duration_ns,
                       uint64_t maximum_interpolation_gap_ns)
    : history_duration_ns_(history_duration_ns),
      maximum_interpolation_gap_ns_(maximum_interpolation_gap_ns) {
  // Member initialization only.
}

bool OdomClient::Init(const std::shared_ptr<apollo::cyber::Node>& node,
                      const std::string& odometry_topic,
                      const std::string& query_service) {
  if (!node || odometry_topic.empty()) return false;
  reader_ = node->CreateReader<LocalOdometryState>(
      odometry_topic, [this](const std::shared_ptr<LocalOdometryState>& msg) {
        if (msg) IngestState(*msg);
      });
  if (!reader_) return false;
  if (!query_service.empty()) {
    rpc_client_ =
        node->CreateClient<QueryOdom2dPoseRequest, QueryOdom2dPoseResponse>(
            query_service);
  }
  return true;
}

void OdomClient::IngestState(const LocalOdometryState& state) {
  if (!state.IsInitialized() || !state.has_odom_2d_pose() ||
      state.measurement_time_unix_ns() <= 0 ||
      state.producer_session().empty() || state.generation() == 0) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!states_.empty()) {
    const auto& back = states_.back();
    if (state.producer_session() != back.producer_session() ||
        state.generation() != back.generation()) {
      states_.clear();
    } else if (state.measurement_time_unix_ns() <=
                   back.measurement_time_unix_ns() ||
               state.source_sequence() <= back.source_sequence()) {
      return;
    }
  }
  states_.push_back(state);
  const int64_t cutoff =
      state.measurement_time_unix_ns() - history_duration_ns_;
  while (states_.size() > 1 &&
         (states_.size() > 4096 ||
          states_.front().measurement_time_unix_ns() < cutoff)) {
    states_.pop_front();
  }
}

bool OdomClient::LatestState(LocalOdometryState* out) const {
  if (out == nullptr) return false;
  std::lock_guard<std::mutex> lock(mutex_);
  if (states_.empty()) return false;
  *out = states_.back();
  return true;
}

bool OdomClient::QueryLocalLocked(int64_t time_unix_ns,
                                  const std::string& producer_session,
                                  uint64_t generation,
                                  QueryOdom2dPoseResponse* response) const {
  if (states_.empty()) {
    response->set_status(RELATIVE_POSE_OUTSIDE_HISTORY);
    response->set_detail("local ODOM mirror is empty");
    return false;
  }
  const auto& back = states_.back();
  if (producer_session != back.producer_session() ||
      generation != back.generation()) {
    response->set_status(RELATIVE_POSE_EPOCH_MISMATCH);
    response->set_detail("epoch mismatch");
    return false;
  }
  if (time_unix_ns > back.measurement_time_unix_ns()) {
    response->set_status(RELATIVE_POSE_FUTURE_TIME);
    response->set_detail("query time ahead of local ODOM mirror");
    return false;
  }
  if (time_unix_ns < states_.front().measurement_time_unix_ns()) {
    response->set_status(RELATIVE_POSE_OUTSIDE_HISTORY);
    response->set_detail("query time older than local ODOM mirror");
    return false;
  }
  const auto upper =
      std::lower_bound(states_.begin(), states_.end(), time_unix_ns,
                       [](const LocalOdometryState& s, int64_t t) {
                         return s.measurement_time_unix_ns() < t;
                       });
  if (upper == states_.end()) return false;
  if (upper->measurement_time_unix_ns() == time_unix_ns) {
    response->set_status(RELATIVE_POSE_OK);
    *response->mutable_odom_2d_pose() = upper->odom_2d_pose();
    *response->mutable_orientation_odom3d_base() =
        upper->orientation_odom_base();
    response->set_position_error_bound_m(upper->position_error_bound_m());
    response->set_health(upper->health());
    response->set_stationary(upper->stationary());
    return true;
  }
  if (upper == states_.begin()) {
    response->set_status(RELATIVE_POSE_OUTSIDE_HISTORY);
    return false;
  }
  const auto lower = std::prev(upper);
  const uint64_t gap = static_cast<uint64_t>(upper->measurement_time_unix_ns() -
                                             lower->measurement_time_unix_ns());
  if (gap > maximum_interpolation_gap_ns_) {
    response->set_status(RELATIVE_POSE_GAP_TOO_LARGE);
    response->set_detail("local ODOM mirror gap exceeded limit");
    return false;
  }
  const double w =
      static_cast<double>(time_unix_ns - lower->measurement_time_unix_ns()) /
      static_cast<double>(gap);
  const auto& a = lower->odom_2d_pose();
  const auto& b = upper->odom_2d_pose();
  auto* out = response->mutable_odom_2d_pose();
  out->set_x(a.x() * (1.0 - w) + b.x() * w);
  out->set_y(a.y() * (1.0 - w) + b.y() * w);
  out->set_z(a.z() * (1.0 - w) + b.z() * w);
  out->set_heading(common::math::NormalizeAngle(
      a.heading() +
      w * common::math::NormalizeAngle(b.heading() - a.heading())));
  out->set_pitch(common::math::NormalizeAngle(
      a.pitch() + w * common::math::NormalizeAngle(b.pitch() - a.pitch())));
  out->set_roll(common::math::NormalizeAngle(
      a.roll() + w * common::math::NormalizeAngle(b.roll() - a.roll())));
  out->set_vx_flu(a.vx_flu() * (1.0 - w) + b.vx_flu() * w);
  out->set_vy_flu(a.vy_flu() * (1.0 - w) + b.vy_flu() * w);
  out->set_wz_base(a.wz_base() * (1.0 - w) + b.wz_base() * w);
  out->set_ax_flu(a.ax_flu() * (1.0 - w) + b.ax_flu() * w);

  const Eigen::Quaterniond q_lo(
      lower->orientation_odom_base().qw(), lower->orientation_odom_base().qx(),
      lower->orientation_odom_base().qy(), lower->orientation_odom_base().qz());
  const Eigen::Quaterniond q_hi(
      upper->orientation_odom_base().qw(), upper->orientation_odom_base().qx(),
      upper->orientation_odom_base().qy(), upper->orientation_odom_base().qz());
  const Eigen::Quaterniond q = q_lo.slerp(w, q_hi).normalized();
  auto* oq = response->mutable_orientation_odom3d_base();
  oq->set_qx(q.x());
  oq->set_qy(q.y());
  oq->set_qz(q.z());
  oq->set_qw(q.w());

  response->set_position_error_bound_m(std::max(
      lower->position_error_bound_m(), upper->position_error_bound_m()));
  response->set_health(lower->health());
  response->set_stationary(lower->stationary() && upper->stationary());
  response->set_status(RELATIVE_POSE_OK);
  return true;
}

bool OdomClient::QueryOdom2dPose(int64_t time_unix_ns,
                                 const std::string& producer_session,
                                 uint64_t generation,
                                 QueryOdom2dPoseResponse* response) const {
  if (response == nullptr || time_unix_ns <= 0 || producer_session.empty() ||
      generation == 0) {
    return false;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (QueryLocalLocked(time_unix_ns, producer_session, generation,
                         response)) {
      return true;
    }
  }
  if (!rpc_client_) return false;
  auto request = std::make_shared<QueryOdom2dPoseRequest>();
  request->set_time_unix_ns(time_unix_ns);
  request->set_producer_session(producer_session);
  request->set_generation(generation);
  auto rpc_res = rpc_client_->SendRequest(request);
  if (!rpc_res) return false;
  *response = *rpc_res;
  return response->status() == RELATIVE_POSE_OK;
}

bool OdomClient::QueryOdom2dPoseLatestEpoch(
    int64_t time_unix_ns, QueryOdom2dPoseResponse* response) const {
  std::string session;
  uint64_t generation = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (states_.empty()) return false;
    session = states_.back().producer_session();
    generation = states_.back().generation();
  }
  return QueryOdom2dPose(time_unix_ns, session, generation, response);
}

}  // namespace apollo::localization::local_odom
