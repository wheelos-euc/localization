// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#pragma once

#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>

#include "modules/localization/proto/local_odometry.pb.h"

#include "cyber/cyber.h"

namespace apollo::localization::local_odom {

// Consumer-side helper for perception, world_model/local_map, local_planning,
// and control. Mirrors the 10-second LocalOdometryState stream in memory for
// zero-RTT exposure-time interpolation, with optional Cyber RPC fallback.
class OdomClient {
 public:
  OdomClient(int64_t history_duration_ns = 10'000'000'000,
             uint64_t maximum_interpolation_gap_ns = 100'000'000);

  bool Init(const std::shared_ptr<apollo::cyber::Node>& node,
            const std::string& odometry_topic = "/apollo/localization/odom",
            const std::string& query_service =
                "/apollo/localization/query_odom2d_pose");

  void IngestState(const LocalOdometryState& state);

  bool LatestState(LocalOdometryState* out) const;

  bool QueryOdom2dPose(int64_t time_unix_ns,
                       const std::string& producer_session, uint64_t generation,
                       QueryOdom2dPoseResponse* response) const;

  bool QueryOdom2dPoseLatestEpoch(int64_t time_unix_ns,
                                  QueryOdom2dPoseResponse* response) const;

 private:
  bool QueryLocalLocked(int64_t time_unix_ns,
                        const std::string& producer_session,
                        uint64_t generation,
                        QueryOdom2dPoseResponse* response) const;

  const int64_t history_duration_ns_;
  const uint64_t maximum_interpolation_gap_ns_;

  mutable std::mutex mutex_;
  std::deque<LocalOdometryState> states_;

  std::shared_ptr<apollo::cyber::Reader<LocalOdometryState>> reader_;
  std::shared_ptr<
      apollo::cyber::Client<QueryOdom2dPoseRequest, QueryOdom2dPoseResponse>>
      rpc_client_;
};

}  // namespace apollo::localization::local_odom
