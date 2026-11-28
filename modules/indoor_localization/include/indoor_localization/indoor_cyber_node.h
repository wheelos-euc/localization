// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0.

#pragma once

#include <condition_variable>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "indoor_localization/indoor_alignment.h"
#include "indoor_localization/submap_relocalizer.h"
#include "indoor_localization/tiled_map.h"

#include "proto/indoor_host_config.pb.h"
#include "proto/indoor_localization_diagnostic.pb.h"
#include "wheelos_msgs/localization_msgs/localization.pb.h"
#include "wheelos_msgs/sensor_msgs/pointcloud.pb.h"
#include "wheelos_msgs/transform_msgs/transform.pb.h"

#include "cyber/cyber.h"

namespace indoor_localization {

using ::wheelos::indoor_localization::IndoorHostConfig;
using ::wheelos::indoor_localization::IndoorLocalizationDiagnostic;
using ::wheelos::indoor_localization::IndoorTransform;

class IndoorCyberNode {
 public:
  IndoorCyberNode(apollo::cyber::Node* node, const IndoorHostConfig& config,
                  map::DiagnosticRegistrationFactory registration_factory = {});
  ~IndoorCyberNode();
  IndoorCyberNode(const IndoorCyberNode&) = delete;
  IndoorCyberNode& operator=(const IndoorCyberNode&) = delete;

 private:
  using LocalizationEstimate = apollo::localization::LocalizationEstimate;
  using PointCloud = apollo::drivers::PointCloud;

  void OnOdometry(const std::shared_ptr<LocalizationEstimate>& message);
  void OnCloud(const std::shared_ptr<PointCloud>& message);
  void OnInitialPose(const std::shared_ptr<LocalizationEstimate>& message);
  void DropBufferedPairLocked(int64_t timestamp_ns,
                              const std::string& unmatched_detail);
  void ScheduleProcess(int64_t timestamp_ns);
  void ProcessingLoop();
  void TryProcess(int64_t timestamp_ns);
  void ResetTracking();
  int64_t MeasurementNs(double seconds) const;
  void PublishStatus(int64_t timestamp_ns, const std::string& status,
                     const std::string& detail);
  void PublishMatch(int64_t timestamp_ns, const MatchResult& result);
  void PublishContinuous(int64_t timestamp_ns, const MatchResult& result);
  void PublishContinuousLocked(int64_t timestamp_ns, const MatchResult& result);
  void PredictContinuous(int64_t timestamp_ns,
                         const Eigen::Isometry3d& odom_from_base);
  void PublishDiagnosticPose(int64_t timestamp_ns, const MatchResult& result);
  IndoorTransform* SetTransform(const Eigen::Isometry3d& transform,
                                IndoorTransform* output) const;

  const IndoorHostConfig config_;
  IndoorAlignment alignment_;
  std::unique_ptr<SubmapRelocalizer> submap_search_;
  std::unique_ptr<map::ScanToMapLocalizer> submap_matcher_;
  std::vector<std::unique_ptr<map::ScanToMapLocalizer>> submap_extra_matchers_;
  std::unique_ptr<TiledMap> tiled_map_;
  map::PointCloud::ConstPtr overview_cloud_;
  std::optional<TiledMap::Key> active_tile_;
  std::shared_ptr<apollo::cyber::Reader<LocalizationEstimate>> odometry_reader_;
  std::shared_ptr<apollo::cyber::Reader<LocalizationEstimate>>
      initial_pose_reader_;
  std::shared_ptr<apollo::cyber::Reader<PointCloud>> cloud_reader_;
  std::shared_ptr<apollo::cyber::Writer<IndoorLocalizationDiagnostic>> output_;
  std::shared_ptr<apollo::cyber::Writer<IndoorLocalizationDiagnostic>>
      continuous_output_;
  std::shared_ptr<apollo::cyber::Writer<LocalizationEstimate>> pose_output_;
  std::shared_ptr<apollo::cyber::Writer<apollo::transform::TransformStampeds>>
      tf_output_;
  std::mutex process_mutex_;
  std::mutex queue_mutex_;
  std::mutex output_mutex_;
  std::condition_variable process_ready_;
  std::set<int64_t> pending_process_;
  bool stopping_ = false;
  std::thread process_thread_;
  std::map<int64_t, std::shared_ptr<LocalizationEstimate>> odometry_;
  std::map<int64_t, std::shared_ptr<PointCloud>> clouds_;
  uint64_t output_sequence_ = 0;
  uint64_t scan_sequence_ = 0;
  bool seed_initialized_ = false;
  bool seed_failure_reported_ = false;
  uint32_t consecutive_registration_failures_ = 0;
  uint32_t search_retry_frames_ = 0;
  int64_t pending_seed_timestamp_ns_ = 0;
  int64_t last_continuous_timestamp_ns_ = 0;
  int64_t latest_sequenced_odom_ns_ = 0;
  uint32_t latest_odom_sequence_ = 0;
  bool odometry_epoch_fault_ = false;
  Eigen::Isometry3d pending_seed_ = Eigen::Isometry3d::Identity();
};

}  // namespace indoor_localization
