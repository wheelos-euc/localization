// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <Eigen/Geometry>

#include "modules/localization/proto/local_odometry.pb.h"
#include "modules/localization/proto/localization_config.pb.h"
#include "modules/localization/proto/localization_health.pb.h"
#include "modules/localization/proto/vanjee_imu_wire.pb.h"
#include "wheelos_msgs/chassis_msgs/chassis.pb.h"
#include "wheelos_msgs/localization_msgs/imu.pb.h"
#include "wheelos_msgs/localization_msgs/localization.pb.h"
#include "wheelos_msgs/sensor_msgs/gnss_best_pose.pb.h"
#include "wheelos_msgs/sensor_msgs/gnss.pb.h"
#include "wheelos_msgs/sensor_msgs/heading.pb.h"
#include "wheelos_msgs/sensor_msgs/imu.pb.h"
#include "wheelos_msgs/sensor_msgs/pointcloud.pb.h"

#include "cyber/component/component.h"
#include "cyber/message/raw_message.h"
#include "modules/localization/global_alignment/global_alignment_manager.h"
#include "modules/localization/odom/fast_lio2/chassis_wheel_adapter.h"
#include "modules/localization/odom/fast_lio2/fast_lio2_wheel_estimator.h"
#include "modules/localization/odom/sliding_window_odom_buffer.h"
#include "modules/transform/transform_broadcaster.h"

namespace apollo::localization::local_odom {

// Single in-process mapless localization owner with two strictly isolated
// layers:
// 1. ODOM layer (worker_thread_): FAST-LIO2 + Wheel IEKF + 10s
//    SlidingWindowOdomBuffer publishing continuous 100Hz+ ODOM2D & RPCs.
// 2. GlobalAlignment bypass layer (global_worker_thread_): read-only RTK,
//    Scan2Map, and SDMapMatch sources unified behind GlobalAlignmentManager.
class LocalizationComponent final : public cyber::Component<> {
 public:
  LocalizationComponent() = default;
  ~LocalizationComponent() override;

  bool Init() override;

 private:
  struct PendingScanAlignment {
    OdomSample odom_at_scan;
    scan2map::map::PointCloud::ConstPtr deskewed_scan_base;
    uint64_t scan_sequence = 0;
  };

  void Clear();
  void OnRawImu(const std::shared_ptr<drivers::gnss::Imu>& msg);
  void OnCorrectedImu(const std::shared_ptr<CorrectedImu>& msg);
  void OnVanjeeImu(const std::shared_ptr<cyber::message::RawMessage>& msg);
  void OnPointCloud(const std::shared_ptr<drivers::PointCloud>& msg);
  void OnChassis(const std::shared_ptr<canbus::Chassis>& msg);
  void OnGnss(const std::shared_ptr<drivers::gnss::GnssBestPose>& msg);
  void OnHeading(const std::shared_ptr<drivers::gnss::Heading>& msg);
  void OnGnssDiagnostics(
      const std::shared_ptr<drivers::gnss::GnssDiagnostics>& msg);
  void OnScan2MapInitialPose(const std::shared_ptr<LocalizationEstimate>& msg);
  void EnqueueImu(const fast_lio2::FastLioImuSample& sample);
  void EnqueueScanForGlobalAlignment(const fast_lio2::L1OdomEstimate& l1);
  void WorkerLoop();
  void GlobalAlignmentLoop();
  void HandleCommittedSample(const OdomSample& sample, int64_t receive_ns);
  void PublishGlobalAlignment(
      const global_alignment::GlobalAlignmentEstimate& est);
  void PublishStatus(bool accepted, const std::string& reason,
                     const OdomSample* sample,
                     const fast_lio2::L1OdomEstimate* l1);

  LocalizationConfig config_;
  std::string producer_session_;
  uint64_t generation_ = 1;
  std::string imu_frame_;
  std::string lidar_frame_;
  Eigen::Isometry3d imu_from_base_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d imu_from_lidar_ = Eigen::Isometry3d::Identity();

  std::unique_ptr<fast_lio2::FastLio2WheelEstimator> estimator_;
  std::unique_ptr<SlidingWindowOdomBuffer> buffer_;
  std::unique_ptr<global_alignment::GlobalAlignmentManager> global_manager_;

  std::shared_ptr<cyber::Reader<drivers::gnss::Imu>> raw_imu_reader_;
  std::shared_ptr<cyber::Reader<CorrectedImu>> corrected_imu_reader_;
  std::shared_ptr<cyber::Reader<cyber::message::RawMessage>> vanjee_imu_reader_;
  std::shared_ptr<cyber::Reader<drivers::PointCloud>> lidar_reader_;
  std::shared_ptr<cyber::Reader<canbus::Chassis>> chassis_reader_;
  std::shared_ptr<cyber::Reader<drivers::gnss::GnssBestPose>> gnss_reader_;
  std::shared_ptr<cyber::Reader<drivers::gnss::Heading>> heading_reader_;
  std::shared_ptr<cyber::Reader<drivers::gnss::GnssDiagnostics>>
      gnss_diagnostics_reader_;
  std::shared_ptr<cyber::Reader<LocalizationEstimate>> scan2map_seed_reader_;

  std::shared_ptr<cyber::Writer<LocalOdometryState>> odometry_writer_;
  std::shared_ptr<cyber::Writer<LocalizationEstimate>> pose_writer_;
  std::shared_ptr<cyber::Writer<LocalOdometryStatus>> status_writer_;
  std::shared_ptr<cyber::Writer<OdomHealth>> odom_health_writer_;
  std::shared_ptr<cyber::Writer<GlobalAlignment>> global_alignment_writer_;
  std::shared_ptr<cyber::Writer<GlobalAlignmentHealth>>
      global_alignment_health_writer_;
  std::shared_ptr<cyber::Writer<GnssHealth>> gnss_health_writer_;
  std::shared_ptr<cyber::Writer<Scan2MapDiagnostic>> scan2map_diag_writer_;
  std::shared_ptr<
      cyber::Service<QueryOdom2dPoseRequest, QueryOdom2dPoseResponse>>
      query_odom2d_service_;
  std::shared_ptr<
      cyber::Service<GetRelativePoseRequest, GetRelativePoseResponse>>
      get_relative_pose_service_;
  std::unique_ptr<transform::TransformBroadcaster> broadcaster_;

  std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  std::deque<fast_lio2::FastLioImuSample> imu_queue_;
  std::deque<fast_lio2::WheelSample> wheel_queue_;
  std::deque<fast_lio2::FastLioPointCloudFrame> cloud_queue_;
  std::thread worker_thread_;

  std::mutex global_mutex_;
  std::condition_variable global_cv_;
  std::deque<drivers::gnss::GnssBestPose> global_gnss_queue_;
  std::deque<drivers::gnss::Heading> global_heading_queue_;
  std::deque<drivers::gnss::GnssDiagnostics> global_diagnostics_queue_;
  std::deque<PendingScanAlignment> global_scan_queue_;
  std::thread global_worker_thread_;

  std::atomic<bool> running_{false};

  std::atomic<uint64_t> imu_seq_{0};
  std::atomic<uint64_t> wheel_seq_{0};
  std::atomic<uint64_t> lidar_seq_{0};
  uint32_t localization_seq_ = 0;
  int64_t last_published_time_ns_ = 0;
};

CYBER_REGISTER_COMPONENT(LocalizationComponent)

}  // namespace apollo::localization::local_odom
