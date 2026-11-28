// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0.

#include "indoor_localization/indoor_cyber_node.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <filesystem>  // NOLINT(build/c++17)
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <gtest/gtest.h>
#include <pcl/io/pcd_io.h>

#include "indoor_localization/sha256.h"

namespace {

using apollo::common::PointENU;
using apollo::common::Quaternion;
using apollo::cyber::ReaderConfig;
using apollo::drivers::PointCloud;
using apollo::localization::LocalizationEstimate;
using ::wheelos::indoor_localization::IndoorHostConfig;
using ::wheelos::indoor_localization::IndoorLocalizationDiagnostic;

class TemporaryDirectory {
 public:
  explicit TemporaryDirectory(std::filesystem::path path)
      : path_(std::move(path)) {}
  ~TemporaryDirectory() {
    std::error_code error;
    std::filesystem::remove_all(path_, error);
  }

 private:
  std::filesystem::path path_;
};

void AddRoomFace(double x, double y, double z,
                 pcl::PointCloud<pcl::PointXYZ>* map, PointCloud* scan) {
  pcl::PointXYZ point;
  point.x = static_cast<float>(x);
  point.y = static_cast<float>(y);
  point.z = static_cast<float>(z);
  map->push_back(point);
  auto* output = scan->add_point();
  output->set_x(x);
  output->set_y(y);
  output->set_z(z);
}

pcl::PointCloud<pcl::PointXYZ> RoomMap(PointCloud* scan) {
  pcl::PointCloud<pcl::PointXYZ> map;
  for (int i = -10; i <= 10; ++i) {
    for (int j = -10; j <= 10; ++j) {
      const double x = i * 0.2;
      const double y = j * 0.2;
      AddRoomFace(x, y, 0.0, &map, scan);
      AddRoomFace(x, y, 3.0, &map, scan);
      AddRoomFace(-2.0, y, 1.5 + i * 0.15, &map, scan);
      AddRoomFace(2.0, y, 1.5 + i * 0.15, &map, scan);
      AddRoomFace(x, -2.0, 1.5 + j * 0.15, &map, scan);
      AddRoomFace(x, 2.0, 1.5 + j * 0.15, &map, scan);
    }
  }
  return map;
}

class IndoorCyberNodeTest : public ::testing::TestWithParam<int> {
 protected:
  static void SetUpTestSuite() {
    ASSERT_TRUE(apollo::cyber::Init("indoor_cyber_node_test"));
  }
};

struct BlockingBackendState {
  std::mutex mutex;
  std::condition_variable changed;
  size_t calls = 0;
  bool block = false;
  bool entered = false;
  bool release = false;
};

class BlockingBackend
    : public indoor_localization::map::DiagnosticRegistrationBackend {
 public:
  explicit BlockingBackend(std::shared_ptr<BlockingBackendState> state)
      : state_(std::move(state)) {}
  bool Prepare(indoor_localization::map::PointCloud::ConstPtr,
               std::string*) override {
    return true;
  }
  indoor_localization::map::DiagnosticRegistrationResult Align(
      indoor_localization::map::PointCloud::ConstPtr,
      const Eigen::Isometry3d& initial) override {
    std::unique_lock<std::mutex> lock(state_->mutex);
    ++state_->calls;
    if (state_->block) {
      state_->entered = true;
      state_->changed.notify_all();
      state_->changed.wait(lock, [&] { return state_->release; });
    }
    indoor_localization::map::DiagnosticRegistrationResult result;
    result.converged = true;
    result.iterations = 1;
    result.map_from_cloud = initial;
    return result;
  }

 private:
  std::shared_ptr<BlockingBackendState> state_;
};

TEST_P(IndoorCyberNodeTest, PublishesDiagnosticAlignmentFromPairedInputs) {
  const std::string suffix =
      std::to_string(apollo::cyber::Time::Now().ToNanosecond());
  const std::string channel_suffix = "/" + suffix;
  const auto temporary_directory =
      std::filesystem::temp_directory_path() / ("indoor_node_test_" + suffix);
  ASSERT_TRUE(std::filesystem::create_directory(temporary_directory));
  TemporaryDirectory cleanup(temporary_directory);
  const auto map_path = temporary_directory / "map.pcd";

  PointCloud scan;
  auto map = RoomMap(&scan);
  ASSERT_EQ(pcl::io::savePCDFileBinary(map_path.string(), map), 0);

  auto node = apollo::cyber::CreateNode("indoor_node_test_" + suffix);
  ASSERT_NE(node, nullptr);
  std::mutex result_mutex;
  std::condition_variable result_ready;
  std::vector<IndoorLocalizationDiagnostic> results;
  std::vector<IndoorLocalizationDiagnostic> continuous_results;
  std::vector<LocalizationEstimate> diagnostic_poses;
  std::vector<apollo::transform::TransformStampeds> diagnostic_transforms;
  ReaderConfig output_reader_config;
  output_reader_config.channel_name =
      "/apollo/test/indoor_diagnostic" + channel_suffix;
  output_reader_config.pending_queue_size = 2;
  auto output_reader = node->CreateReader<IndoorLocalizationDiagnostic>(
      output_reader_config, [&](const auto& message) {
        std::lock_guard<std::mutex> lock(result_mutex);
        results.push_back(*message);
        result_ready.notify_one();
      });
  ASSERT_NE(output_reader, nullptr);

  IndoorHostConfig config;
  config.set_odometry_topic("/apollo/test/indoor_pose" + channel_suffix);
  config.set_registered_cloud_topic("/apollo/test/indoor_cloud" +
                                    channel_suffix);
  config.set_output_topic(output_reader_config.channel_name);
  config.set_map_pcd(map_path.string());
  config.set_map_sha256(indoor_localization::Sha256File(map_path.string()));
  config.set_map_id("cyber-test-room");
  config.set_map_version("test-v1");
  config.set_map_frame("indoor_map");
  config.set_odometry_frame("map");
  config.set_base_frame("imu");
  config.set_odometry_session("test-session");
  config.set_odometry_generation(1);
  config.set_odometry_clock_domain("unix");
  config.set_recorded_input(GetParam() != 12);
  config.set_maximum_measurement_age_ms(GetParam() == 12 ? 2000 : 1000);
  config.set_scan_voxel_size_m(0.1);
  config.set_normal_neighbors(15);
  config.set_minimum_correspondences(100);
  config.set_minimum_overlap(0.3);
  config.set_maximum_rmse_m(0.2);
  config.set_maximum_correction_translation_m(1.0);
  config.set_maximum_correction_rotation_rad(0.2);
  config.set_local_window_radius_m(10.0);
  config.set_window_cell_size_m(20.0);
  config.set_maximum_cached_windows(2);
  config.set_maximum_scan_points(10000);
  config.set_maximum_pending_pairs(2);
  if (GetParam() == 1 || GetParam() == 2)
    config.set_initial_pose_topic("/apollo/test/indoor_initial_pose" +
                                  channel_suffix);
  std::shared_ptr<apollo::cyber::Reader<LocalizationEstimate>> pose_reader;
  std::shared_ptr<apollo::cyber::Reader<apollo::transform::TransformStampeds>>
      tf_reader;
  if (GetParam() == 1 || GetParam() == 10) {
    config.set_enable_icp_profiling(true);
    config.set_diagnostic_pose_topic(
        "/apollo/localization/indoor_localization/diagnostic/pose" +
        channel_suffix);
    config.set_diagnostic_tf_topic(
        "/apollo/localization/indoor_localization/diagnostic/tf" +
        channel_suffix);
    pose_reader = node->CreateReader<LocalizationEstimate>(
        config.diagnostic_pose_topic(), [&](const auto& message) {
          std::lock_guard<std::mutex> lock(result_mutex);
          diagnostic_poses.push_back(*message);
          result_ready.notify_one();
        });
    tf_reader = node->CreateReader<apollo::transform::TransformStampeds>(
        config.diagnostic_tf_topic(), [&](const auto& message) {
          std::lock_guard<std::mutex> lock(result_mutex);
          diagnostic_transforms.push_back(*message);
          result_ready.notify_one();
        });
    ASSERT_NE(pose_reader, nullptr);
    ASSERT_NE(tf_reader, nullptr);
  }
  if (GetParam() == 6) {
    config.set_enable_small_gicp(true);
    config.set_small_gicp_threads(2);
  }
  std::shared_ptr<apollo::cyber::Reader<IndoorLocalizationDiagnostic>>
      continuous_reader;
  if (GetParam() == 7 || GetParam() == 9 || GetParam() == 10 ||
      GetParam() == 11 || GetParam() == 12) {
    config.set_diagnostic_continuous_topic(
        "/apollo/localization/indoor_localization/diagnostic/continuous" +
        channel_suffix);
    config.set_maximum_prediction_age_ms(500);
    config.set_maximum_pending_pairs(GetParam() == 11 ? 2 : 4);
    continuous_reader = node->CreateReader<IndoorLocalizationDiagnostic>(
        config.diagnostic_continuous_topic(), [&](const auto& message) {
          std::lock_guard<std::mutex> lock(result_mutex);
          continuous_results.push_back(*message);
          result_ready.notify_one();
        });
    ASSERT_NE(continuous_reader, nullptr);
  }

  const double measurement_time = apollo::cyber::Time::Now().ToSecond();
  config.set_seed_timestamp_ns(std::llround(measurement_time * 1e9));
  config.set_seed_x(0.15);
  config.set_seed_y(0.0);
  config.set_seed_z(0.0);
  config.set_seed_qx(0.0);
  config.set_seed_qy(0.0);
  config.set_seed_qz(0.0);
  config.set_seed_qw(1.0);

  if (GetParam() == 3 || GetParam() == 5 || GetParam() == 8 ||
      GetParam() == 13) {
    auto* region = config.mutable_regional_search();
    const auto set_point = [](auto* point, double x, double y, double z) {
      point->set_x(x);
      point->set_y(y);
      point->set_z(z);
    };
    set_point(region->mutable_field_minimum(), -7, -7, -2);
    set_point(region->mutable_field_maximum(), 7, 7, 5);
    set_point(region->mutable_observed_minimum(), -7, -7, -2);
    set_point(region->mutable_observed_maximum(), 7, 7, 5);
    set_point(region->mutable_search_minimum(), -0.5, -0.5, -0.3);
    set_point(region->mutable_search_maximum(), 0.5, 0.5, 0.3);
    region->set_yaw_minimum_rad(-0.15);
    region->set_yaw_maximum_rad(0.15);
    region->set_tilt_qx(0);
    region->set_tilt_qy(0);
    region->set_tilt_qz(0);
    region->set_tilt_qw(1);
    region->set_field_resolution_m(0.5);
    region->set_distance_sigma_m(1.0);
    region->set_inlier_distance_m(1.5);
    config.set_relocalization_failure_limit(2);
    if (GetParam() == 8 || GetParam() == 13) {
      set_point(region->mutable_search_minimum(), -0.01, -0.01, -0.01);
      set_point(region->mutable_search_maximum(),
                GetParam() == 13 ? 1.01 : 0.01, 0.01, 0.01);
      region->set_yaw_minimum_rad(-0.001);
      region->set_yaw_maximum_rad(0.001);
      auto* submap = config.mutable_submap_search();
      set_point(submap->mutable_translation_step_m(), 1, 1, 1);
      submap->set_yaw_step_rad(0.1);
      submap->set_maximum_grid_poses(10);
      submap->set_grid_poses_per_scan(GetParam() == 13 ? 2 : 1);
      submap->set_coarse_points(500);
      submap->set_minimum_coarse_points(100);
      submap->set_maximum_coarse_range_m(20);
      submap->set_coarse_minimum_overlap(0.4);
      submap->set_minimum_observed_fraction(0.8);
      submap->set_maximum_candidates(2);
      submap->set_candidate_distance_m(GetParam() == 13 ? 0.5 : 1);
      submap->set_candidate_yaw_rad(0.2);
      submap->set_minimum_scans(3);
      submap->set_minimum_duration_sec(0.15);
      submap->set_maximum_duration_sec(2);
      submap->set_minimum_translation_m(0.1);
      submap->set_minimum_rotation_rad(0);
      submap->set_voxel_size_m(0.1);
      submap->set_maximum_scan_points(2500);
      submap->set_maximum_submap_points(9000);
      submap->set_high_overlap(0.5);
      submap->set_low_overlap(0.3);
      submap->set_minimum_overlap_gap(0.05);
      submap->set_verification_workers(GetParam() == 13 ? 1 : 2);
    }
    if (GetParam() == 5) {
      config.set_maximum_correction_translation_m(0.000001);
      config.set_maximum_correction_rotation_rad(0.000001);
      config.set_relocalization_retry_interval_frames(2);
    }
  }
  if (GetParam() == 4) {
    const auto tiles = temporary_directory / "tiles";
    std::string error;
    ASSERT_TRUE(indoor_localization::BuildTiledMap(
        map_path.string(), tiles.string(), 50.0, 0.1, &error))
        << error;
    const auto overview = tiles / "overview.pcd";
    const auto manifest = tiles / "manifest.txt";
    config.set_map_pcd(overview.string());
    config.set_map_sha256(indoor_localization::Sha256File(overview.string()));
    config.set_window_cell_size_m(5.0);
    auto* tile_config = config.mutable_tile_map();
    tile_config->set_manifest_path(manifest.string());
    tile_config->set_manifest_sha256(
        indoor_localization::Sha256File(manifest.string()));
    tile_config->set_maximum_snapshot_points(10000);
  }
  if (GetParam() == 1 || GetParam() == 2 || GetParam() == 3 ||
      GetParam() == 5 || GetParam() == 8 || GetParam() == 13) {
    config.clear_seed_timestamp_ns();
    config.clear_seed_x();
    config.clear_seed_y();
    config.clear_seed_z();
    config.clear_seed_qx();
    config.clear_seed_qy();
    config.clear_seed_qz();
    config.clear_seed_qw();
  } else if (GetParam() == 0) {
    auto incomplete = config;
    incomplete.clear_seed_x();
    EXPECT_THROW(indoor_localization::IndoorCyberNode(node.get(), incomplete),
                 std::invalid_argument);
    auto stride = config;
    stride.set_stride_topic("/not-yet-supported");
    EXPECT_THROW(indoor_localization::IndoorCyberNode(node.get(), stride),
                 std::invalid_argument);
    auto invalid_threads = config;
    invalid_threads.set_enable_small_gicp(true);
    invalid_threads.set_small_gicp_threads(0);
    EXPECT_THROW(
        indoor_localization::IndoorCyberNode(node.get(), invalid_threads),
        std::invalid_argument);
    auto invalid_condition = config;
    invalid_condition.set_quality_full_weight_condition_ratio(1.1);
    EXPECT_THROW(
        indoor_localization::IndoorCyberNode(node.get(), invalid_condition),
        std::invalid_argument);
    auto production_topic = config;
    production_topic.set_diagnostic_pose_topic("/apollo/localization/pose");
    EXPECT_THROW(
        indoor_localization::IndoorCyberNode(node.get(), production_topic),
        std::invalid_argument);
    auto ground = config;
    ground.mutable_ground_constraint()->set_map_up_declared(false);
    EXPECT_THROW(indoor_localization::IndoorCyberNode(node.get(), ground),
                 std::invalid_argument);
    auto invalid_continuous = config;
    invalid_continuous.set_diagnostic_continuous_topic(
        "/apollo/localization/indoor_localization/diagnostic/continuous");
    EXPECT_THROW(
        indoor_localization::IndoorCyberNode(node.get(), invalid_continuous),
        std::invalid_argument);
  }
  auto backend_state = std::make_shared<BlockingBackendState>();
  indoor_localization::map::DiagnosticRegistrationFactory factory;
  if (GetParam() == 9 || GetParam() == 10 || GetParam() == 11 ||
      GetParam() == 12 || GetParam() == 13) {
    factory = [backend_state] {
      return std::make_unique<BlockingBackend>(backend_state);
    };
  }
  auto adapter = std::make_unique<indoor_localization::IndoorCyberNode>(
      node.get(), config, factory);
  auto pose_writer =
      node->CreateWriter<LocalizationEstimate>(config.odometry_topic());
  auto cloud_writer =
      node->CreateWriter<PointCloud>(config.registered_cloud_topic());
  std::shared_ptr<apollo::cyber::Writer<LocalizationEstimate>> seed_writer;
  if (GetParam() == 1 || GetParam() == 2)
    seed_writer =
        node->CreateWriter<LocalizationEstimate>(config.initial_pose_topic());
  ASSERT_NE(pose_writer, nullptr);
  ASSERT_NE(cloud_writer, nullptr);
  if (GetParam() == 1 || GetParam() == 2) {
    ASSERT_NE(seed_writer, nullptr);
  }

  scan.mutable_header()->set_timestamp_sec(measurement_time);
  scan.mutable_header()->set_frame_id(config.odometry_frame());
  scan.mutable_header()->set_sequence_num(1);
  scan.set_measurement_time(measurement_time);
  scan.set_frame_id(config.odometry_frame());
  scan.set_width(scan.point_size());
  scan.set_height(1);

  auto send_pair = [&](double timestamp, bool unmatched = false, double x = 0.0,
                       uint32_t sequence = 1) {
    LocalizationEstimate pose;
    pose.mutable_header()->set_timestamp_sec(timestamp);
    pose.mutable_header()->set_frame_id(config.odometry_frame());
    pose.mutable_header()->set_sequence_num(sequence);
    pose.set_measurement_time(timestamp);
    PointENU* position = pose.mutable_pose()->mutable_position();
    position->set_x(x);
    position->set_y(0.0);
    position->set_z(0.0);
    Quaternion* orientation = pose.mutable_pose()->mutable_orientation();
    orientation->set_qx(0.0);
    orientation->set_qy(0.0);
    orientation->set_qz(0.0);
    orientation->set_qw(1.0);

    PointCloud cloud = scan;
    cloud.mutable_header()->set_timestamp_sec(timestamp);
    cloud.set_measurement_time(timestamp);
    if (unmatched) {
      for (auto& point : *cloud.mutable_point()) point.set_x(point.x() + 100);
    }
    EXPECT_TRUE(pose_writer->Write(pose));
    EXPECT_TRUE(cloud_writer->Write(cloud));
  };
  if (GetParam() == 13) {
    {
      std::lock_guard<std::mutex> lock(backend_state->mutex);
      backend_state->block = true;
    }
    for (int i = 0; i < 2; ++i) {
      send_pair(measurement_time + i * 0.1, false, 0.1 * i, 10 + i);
      std::unique_lock<std::mutex> lock(result_mutex);
      ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return results.size() > static_cast<size_t>(i);
      }));
      ASSERT_EQ(results.back().status(), "relocalization_waiting_for_motion")
          << results.back().detail();
      ASSERT_NE(results.back().detail().find("candidates=2"),
                std::string::npos);
    }
    send_pair(measurement_time + 0.2, false, 0.2, 12);
    bool entered;
    {
      std::unique_lock<std::mutex> lock(backend_state->mutex);
      entered = backend_state->changed.wait_for(
          lock, std::chrono::seconds(10),
          [&] { return backend_state->entered; });
    }
    send_pair(measurement_time + 0.3, false, 0.3, 1);
    bool fault;
    {
      std::unique_lock<std::mutex> lock(result_mutex);
      fault = result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return std::any_of(results.begin(), results.end(), [](const auto& r) {
          return r.status() == "odometry_sequence_regression";
        });
      });
    }
    {
      std::lock_guard<std::mutex> lock(backend_state->mutex);
      backend_state->release = true;
    }
    backend_state->changed.notify_all();
    bool cancelled;
    {
      std::unique_lock<std::mutex> lock(result_mutex);
      cancelled = result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return std::any_of(results.begin(), results.end(), [](const auto& r) {
          return r.status() == "relocalization_verification_expired";
        });
      });
    }
    adapter.reset();
    EXPECT_TRUE(entered);
    EXPECT_TRUE(fault);
    EXPECT_TRUE(cancelled);
    {
      std::lock_guard<std::mutex> lock(backend_state->mutex);
      EXPECT_EQ(backend_state->calls, 1);
    }
    std::lock_guard<std::mutex> lock(result_mutex);
    EXPECT_FALSE(std::any_of(results.begin(), results.end(), [](const auto& r) {
      return r.status() == "diagnostic_match";
    }));
    return;
  }
  if (GetParam() == 12) {
    send_pair(measurement_time);
    {
      std::unique_lock<std::mutex> lock(result_mutex);
      ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return !results.empty() && !continuous_results.empty();
      }));
      ASSERT_EQ(results.back().status(), "diagnostic_match");
    }
    {
      std::lock_guard<std::mutex> lock(backend_state->mutex);
      backend_state->block = true;
    }
    send_pair(apollo::cyber::Time::Now().ToSecond());
    bool entered;
    {
      std::unique_lock<std::mutex> lock(backend_state->mutex);
      entered = backend_state->changed.wait_for(
          lock, std::chrono::seconds(10),
          [&] { return backend_state->entered; });
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2100));
    {
      std::lock_guard<std::mutex> lock(backend_state->mutex);
      backend_state->release = true;
    }
    backend_state->changed.notify_all();
    bool stale;
    {
      std::unique_lock<std::mutex> lock(result_mutex);
      stale = result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return std::any_of(results.begin(), results.end(), [](const auto& r) {
          return r.status() == "match_result_stale";
        });
      });
    }
    adapter.reset();
    EXPECT_TRUE(entered);
    EXPECT_TRUE(stale);
    std::lock_guard<std::mutex> lock(result_mutex);
    EXPECT_EQ(std::count_if(results.begin(), results.end(),
                            [](const auto& r) {
                              return r.status() == "diagnostic_match";
                            }),
              1);
    return;
  }
  if (GetParam() == 11) {
    send_pair(measurement_time);
    {
      std::unique_lock<std::mutex> lock(result_mutex);
      ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return !results.empty() && !continuous_results.empty();
      }));
      ASSERT_EQ(results.back().status(), "diagnostic_match");
    }
    {
      std::lock_guard<std::mutex> lock(backend_state->mutex);
      backend_state->block = true;
    }
    send_pair(measurement_time + 0.1);
    bool entered;
    {
      std::unique_lock<std::mutex> lock(backend_state->mutex);
      entered = backend_state->changed.wait_for(
          lock, std::chrono::seconds(10),
          [&] { return backend_state->entered; });
    }
    bool delivered = entered;
    for (int i = 2; i <= 4 && delivered; ++i) {
      send_pair(measurement_time + i * 0.1);
      std::unique_lock<std::mutex> lock(result_mutex);
      delivered = result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return std::any_of(
            continuous_results.begin(), continuous_results.end(),
            [&](const auto& r) {
              return r.measurement_time_ns() ==
                     std::llround((measurement_time + i * 0.1) * 1e9);
            });
      });
    }
    bool overflow;
    {
      std::unique_lock<std::mutex> lock(result_mutex);
      overflow = result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return std::any_of(results.begin(), results.end(), [](const auto& r) {
          return r.status() == "pair_queue_overflow";
        });
      });
    }
    {
      std::lock_guard<std::mutex> lock(backend_state->mutex);
      backend_state->release = true;
    }
    backend_state->changed.notify_all();
    adapter.reset();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    EXPECT_TRUE(entered);
    EXPECT_TRUE(delivered);
    EXPECT_TRUE(overflow);
    std::lock_guard<std::mutex> lock(result_mutex);
    EXPECT_EQ(std::count_if(results.begin(), results.end(),
                            [](const auto& r) {
                              return r.status() == "pair_queue_overflow";
                            }),
              1);
    const auto dropped = std::find_if(
        results.begin(), results.end(),
        [](const auto& r) { return r.status() == "pair_queue_overflow"; });
    if (dropped != results.end()) {
      EXPECT_EQ(dropped->measurement_time_ns(),
                std::llround((measurement_time + 0.2) * 1e9));
      EXPECT_EQ(dropped->detail(), "oldest queued pair was discarded");
    }
    return;
  }
  if (GetParam() == 10) {
    send_pair(measurement_time, false, 0.0, 10);
    {
      std::unique_lock<std::mutex> lock(result_mutex);
      ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return !results.empty() && !continuous_results.empty() &&
               !diagnostic_poses.empty() && !diagnostic_transforms.empty();
      }));
      ASSERT_EQ(results.back().status(), "diagnostic_match");
    }
    send_pair(measurement_time - 0.1, false, 0.0, 1);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    {
      std::lock_guard<std::mutex> lock(backend_state->mutex);
      backend_state->block = true;
    }
    send_pair(measurement_time + 0.1, false, 0.1, 11);
    bool entered;
    {
      std::unique_lock<std::mutex> lock(backend_state->mutex);
      entered = backend_state->changed.wait_for(
          lock, std::chrono::seconds(10),
          [&] { return backend_state->entered; });
    }
    send_pair(measurement_time + 0.2, false, 0.2, 12);
    {
      std::unique_lock<std::mutex> lock(result_mutex);
      EXPECT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return std::any_of(
            continuous_results.begin(), continuous_results.end(),
            [&](const auto& r) {
              return r.measurement_time_ns() ==
                     std::llround((measurement_time + 0.2) * 1e9);
            });
      }));
    }
    send_pair(measurement_time + 0.3, false, 0.3, 1);
    bool detected;
    {
      std::unique_lock<std::mutex> lock(result_mutex);
      detected = result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return std::any_of(results.begin(), results.end(), [](const auto& r) {
          return r.status() == "odometry_sequence_regression";
        });
      });
    }
    send_pair(measurement_time + 0.4, false, 0.4, 2);
    {
      std::lock_guard<std::mutex> lock(backend_state->mutex);
      backend_state->release = true;
    }
    backend_state->changed.notify_all();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    adapter.reset();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    EXPECT_TRUE(entered);
    EXPECT_TRUE(detected);
    {
      std::lock_guard<std::mutex> lock(backend_state->mutex);
      EXPECT_EQ(backend_state->calls, 2);
    }
    std::lock_guard<std::mutex> lock(result_mutex);
    EXPECT_EQ(std::count_if(results.begin(), results.end(),
                            [](const auto& r) {
                              return r.status() == "diagnostic_match";
                            }),
              1);
    EXPECT_EQ(diagnostic_poses.size(), 1);
    EXPECT_EQ(diagnostic_transforms.size(), 1);
    for (const auto& result : continuous_results)
      EXPECT_LT(result.measurement_time_ns(),
                std::llround((measurement_time + 0.3) * 1e9));
    return;
  }
  if (GetParam() == 9) {
    send_pair(measurement_time);
    {
      std::unique_lock<std::mutex> lock(result_mutex);
      ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return !results.empty() && continuous_results.size() == 1;
      }));
      ASSERT_EQ(results.back().status(), "diagnostic_match");
    }
    {
      std::lock_guard<std::mutex> lock(backend_state->mutex);
      backend_state->block = true;
    }
    send_pair(measurement_time + 0.1);
    bool entered;
    {
      std::unique_lock<std::mutex> lock(backend_state->mutex);
      entered = backend_state->changed.wait_for(
          lock, std::chrono::seconds(10),
          [&] { return backend_state->entered; });
    }
    EXPECT_TRUE(entered);
    LocalizationEstimate pose;
    pose.mutable_header()->set_timestamp_sec(measurement_time + 0.2);
    pose.mutable_header()->set_frame_id(config.odometry_frame());
    pose.set_measurement_time(measurement_time + 0.2);
    pose.mutable_pose()->mutable_position()->set_x(0.2);
    pose.mutable_pose()->mutable_position()->set_y(0);
    pose.mutable_pose()->mutable_position()->set_z(0);
    auto* q = pose.mutable_pose()->mutable_orientation();
    q->set_qx(0);
    q->set_qy(0);
    q->set_qz(0);
    q->set_qw(1);
    EXPECT_TRUE(pose_writer->Write(pose));
    bool predicted;
    {
      std::unique_lock<std::mutex> lock(result_mutex);
      predicted = result_ready.wait_for(lock, std::chrono::seconds(2), [&] {
        return std::any_of(
            continuous_results.begin(), continuous_results.end(),
            [&](const auto& result) {
              return result.status() == "odom_prediction" &&
                     result.measurement_time_ns() ==
                         std::llround((measurement_time + 0.2) * 1e9);
            });
      });
    }
    {
      std::lock_guard<std::mutex> lock(backend_state->mutex);
      backend_state->release = true;
    }
    backend_state->changed.notify_all();
    EXPECT_TRUE(predicted);
    return;
  }
  if (GetParam() == 8) {
    for (int i = 0; i < 3; ++i) {
      send_pair(measurement_time + i * 0.1, false, 0.1 * i);
      std::unique_lock<std::mutex> lock(result_mutex);
      ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return results.size() > static_cast<size_t>(i);
      }));
      if (i < 2)
        EXPECT_EQ(results.back().status(), "relocalization_waiting_for_motion")
            << results.back().detail();
      else
        EXPECT_EQ(results.back().status(), "diagnostic_match")
            << results.back().detail();
    }
    for (int i = 3; i < 5; ++i) {
      size_t previous;
      {
        std::lock_guard<std::mutex> lock(result_mutex);
        previous = results.size();
      }
      send_pair(measurement_time + i * 0.1, true, 0.1 * i);
      std::unique_lock<std::mutex> lock(result_mutex);
      ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return results.size() > previous;
      }));
    }
    {
      std::unique_lock<std::mutex> lock(result_mutex);
      ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return std::any_of(results.begin(), results.end(), [](const auto& r) {
          return r.status() == "relocalization_required";
        });
      }));
    }
    bool recovered = false;
    for (int i = 5; i < 12; ++i) {
      size_t previous;
      {
        std::lock_guard<std::mutex> lock(result_mutex);
        previous = results.size();
      }
      send_pair(measurement_time + i * 0.1, false, 0.1 * i);
      std::unique_lock<std::mutex> lock(result_mutex);
      ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return results.size() > previous;
      }));
      if (results.back().status() == "diagnostic_match") {
        recovered = true;
        break;
      }
    }
    EXPECT_TRUE(recovered);
    return;
  }
  if (GetParam() == 7) {
    send_pair(measurement_time);
    {
      std::unique_lock<std::mutex> lock(result_mutex);
      ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return !results.empty() && continuous_results.size() == 1;
      }));
      ASSERT_EQ(results.back().status(), "diagnostic_match");
      EXPECT_EQ(continuous_results.back().status(), "diagnostic_match");
    }
    const auto send_odom = [&](double timestamp, double x) {
      LocalizationEstimate pose;
      pose.mutable_header()->set_timestamp_sec(timestamp);
      pose.mutable_header()->set_frame_id(config.odometry_frame());
      pose.set_measurement_time(timestamp);
      pose.mutable_pose()->mutable_position()->set_x(x);
      pose.mutable_pose()->mutable_position()->set_y(0);
      pose.mutable_pose()->mutable_position()->set_z(0);
      auto* orientation = pose.mutable_pose()->mutable_orientation();
      orientation->set_qx(0);
      orientation->set_qy(0);
      orientation->set_qz(0);
      orientation->set_qw(1);
      EXPECT_TRUE(pose_writer->Write(pose));
    };
    send_odom(measurement_time + 0.1, 0.1);
    {
      std::unique_lock<std::mutex> lock(result_mutex);
      ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return continuous_results.size() == 2;
      }));
      const auto& prediction = continuous_results.back();
      EXPECT_EQ(prediction.status(), "odom_prediction");
      EXPECT_TRUE(prediction.diagnostic_only());
      EXPECT_FALSE(prediction.covariance_calibrated());
      EXPECT_NEAR(prediction.map_from_base().x(),
                  continuous_results.front().map_from_base().x() + 0.1, 1e-3);
    }
    send_odom(measurement_time + 0.7, 0.7);
    send_odom(measurement_time + 0.05, 0.05);
    {
      std::unique_lock<std::mutex> lock(result_mutex);
      EXPECT_FALSE(
          result_ready.wait_for(lock, std::chrono::milliseconds(250),
                                [&] { return continuous_results.size() > 2; }));
    }
    send_pair(measurement_time + 0.8);
    {
      std::unique_lock<std::mutex> lock(result_mutex);
      ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return continuous_results.size() == 3;
      }));
      EXPECT_EQ(continuous_results.back().status(), "diagnostic_match");
      EXPECT_GT(continuous_results.back().measurement_time_ns(),
                continuous_results[1].measurement_time_ns());
    }
    return;
  }
  if (GetParam() == 5) {
    bool next_cycle = false;
    for (int i = 0; i < 30; ++i) {
      send_pair(measurement_time + i * 0.1);
      std::unique_lock<std::mutex> lock(result_mutex);
      ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return results.size() > static_cast<size_t>(i);
      }));
      if (i < 3) {
        EXPECT_EQ(results.back().status(),
                  "relocalization_verification_incomplete")
            << results.back().detail();
        EXPECT_NE(
            results.back().detail().find(i == 2 ? "attempt=2" : "attempt=1"),
            std::string::npos)
            << results.back().detail();
        EXPECT_NE(results.back().detail().find("first_match="),
                  std::string::npos)
            << results.back().detail();
      }
      if (results.back().detail().find("cycle=1") != std::string::npos) {
        next_cycle = true;
        break;
      }
    }
    EXPECT_TRUE(next_cycle);
    return;
  }
  if (GetParam() == 3) {
    bool matched = false;
    int last_index = 0;
    for (int i = 0; i < 12; ++i) {
      send_pair(measurement_time + i * 0.1);
      std::unique_lock<std::mutex> lock(result_mutex);
      ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return results.size() > static_cast<size_t>(i);
      }));
      if (i < 2) {
        EXPECT_NE(results.back().status(), "diagnostic_match");
      }
      if (results.back().status() == "diagnostic_match") {
        EXPECT_TRUE(results.back().has_map_from_odom());
        matched = true;
        last_index = i;
        break;
      }
    }
    ASSERT_TRUE(matched);
    for (int i = 1; i <= 2; ++i) {
      size_t previous;
      {
        std::lock_guard<std::mutex> lock(result_mutex);
        previous = results.size();
      }
      send_pair(measurement_time + (last_index + i) * 0.1, true);
      std::unique_lock<std::mutex> lock(result_mutex);
      ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return results.size() > previous;
      }));
    }
    {
      std::unique_lock<std::mutex> lock(result_mutex);
      ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return std::any_of(results.begin(), results.end(), [](const auto& r) {
          return r.status() == "relocalization_required";
        });
      }));
    }
    size_t previous_matches;
    {
      std::lock_guard<std::mutex> lock(result_mutex);
      previous_matches = std::count_if(
          results.begin(), results.end(),
          [](const auto& r) { return r.status() == "diagnostic_match"; });
    }
    bool recovered = false;
    for (int i = 3; i < 15; ++i) {
      size_t previous;
      {
        std::lock_guard<std::mutex> lock(result_mutex);
        previous = results.size();
      }
      send_pair(measurement_time + (last_index + i) * 0.1);
      std::unique_lock<std::mutex> lock(result_mutex);
      ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return results.size() > previous;
      }));
      recovered =
          std::count_if(results.begin(), results.end(), [](const auto& r) {
            return r.status() == "diagnostic_match";
          }) > static_cast<ptrdiff_t>(previous_matches);
      if (recovered) break;
    }
    EXPECT_TRUE(recovered);
    return;
  }
  if (GetParam() == 4) {
    bool matched = false;
    for (int i = 0; i < 20; ++i) {
      send_pair(measurement_time + i * 0.1);
      std::unique_lock<std::mutex> lock(result_mutex);
      ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return results.size() > static_cast<size_t>(i);
      }));
      if (i == 0) {
        EXPECT_EQ(results.back().status(), "map_tile_loading");
      }
      if (results.back().status() == "diagnostic_match") {
        EXPECT_TRUE(results.back().has_map_from_odom());
        matched = true;
        break;
      }
      lock.unlock();
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    EXPECT_TRUE(matched);
    return;
  }
  if (GetParam() == 1 || GetParam() == 2) {
    LocalizationEstimate seed;
    seed.mutable_header()->set_timestamp_sec(measurement_time);
    seed.mutable_header()->set_frame_id(config.map_frame());
    seed.set_measurement_time(measurement_time);
    auto* position = seed.mutable_pose()->mutable_position();
    position->set_x(0.15);
    position->set_y(0.0);
    position->set_z(0.0);
    auto* orientation = seed.mutable_pose()->mutable_orientation();
    orientation->set_qx(0.0);
    orientation->set_qy(0.0);
    orientation->set_qz(0.0);
    orientation->set_qw(1.0);
    if (GetParam() == 1) {
      send_pair(measurement_time);
      auto invalid_seed = seed;
      invalid_seed.mutable_header()->set_frame_id(config.odometry_frame());
      EXPECT_TRUE(seed_writer->Write(invalid_seed));
      auto missing_height = seed;
      missing_height.mutable_pose()->mutable_position()->clear_z();
      EXPECT_TRUE(seed_writer->Write(missing_height));
      auto other_time_seed = seed;
      other_time_seed.set_measurement_time(measurement_time + 1.0);
      other_time_seed.mutable_header()->set_timestamp_sec(measurement_time +
                                                          1.0);
      EXPECT_TRUE(seed_writer->Write(other_time_seed));
      std::unique_lock<std::mutex> lock(result_mutex);
      EXPECT_FALSE(result_ready.wait_for(lock, std::chrono::milliseconds(250),
                                         [&] { return !results.empty(); }));
    }
    EXPECT_TRUE(seed_writer->Write(seed));
    if (GetParam() == 2) send_pair(measurement_time);
    {
      std::unique_lock<std::mutex> lock(result_mutex);
      ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10),
                                        [&] { return results.size() == 1; }));
      EXPECT_EQ(results[0].status(), "diagnostic_match") << results[0].detail();
      ASSERT_TRUE(results[0].has_map_from_odom());
      EXPECT_TRUE(results[0].has_map_from_base());
      EXPECT_TRUE(results[0].has_raw_map_from_base());
      EXPECT_TRUE(results[0].has_hessian_min_eigenvalue());
      EXPECT_TRUE(results[0].has_hessian_condition_number());
      if (GetParam() == 1) {
        EXPECT_TRUE(results[0].has_icp_nearest_search_ms());
        EXPECT_TRUE(results[0].has_icp_linearization_ms());
      }
      EXPECT_LT(std::abs(results[0].map_from_odom().x()), 0.03);
      EXPECT_TRUE(results[0].diagnostic_only());
    }
    if (GetParam() == 1) {
      std::unique_lock<std::mutex> lock(result_mutex);
      ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10), [&] {
        return diagnostic_poses.size() == 1 &&
               diagnostic_transforms.size() == 1;
      }));
      const auto& pose = diagnostic_poses.front();
      EXPECT_EQ(pose.header().frame_id(), config.map_frame());
      EXPECT_EQ(pose.header().module_name(), "indoor_localization_diagnostic");
      EXPECT_FALSE(pose.has_uncertainty());
      EXPECT_DOUBLE_EQ(pose.measurement_time(), measurement_time);
      EXPECT_NEAR(pose.pose().position().x(), results[0].map_from_base().x(),
                  1e-12);
      const auto& transforms = diagnostic_transforms.front();
      ASSERT_EQ(transforms.transforms_size(), 1);
      EXPECT_EQ(transforms.transforms(0).header().frame_id(),
                config.map_frame());
      EXPECT_EQ(transforms.transforms(0).child_frame_id(),
                config.odometry_frame());
      EXPECT_NEAR(transforms.transforms(0).transform().translation().x(),
                  results[0].map_from_odom().x(), 1e-12);
    }
    EXPECT_TRUE(seed_writer->Write(seed));
    {
      std::unique_lock<std::mutex> lock(result_mutex);
      ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10),
                                        [&] { return results.size() == 2; }));
      EXPECT_EQ(results[1].status(), "seed_already_initialized");
      if (GetParam() == 1) {
        EXPECT_EQ(diagnostic_poses.size(), 1);
        EXPECT_EQ(diagnostic_transforms.size(), 1);
      }
    }
    return;
  }
  send_pair(measurement_time + 1.0);
  {
    std::unique_lock<std::mutex> lock(result_mutex);
    ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10),
                                      [&] { return results.size() == 1; }));
  }
  send_pair(measurement_time + 2.0);
  {
    std::unique_lock<std::mutex> lock(result_mutex);
    EXPECT_FALSE(result_ready.wait_for(lock, std::chrono::milliseconds(250),
                                       [&] { return results.size() > 1; }));
  }
  send_pair(measurement_time);
  {
    std::unique_lock<std::mutex> lock(result_mutex);
    ASSERT_TRUE(result_ready.wait_for(lock, std::chrono::seconds(10),
                                      [&] { return results.size() == 2; }));
  }
  {
    std::lock_guard<std::mutex> lock(result_mutex);
    EXPECT_EQ(results[0].status(), "seed_sample_unavailable");
    EXPECT_EQ(results[1].status(), "diagnostic_match") << results[1].detail();
    ASSERT_TRUE(results[1].has_map_from_odom());
    EXPECT_LT(std::abs(results[1].map_from_odom().x()), 0.03);
    EXPECT_LT(std::abs(results[1].map_from_odom().y()), 0.03);
    EXPECT_TRUE(results[1].diagnostic_only());
    EXPECT_FALSE(results[1].covariance_calibrated());
    EXPECT_TRUE(results[1].recorded_input());
  }

  output_reader.reset();
  cloud_writer.reset();
  pose_writer.reset();
}

INSTANTIATE_TEST_SUITE_P(SeedModes, IndoorCyberNodeTest,
                         ::testing::Values(0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11,
                                           12, 13));

}  // namespace
