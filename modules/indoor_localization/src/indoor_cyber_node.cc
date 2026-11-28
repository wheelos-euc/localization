// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0.

#include "indoor_localization/indoor_cyber_node.h"

#include <cmath>
#include <filesystem>  // NOLINT(build/c++17)
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "indoor_localization/sha256.h"
#include "indoor_localization/small_gicp_backend.h"
#include "pcl/io/pcd_io.h"

#include "cyber/common/log.h"

namespace indoor_localization {
namespace {

bool IsFinite(double value) { return std::isfinite(value); }

bool IsRigid(const Eigen::Isometry3d& transform) {
  return transform.matrix().allFinite() &&
         (transform.linear().transpose() * transform.linear())
             .isApprox(Eigen::Matrix3d::Identity(), 1e-6) &&
         std::abs(transform.linear().determinant() - 1.0) <= 1e-6;
}

Eigen::Isometry3d PoseTransform(const apollo::localization::Pose& pose) {
  if (!pose.has_position() || !pose.position().has_z() ||
      !pose.has_orientation())
    throw std::invalid_argument("odometry pose lacks position or orientation");
  const auto& position = pose.position();
  const auto& orientation = pose.orientation();
  const Eigen::Vector3d translation(position.x(), position.y(), position.z());
  Eigen::Quaterniond rotation(orientation.qw(), orientation.qx(),
                              orientation.qy(), orientation.qz());
  if (!translation.allFinite() || !rotation.coeffs().allFinite() ||
      rotation.norm() < 1e-9)
    throw std::invalid_argument("odometry pose contains non-finite values");
  rotation.normalize();
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.translation() = translation;
  transform.linear() = rotation.toRotationMatrix();
  return transform;
}

Eigen::Isometry3d SeedTransform(const IndoorHostConfig& config) {
  Eigen::Quaterniond rotation(config.seed_qw(), config.seed_qx(),
                              config.seed_qy(), config.seed_qz());
  const Eigen::Vector3d translation(config.seed_x(), config.seed_y(),
                                    config.seed_z());
  if (!translation.allFinite() || !rotation.coeffs().allFinite() ||
      rotation.norm() < 1e-9)
    throw std::invalid_argument("configured initial pose is invalid");
  rotation.normalize();
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.translation() = translation;
  transform.linear() = rotation.toRotationMatrix();
  return transform;
}

map::ScanToMapConfig MatcherConfig(const IndoorHostConfig& config) {
  map::ScanToMapConfig matcher;
  matcher.map_frame = config.map_frame();
  matcher.base_frame = config.base_frame();
  matcher.cloud_frame = config.base_frame();
  matcher.calibration_id = "fast_lio2_imu_pose_registered_cloud_v1";
  matcher.algorithm = map::ScanMatchingAlgorithm::kPointToPlaneIcp;
  matcher.score_type = "point_to_plane_rmse_m";
  matcher.scan_voxel_size_m = config.scan_voxel_size_m();
  matcher.map_voxel_size_m = config.scan_voxel_size_m();
  matcher.normal_neighbors = config.normal_neighbors();
  matcher.icp_minimum_pairs = config.minimum_correspondences();
  matcher.icp_minimum_source_overlap = config.minimum_overlap();
  if (config.has_submap_search())
    matcher.icp_minimum_source_overlap = config.submap_search().low_overlap();
  matcher.icp_minimum_target_overlap = config.minimum_overlap();
  matcher.icp_max_rmse_m = config.maximum_rmse_m();
  matcher.icp_maximum_correction_translation_m =
      config.maximum_correction_translation_m();
  matcher.icp_maximum_correction_rotation_rad =
      config.maximum_correction_rotation_rad();
  matcher.maximum_registration_points = config.maximum_scan_points();
  matcher.minimum_points = config.minimum_correspondences();
  matcher.local_window_radius_m = config.local_window_radius_m();
  matcher.window_cell_size_m = config.window_cell_size_m();
  matcher.maximum_cached_windows = config.maximum_cached_windows();
  matcher.enable_icp_profiling = config.enable_icp_profiling();
  return matcher;
}

map::MapMetadata MapInfo(const IndoorHostConfig& config) {
  map::MapMetadata metadata;
  metadata.map_id = config.map_id();
  metadata.version = config.map_version();
  metadata.content_id = config.map_sha256();
  metadata.map_frame = config.map_frame();
  metadata.source_cloud_frame = config.base_frame();
  metadata.reference_state = map::MapReferenceState::kDiagnosticOnly;
  metadata.integrity_verified = true;
  metadata.physical_up_qualified = false;
  metadata.independent_reference = false;
  return metadata;
}

map::DiagnosticRegionConfig RegionalConfig(const IndoorHostConfig& config) {
  const auto& input = config.regional_search();
  const auto vector = [](const auto& point) {
    return Eigen::Vector3d(point.x(), point.y(), point.z());
  };
  map::DiagnosticRegionConfig result;
  result.calibration_id = "fast_lio2_imu_pose_registered_cloud_v1";
  result.field_minimum = vector(input.field_minimum());
  result.field_maximum = vector(input.field_maximum());
  result.search_minimum = vector(input.search_minimum());
  result.search_maximum = vector(input.search_maximum());
  result.observed_minimum = vector(input.observed_minimum());
  result.observed_maximum = vector(input.observed_maximum());
  result.yaw_minimum = input.yaw_minimum_rad();
  result.yaw_maximum = input.yaw_maximum_rad();
  result.tilt = Eigen::Quaterniond(input.tilt_qw(), input.tilt_qx(),
                                   input.tilt_qy(), input.tilt_qz());
  result.field_resolution_m = input.field_resolution_m();
  result.distance_sigma_m = input.distance_sigma_m();
  result.inlier_distance_m = input.inlier_distance_m();
  return result;
}

SubmapSearchConfig SubmapConfig(const IndoorHostConfig& config) {
  const auto& input = config.submap_search();
  SubmapSearchConfig result;
  result.region = RegionalConfig(config);
  result.translation_step_m = Eigen::Vector3d(input.translation_step_m().x(),
                                              input.translation_step_m().y(),
                                              input.translation_step_m().z());
  result.yaw_step_rad = input.yaw_step_rad();
  result.maximum_grid_poses = input.maximum_grid_poses();
  result.grid_poses_per_scan = input.grid_poses_per_scan();
  result.coarse_points = input.coarse_points();
  result.minimum_coarse_points = input.minimum_coarse_points();
  result.maximum_coarse_range_m = input.maximum_coarse_range_m();
  result.coarse_minimum_overlap = input.coarse_minimum_overlap();
  result.minimum_observed_fraction = input.minimum_observed_fraction();
  result.maximum_candidates = input.maximum_candidates();
  result.candidate_distance_m = input.candidate_distance_m();
  result.candidate_yaw_rad = input.candidate_yaw_rad();
  result.minimum_scans = input.minimum_scans();
  result.minimum_duration_sec = input.minimum_duration_sec();
  result.maximum_duration_sec = input.maximum_duration_sec();
  result.minimum_translation_m = input.minimum_translation_m();
  result.minimum_rotation_rad = input.minimum_rotation_rad();
  result.voxel_size_m = input.voxel_size_m();
  result.maximum_scan_points = input.maximum_scan_points();
  result.maximum_submap_points = input.maximum_submap_points();
  result.high_overlap = input.high_overlap();
  result.minimum_overlap_gap = input.minimum_overlap_gap();
  return result;
}

std::optional<GroundConstraintConfig> GroundConfig(
    const IndoorHostConfig& config) {
  if (!config.has_ground_constraint()) return std::nullopt;
  const auto& input = config.ground_constraint();
  if (!input.IsInitialized() || !input.map_up_declared())
    throw std::invalid_argument("ground constraint needs declared map up");
  return GroundConstraintConfig{input.base_height_m(),
                                input.roll_rad(),
                                input.pitch_rad(),
                                input.weight(),
                                input.maximum_height_error_m(),
                                input.maximum_tilt_error_rad(),
                                input.maximum_match_age_sec()};
}

void ValidateConfig(const IndoorHostConfig& config) {
  if (!config.IsInitialized())
    throw std::invalid_argument("configuration is missing required fields");
  if (config.odometry_topic().empty() ||
      config.registered_cloud_topic().empty() ||
      config.output_topic().empty() || config.map_id().empty() ||
      config.map_version().empty() || config.map_frame().empty() ||
      config.odometry_frame().empty() || config.base_frame().empty() ||
      config.odometry_session().empty() ||
      config.odometry_clock_domain().empty() ||
      config.odometry_generation() == 0 ||
      (config.initial_pose_topic().empty() && !config.has_regional_search() &&
       config.seed_timestamp_ns() <= 0))
    throw std::invalid_argument(
        "configuration has empty identity or invalid seed");
  if (config.map_sha256().size() != 64 ||
      config.map_sha256().find_first_not_of("0123456789abcdef") !=
          std::string::npos)
    throw std::invalid_argument("map_sha256 must be lowercase SHA-256");
  if (!IsFinite(config.scan_voxel_size_m()) ||
      config.scan_voxel_size_m() <= 0.0 || config.normal_neighbors() < 3 ||
      config.minimum_correspondences() < 10 ||
      !IsFinite(config.minimum_overlap()) || config.minimum_overlap() <= 0.0 ||
      config.minimum_overlap() > 1.0 || !IsFinite(config.maximum_rmse_m()) ||
      config.maximum_rmse_m() <= 0.0 ||
      !IsFinite(config.maximum_correction_translation_m()) ||
      config.maximum_correction_translation_m() <= 0.0 ||
      !IsFinite(config.maximum_correction_rotation_rad()) ||
      config.maximum_correction_rotation_rad() <= 0.0 ||
      !IsFinite(config.local_window_radius_m()) ||
      config.local_window_radius_m() <= 0.0 ||
      !IsFinite(config.window_cell_size_m()) ||
      config.window_cell_size_m() <= 0.0 ||
      config.maximum_cached_windows() == 0 ||
      config.maximum_scan_points() < config.minimum_correspondences() ||
      config.maximum_pending_pairs() == 0 ||
      config.maximum_pending_pairs() > 256 ||
      config.maximum_measurement_age_ms() == 0 ||
      config.maximum_measurement_age_ms() > 60000)
    throw std::invalid_argument("configuration has invalid matching bounds");
  if (!config.stride_topic().empty())
    throw std::invalid_argument("stride input is reserved but not implemented");
  if (config.has_regional_search() && !config.initial_pose_topic().empty())
    throw std::invalid_argument(
        "regional search and manual seed topic are mutually exclusive");
  if (config.has_submap_search()) {
    const auto& submap = config.submap_search();
    if (!submap.IsInitialized() || !config.has_regional_search() ||
        config.has_tile_map() || !IsFinite(submap.high_overlap()) ||
        !IsFinite(submap.low_overlap()) ||
        submap.low_overlap() < config.minimum_overlap() ||
        submap.high_overlap() <= submap.low_overlap() ||
        submap.high_overlap() > 1.0 || submap.verification_workers() == 0 ||
        submap.verification_workers() > 4 ||
        submap.maximum_submap_points() > config.maximum_scan_points())
      throw std::invalid_argument("invalid submap mode or overlap thresholds");
  }
  if (config.has_regional_search() &&
      (config.relocalization_failure_limit() == 0 ||
       config.relocalization_failure_limit() > 1000 ||
       config.relocalization_retry_interval_frames() == 0 ||
       config.relocalization_retry_interval_frames() > 10000))
    throw std::invalid_argument("invalid relocalization failure limit");
  if (config.has_tile_map() &&
      (config.tile_map().manifest_path().empty() ||
       config.tile_map().manifest_sha256().empty() ||
       config.tile_map().maximum_snapshot_points() == 0))
    throw std::invalid_argument("tile map identity or limit is missing");
  const std::string diagnostic_prefix =
      "/apollo/localization/indoor_localization/diagnostic/";
  for (const auto& topic :
       {config.diagnostic_pose_topic(), config.diagnostic_tf_topic(),
        config.diagnostic_continuous_topic()}) {
    if (!topic.empty() &&
        (topic.compare(0, diagnostic_prefix.size(), diagnostic_prefix) != 0 ||
         topic == config.odometry_topic() ||
         topic == config.registered_cloud_topic() ||
         topic == config.initial_pose_topic() ||
         topic == config.output_topic()))
      throw std::invalid_argument("diagnostic output topic is not isolated");
  }
  if (!config.diagnostic_pose_topic().empty() &&
      config.diagnostic_pose_topic() == config.diagnostic_tf_topic())
    throw std::invalid_argument("diagnostic output topics conflict");
  if ((!config.diagnostic_continuous_topic().empty() &&
       (!config.has_maximum_prediction_age_ms() ||
        config.maximum_prediction_age_ms() == 0 ||
        config.maximum_prediction_age_ms() > 60000 ||
        config.diagnostic_continuous_topic() ==
            config.diagnostic_pose_topic() ||
        config.diagnostic_continuous_topic() ==
            config.diagnostic_tf_topic())) ||
      (config.diagnostic_continuous_topic().empty() &&
       config.has_maximum_prediction_age_ms()))
    throw std::invalid_argument("continuous diagnostic topic or age invalid");
  if (!config.initial_pose_topic().empty()) {
    if (config.initial_pose_topic() == config.odometry_topic() ||
        config.initial_pose_topic() == config.registered_cloud_topic() ||
        config.initial_pose_topic() == config.output_topic())
      throw std::invalid_argument(
          "initial pose topic conflicts with another topic");
  } else if (!config.has_regional_search()) {
    if (!config.has_seed_timestamp_ns() || !config.has_seed_x() ||
        !config.has_seed_y() || !config.has_seed_z() || !config.has_seed_qx() ||
        !config.has_seed_qy() || !config.has_seed_qz() || !config.has_seed_qw())
      throw std::invalid_argument("configured initial pose is incomplete");
    const auto seed = SeedTransform(config);
    if (!IsRigid(seed))
      throw std::invalid_argument("configured seed is not rigid");
  }
}

map::PointCloud::Ptr LoadMap(const IndoorHostConfig& config) {
  namespace fs = std::filesystem;
  std::error_code error;
  const auto file_status = fs::status(config.map_pcd(), error);
  if (error || !fs::is_regular_file(file_status))
    throw std::runtime_error("map PCD is not a readable regular file");
  const auto file_size = fs::file_size(config.map_pcd(), error);
  if (error || file_size == 0 || file_size > 256ULL * 1024 * 1024)
    throw std::runtime_error("map PCD size is outside the 1..256 MiB limit");
  const auto before_hash = Sha256File(config.map_pcd());
  if (before_hash != config.map_sha256())
    throw std::runtime_error("map PCD SHA-256 does not match configuration");
  auto cloud = std::make_shared<map::PointCloud>();
  if (pcl::io::loadPCDFile(config.map_pcd(), *cloud) < 0 || cloud->empty() ||
      cloud->size() > 2'000'000)
    throw std::runtime_error("map PCD failed to load or exceeds point limit");
  for (const auto& point : cloud->points) {
    if (!IsFinite(point.x) || !IsFinite(point.y) || !IsFinite(point.z))
      throw std::runtime_error("map PCD contains non-finite point coordinates");
  }
  if (Sha256File(config.map_pcd()) != before_hash)
    throw std::runtime_error("map PCD changed while it was being loaded");
  return cloud;
}

}  // namespace

IndoorCyberNode::IndoorCyberNode(apollo::cyber::Node* node,
                                 const IndoorHostConfig& config,
                                 map::DiagnosticRegistrationFactory factory)
    : config_(config),
      alignment_(
          MatcherConfig(config), config.smoothing_time_constant_sec(),
          config.has_quality_full_weight_rmse_m()
              ? std::optional<double>(config.quality_full_weight_rmse_m())
              : std::nullopt,
          GroundConfig(config),
          config.has_quality_full_weight_condition_ratio()
              ? std::optional<double>(
                    config.quality_full_weight_condition_ratio())
              : std::nullopt,
          factory ? factory
                  : (config.enable_small_gicp()
                         ? SmallGicpFactory(MatcherConfig(config),
                                            config.small_gicp_threads())
                         : map::DiagnosticRegistrationFactory{})) {
  if (!node) throw std::invalid_argument("Cyber node is null");
  ValidateConfig(config_);
  if (config_.has_tile_map()) {
    tiled_map_ = std::make_unique<TiledMap>(
        config_.tile_map().manifest_path(),
        config_.tile_map().manifest_sha256(),
        config_.tile_map().maximum_snapshot_points());
    if (tiled_map_->overview_sha256() != config_.map_sha256() ||
        config_.local_window_radius_m() +
                (std::sqrt(2.0) / 2.0 + 0.5) * config_.window_cell_size_m() >
            tiled_map_->cell_size_m())
      throw std::invalid_argument(
          "overview identity or tile coverage does not match configuration");
  }
  auto cloud = LoadMap(config_);
  if (tiled_map_) overview_cloud_ = cloud;
  std::string error;
  if (config_.has_submap_search()) {
    submap_search_ = std::make_unique<SubmapRelocalizer>(
        SubmapConfig(config_), MapInfo(config_), *cloud);
    if (!factory && config_.enable_small_gicp())
      factory = SmallGicpFactory(MatcherConfig(config_),
                                 config_.small_gicp_threads());
    const auto submap_matcher_factory = factory;
    submap_matcher_ = std::make_unique<map::ScanToMapLocalizer>(
        MatcherConfig(config_), std::move(factory));
    if (!submap_matcher_->Configure(MapInfo(config_), cloud, &error))
      throw std::runtime_error("submap matcher configuration failed: " + error);
    for (uint32_t i = 1; i < config_.submap_search().verification_workers();
         ++i) {
      auto extra = std::make_unique<map::ScanToMapLocalizer>(
          MatcherConfig(config_), submap_matcher_factory);
      if (!extra->Configure(MapInfo(config_), cloud, &error))
        throw std::runtime_error("submap matcher configuration failed: " +
                                 error);
      submap_extra_matchers_.push_back(std::move(extra));
    }
  }
  const auto region =
      config_.has_regional_search() && !config_.has_submap_search()
          ? std::optional<map::DiagnosticRegionConfig>(RegionalConfig(config_))
          : std::nullopt;
  if (!alignment_.Configure(MapInfo(config_), std::move(cloud), &error,
                            region ? &*region : nullptr))
    throw std::runtime_error("indoor map configuration failed: " + error);

  output_ =
      node->CreateWriter<IndoorLocalizationDiagnostic>(config_.output_topic());
  if (!config_.diagnostic_continuous_topic().empty())
    continuous_output_ = node->CreateWriter<IndoorLocalizationDiagnostic>(
        config_.diagnostic_continuous_topic());
  if (!config_.diagnostic_pose_topic().empty())
    pose_output_ = node->CreateWriter<LocalizationEstimate>(
        config_.diagnostic_pose_topic());
  if (!config_.diagnostic_tf_topic().empty())
    tf_output_ = node->CreateWriter<apollo::transform::TransformStampeds>(
        config_.diagnostic_tf_topic());
  apollo::cyber::ReaderConfig reader_config;
  reader_config.pending_queue_size = config_.maximum_pending_pairs();
  reader_config.channel_name = config_.odometry_topic();
  odometry_reader_ = node->CreateReader<LocalizationEstimate>(
      reader_config, [this](const auto& message) { OnOdometry(message); });
  reader_config.channel_name = config_.registered_cloud_topic();
  cloud_reader_ = node->CreateReader<PointCloud>(
      reader_config, [this](const auto& message) { OnCloud(message); });
  if (!config_.initial_pose_topic().empty()) {
    reader_config.channel_name = config_.initial_pose_topic();
    initial_pose_reader_ = node->CreateReader<LocalizationEstimate>(
        reader_config, [this](const auto& message) { OnInitialPose(message); });
  }
  if (!output_ || !odometry_reader_ || !cloud_reader_ ||
      (!config_.initial_pose_topic().empty() && !initial_pose_reader_) ||
      (!config_.diagnostic_continuous_topic().empty() && !continuous_output_) ||
      (!config_.diagnostic_pose_topic().empty() && !pose_output_) ||
      (!config_.diagnostic_tf_topic().empty() && !tf_output_))
    throw std::runtime_error("failed to create indoor localization Cyber I/O");
  process_thread_ = std::thread(&IndoorCyberNode::ProcessingLoop, this);
}

IndoorCyberNode::~IndoorCyberNode() {
  initial_pose_reader_.reset();
  cloud_reader_.reset();
  odometry_reader_.reset();
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    stopping_ = true;
  }
  process_ready_.notify_one();
  if (process_thread_.joinable()) process_thread_.join();
  tf_output_.reset();
  pose_output_.reset();
  continuous_output_.reset();
  output_.reset();
}

int64_t IndoorCyberNode::MeasurementNs(double seconds) const {
  if (!IsFinite(seconds) || seconds <= 0.0 ||
      seconds > static_cast<double>(std::numeric_limits<int64_t>::max()) / 1e9)
    throw std::invalid_argument("measurement timestamp is invalid");
  const auto nanoseconds = static_cast<int64_t>(std::llround(seconds * 1e9));
  if (nanoseconds <= 0)
    throw std::invalid_argument("measurement timestamp is invalid");
  return nanoseconds;
}

namespace {

bool IsMeasurementFresh(const IndoorHostConfig& config, int64_t timestamp_ns) {
  if (config.recorded_input()) return true;
  const int64_t now_ns = apollo::cyber::Time::Now().ToNanosecond();
  const int64_t max_age_ns =
      static_cast<int64_t>(config.maximum_measurement_age_ms()) * 1'000'000;
  return now_ns >= timestamp_ns && now_ns - timestamp_ns <= max_age_ns;
}

}  // namespace

void IndoorCyberNode::OnInitialPose(
    const std::shared_ptr<LocalizationEstimate>& message) {
  if (!message) return;
  try {
    if (!message->has_header() || !message->has_pose() ||
        !message->has_measurement_time() ||
        message->header().frame_id() != config_.map_frame())
      throw std::invalid_argument(
          "initial pose lacks required fields or map frame");
    const int64_t timestamp_ns = MeasurementNs(message->measurement_time());
    if (MeasurementNs(message->header().timestamp_sec()) != timestamp_ns ||
        !IsMeasurementFresh(config_, timestamp_ns))
      throw std::invalid_argument(
          "initial pose timestamp is inconsistent or stale");
    const auto seed = PoseTransform(message->pose());
    {
      std::lock_guard<std::mutex> process_lock(process_mutex_);
      if (seed_initialized_) {
        PublishStatus(timestamp_ns, "seed_already_initialized",
                      "initial pose rejected; restart to reinitialize");
        return;
      }
      pending_seed_timestamp_ns_ = timestamp_ns;
      pending_seed_ = seed;
    }
    ScheduleProcess(timestamp_ns);
  } catch (const std::exception& exception) {
    AERROR << "Indoor localization rejected initial pose: " << exception.what();
  }
}

void IndoorCyberNode::OnOdometry(
    const std::shared_ptr<LocalizationEstimate>& message) {
  if (!message) return;
  try {
    if (!message->has_header() || !message->has_pose() ||
        !message->has_measurement_time() ||
        message->header().frame_id() != config_.odometry_frame())
      throw std::invalid_argument("odometry lacks required fields or frame");
    const int64_t timestamp_ns = MeasurementNs(message->measurement_time());
    if (MeasurementNs(message->header().timestamp_sec()) != timestamp_ns)
      throw std::invalid_argument(
          "odometry header and measurement times differ");
    if (!IsMeasurementFresh(config_, timestamp_ns))
      throw std::invalid_argument(
          "odometry measurement is stale or future-dated");
    const auto odom_from_base = PoseTransform(message->pose());
    bool new_epoch_fault = false;
    bool epoch_fault;
    {
      std::lock_guard<std::mutex> output_lock(output_mutex_);
      if (message->header().has_sequence_num() &&
          timestamp_ns > latest_sequenced_odom_ns_) {
        const auto sequence = message->header().sequence_num();
        if (latest_sequenced_odom_ns_ != 0 &&
            sequence < latest_odom_sequence_) {
          new_epoch_fault = !odometry_epoch_fault_;
          odometry_epoch_fault_ = true;
        }
        latest_sequenced_odom_ns_ = timestamp_ns;
        latest_odom_sequence_ = sequence;
      }
      epoch_fault = odometry_epoch_fault_;
    }
    if (new_epoch_fault)
      PublishStatus(timestamp_ns, "odometry_sequence_regression",
                    "ODOM epoch is uncertain; restart localization");
    if (epoch_fault) return;
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      if (!odometry_.emplace(timestamp_ns, message).second) {
        PublishStatus(timestamp_ns, "duplicate_odometry",
                      "duplicate pose timestamp rejected");
        return;
      }
      while (odometry_.size() > config_.maximum_pending_pairs()) {
        const auto dropped = odometry_.begin()->first;
        DropBufferedPairLocked(dropped,
                               "oldest unmatched odometry was discarded");
      }
    }
    PredictContinuous(timestamp_ns, odom_from_base);
    ScheduleProcess(timestamp_ns);
  } catch (const std::exception& exception) {
    AERROR << "Indoor localization rejected odometry: " << exception.what();
  }
}

void IndoorCyberNode::OnCloud(const std::shared_ptr<PointCloud>& message) {
  if (!message) return;
  {
    std::lock_guard<std::mutex> output_lock(output_mutex_);
    if (odometry_epoch_fault_) return;
  }
  try {
    if (!message->has_header() || !message->has_measurement_time() ||
        message->frame_id() != config_.odometry_frame() ||
        message->header().frame_id() != config_.odometry_frame())
      throw std::invalid_argument(
          "registered cloud lacks required fields or frame");
    const int64_t timestamp_ns = MeasurementNs(message->measurement_time());
    if (MeasurementNs(message->header().timestamp_sec()) != timestamp_ns)
      throw std::invalid_argument("cloud header and measurement times differ");
    if (!IsMeasurementFresh(config_, timestamp_ns))
      throw std::invalid_argument("cloud measurement is stale or future-dated");
    if (message->point_size() == 0 ||
        static_cast<uint32_t>(message->point_size()) >
            config_.maximum_scan_points())
      throw std::invalid_argument(
          "registered cloud point count is out of bounds");
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      if (!clouds_.emplace(timestamp_ns, message).second) {
        PublishStatus(timestamp_ns, "duplicate_scan",
                      "duplicate scan timestamp rejected");
        return;
      }
      while (clouds_.size() > config_.maximum_pending_pairs()) {
        const auto dropped = clouds_.begin()->first;
        DropBufferedPairLocked(dropped, "oldest unmatched scan was discarded");
      }
    }
    ScheduleProcess(timestamp_ns);
  } catch (const std::exception& exception) {
    AERROR << "Indoor localization rejected registered cloud: "
           << exception.what();
  }
}

void IndoorCyberNode::DropBufferedPairLocked(
    int64_t timestamp_ns, const std::string& unmatched_detail) {
  const bool paired =
      odometry_.count(timestamp_ns) != 0 && clouds_.count(timestamp_ns) != 0;
  odometry_.erase(timestamp_ns);
  clouds_.erase(timestamp_ns);
  pending_process_.erase(timestamp_ns);
  PublishStatus(timestamp_ns, "pair_queue_overflow",
                paired ? "oldest queued pair was discarded" : unmatched_detail);
}

void IndoorCyberNode::ScheduleProcess(int64_t timestamp_ns) {
  std::lock_guard<std::mutex> lock(queue_mutex_);
  if (stopping_ || odometry_.count(timestamp_ns) == 0 ||
      clouds_.count(timestamp_ns) == 0)
    return;
  pending_process_.insert(timestamp_ns);
  if (pending_process_.size() > config_.maximum_pending_pairs()) {
    const auto dropped = *pending_process_.begin();
    DropBufferedPairLocked(dropped, "oldest scheduled pair was discarded");
  }
  process_ready_.notify_one();
}

void IndoorCyberNode::ProcessingLoop() {
  while (true) {
    int64_t timestamp_ns;
    {
      std::unique_lock<std::mutex> lock(queue_mutex_);
      process_ready_.wait(
          lock, [&] { return stopping_ || !pending_process_.empty(); });
      if (stopping_) return;
      timestamp_ns = *pending_process_.begin();
      pending_process_.erase(pending_process_.begin());
    }
    TryProcess(timestamp_ns);
  }
}

void IndoorCyberNode::TryProcess(int64_t timestamp_ns) {
  std::lock_guard<std::mutex> process_lock(process_mutex_);
  {
    std::lock_guard<std::mutex> output_lock(output_mutex_);
    if (odometry_epoch_fault_) return;
  }
  std::shared_ptr<LocalizationEstimate> odometry;
  std::shared_ptr<PointCloud> cloud;
  {
    std::lock_guard<std::mutex> queue_lock(queue_mutex_);
    const auto pose_it = odometry_.find(timestamp_ns);
    const auto cloud_it = clouds_.find(timestamp_ns);
    if (pose_it == odometry_.end() || cloud_it == clouds_.end()) return;
    if (!seed_initialized_ && !config_.initial_pose_topic().empty() &&
        timestamp_ns != pending_seed_timestamp_ns_)
      return;
    odometry = std::move(pose_it->second);
    cloud = std::move(cloud_it->second);
    odometry_.erase(pose_it);
    clouds_.erase(cloud_it);
  }
  const bool topic_seed = !config_.initial_pose_topic().empty();
  const bool regional = config_.has_regional_search();
  if (!topic_seed && !regional && timestamp_ns < config_.seed_timestamp_ns())
    return;
  if (!seed_initialized_ && !topic_seed && !regional &&
      timestamp_ns != config_.seed_timestamp_ns()) {
    if (!seed_failure_reported_) {
      PublishStatus(
          timestamp_ns, "seed_sample_unavailable",
          "the configured same-time initial pose sample was not received");
      seed_failure_reported_ = true;
    }
    return;
  }
  OdomPose pose;
  pose.timestamp_ns = timestamp_ns;
  pose.clock_domain = config_.odometry_clock_domain();
  pose.session = config_.odometry_session();
  pose.generation = config_.odometry_generation();
  try {
    if (!IsMeasurementFresh(config_, timestamp_ns))
      throw std::invalid_argument(
          "paired measurement is stale or future-dated");
    pose.odom_from_base = PoseTransform(odometry->pose());
    if (!IsRigid(pose.odom_from_base))
      throw std::invalid_argument("odometry transform is not rigid");
    auto scan_points = std::make_shared<map::PointCloud>();
    scan_points->reserve(cloud->point_size());
    const Eigen::Isometry3d base_from_odom = pose.odom_from_base.inverse();
    for (const auto& input_point : cloud->point()) {
      if (!IsFinite(input_point.x()) || !IsFinite(input_point.y()) ||
          !IsFinite(input_point.z()))
        throw std::invalid_argument(
            "registered cloud contains non-finite points");
      const Eigen::Vector3d in_odom(input_point.x(), input_point.y(),
                                    input_point.z());
      const Eigen::Vector3d in_base = base_from_odom * in_odom;
      pcl::PointXYZ point;
      point.x = static_cast<float>(in_base.x());
      point.y = static_cast<float>(in_base.y());
      point.z = static_cast<float>(in_base.z());
      scan_points->push_back(point);
    }
    DeskewedScan scan;
    scan.timestamp_ns = timestamp_ns;
    scan.clock_domain = pose.clock_domain;
    scan.session = pose.session;
    scan.generation = pose.generation;
    scan.sequence = ++scan_sequence_;
    scan.cloud_frame = config_.base_frame();
    scan.points = std::move(scan_points);
    if (!seed_initialized_) {
      std::string error;
      Eigen::Isometry3d seed;
      int64_t seed_timestamp;
      if (regional) {
        if (tiled_map_ && active_tile_) {
          if (!alignment_.ReplaceMap(MapInfo(config_), overview_cloud_,
                                     &error)) {
            PublishStatus(timestamp_ns, "overview_unavailable", error);
            return;
          }
          active_tile_.reset();
        }
        if (submap_search_) {
          std::vector<map::ScanToMapLocalizer*> extra_matchers;
          extra_matchers.reserve(submap_extra_matchers_.size());
          for (const auto& matcher : submap_extra_matchers_)
            extra_matchers.push_back(matcher.get());
          const auto search = submap_search_->Observe(
              pose, scan, submap_matcher_.get(),
              [this, timestamp_ns] {
                std::lock_guard<std::mutex> output_lock(output_mutex_);
                return !odometry_epoch_fault_ &&
                       IsMeasurementFresh(config_, timestamp_ns);
              },
              extra_matchers);
          if (!IsMeasurementFresh(config_, timestamp_ns)) {
            ResetTracking();
            PublishStatus(
                timestamp_ns, "relocalization_result_stale",
                "measurement expired while searching; tracking reset");
            return;
          }
          if (!search.map_from_base) {
            PublishStatus(
                timestamp_ns, "relocalization_" + search.status,
                "grid=" + std::to_string(search.grid_evaluated) + "/" +
                    std::to_string(search.grid_total) +
                    " insufficient_coverage=" +
                    std::to_string(search.insufficient_coverage) +
                    " candidates=" + std::to_string(search.candidates) +
                    " scans=" + std::to_string(search.scans) + " " +
                    search.detail);
            return;
          }
          seed = *search.map_from_base;
          seed_timestamp = timestamp_ns;
        } else {
          const auto search = alignment_.Relocalize(pose, scan);
          if (!IsMeasurementFresh(config_, timestamp_ns)) {
            ResetTracking();
            PublishStatus(
                timestamp_ns, "relocalization_result_stale",
                "measurement expired while searching; tracking reset");
            return;
          }
          if (!search.map_from_base) {
            std::string verification_detail;
            if (!search.candidates.empty() && search.verified_modes == 0) {
              const auto& candidate = search.candidates.front();
              verification_detail = " first_match=" + candidate.reason + " (" +
                                    candidate.detail + ")";
            }
            PublishStatus(
                timestamp_ns, "relocalization_" + search.status,
                "modes=" + std::to_string(search.modes) +
                    " verified=" + std::to_string(search.verified_modes) +
                    " stable=" + std::to_string(search.stable_tracks) +
                    " truncated=" + std::to_string(search.truncated) +
                    " attempt=" + std::to_string(search.attempt) +
                    " cycle=" + std::to_string(search.cycle) +
                    verification_detail + " " + search.message);
            if (search.status == "attempt_budget_exhausted" ||
                search.status == "verification_incomplete" ||
                search.status == "verifying") {
              if (++search_retry_frames_ >=
                  config_.relocalization_retry_interval_frames()) {
                if (search.status == "attempt_budget_exhausted")
                  alignment_.NextRegionalSearchCycle();
                else
                  alignment_.RetryRegionalSearch();
                search_retry_frames_ = 0;
              }
            } else {
              search_retry_frames_ = 0;
            }
            return;
          }
          search_retry_frames_ = 0;
          seed = *search.map_from_base;
          seed_timestamp = timestamp_ns;
        }
      } else {
        seed_timestamp = topic_seed ? pending_seed_timestamp_ns_
                                    : config_.seed_timestamp_ns();
        seed = topic_seed ? pending_seed_ : SeedTransform(config_);
      }
      if (!alignment_.Initialize(pose, seed_timestamp, pose.clock_domain, seed,
                                 &error)) {
        PublishStatus(timestamp_ns, "seed_rejected", error);
        return;
      }
      seed_initialized_ = true;
      seed_failure_reported_ = false;
      if (submap_search_) submap_search_->Reset();
    }
    if (tiled_map_) {
      const auto predicted = alignment_.PredictMapFromBase(pose);
      if (!predicted) {
        PublishStatus(timestamp_ns, "odometry_epoch_or_pose_invalid",
                      "cannot request a tile without a valid alignment");
        return;
      }
      const auto tile = tiled_map_->Request(predicted->translation().x(),
                                            predicted->translation().y());
      if (tile.status != TiledMap::Status::kReady) {
        PublishStatus(timestamp_ns,
                      tile.status == TiledMap::Status::kLoading
                          ? "map_tile_loading"
                          : "map_tile_unavailable",
                      tile.detail);
        return;
      }
      if (!active_tile_ || *active_tile_ != tile.key) {
        auto metadata = MapInfo(config_);
        metadata.content_id = config_.tile_map().manifest_sha256();
        std::string error;
        if (!alignment_.ReplaceMap(metadata, tile.cloud, &error)) {
          active_tile_.reset();
          PublishStatus(timestamp_ns, "map_tile_rejected", error);
          return;
        }
        active_tile_ = tile.key;
      }
    }
    const auto result = alignment_.Match(
        pose, scan, [this, timestamp_ns](const std::function<void()>& commit) {
          std::lock_guard<std::mutex> output_lock(output_mutex_);
          if (odometry_epoch_fault_ ||
              !IsMeasurementFresh(config_, timestamp_ns))
            return false;
          commit();
          return true;
        });
    if (!IsMeasurementFresh(config_, timestamp_ns)) {
      ResetTracking();
      PublishStatus(timestamp_ns, "match_result_stale",
                    "measurement expired while matching; tracking reset");
      return;
    }
    PublishMatch(timestamp_ns, result);
    if (result.reason == "diagnostic_match")
      PublishContinuous(timestamp_ns, result);
    if (result.map_from_odom && result.map_from_base)
      PublishDiagnosticPose(timestamp_ns, result);
    if (result.reason == "diagnostic_match") {
      consecutive_registration_failures_ = 0;
      search_retry_frames_ = 0;
    } else if (regional && ++consecutive_registration_failures_ >=
                               config_.relocalization_failure_limit()) {
      ResetTracking();
      PublishStatus(timestamp_ns, "relocalization_required",
                    "consecutive rejected matches require regional search");
    }
  } catch (const std::exception& exception) {
    PublishStatus(timestamp_ns, "input_rejected", exception.what());
  }
}

void IndoorCyberNode::ResetTracking() {
  std::lock_guard<std::mutex> output_lock(output_mutex_);
  alignment_.Reset();
  if (submap_search_) submap_search_->Reset();
  seed_initialized_ = false;
  seed_failure_reported_ = false;
  consecutive_registration_failures_ = 0;
  search_retry_frames_ = 0;
  pending_seed_timestamp_ns_ = 0;
}

void IndoorCyberNode::PredictContinuous(
    int64_t timestamp_ns, const Eigen::Isometry3d& odom_from_base) {
  if (!continuous_output_) return;
  if (!IsMeasurementFresh(config_, timestamp_ns)) return;
  std::lock_guard<std::mutex> output_lock(output_mutex_);
  if (odometry_epoch_fault_) return;
  OdomPose odom;
  odom.timestamp_ns = timestamp_ns;
  odom.clock_domain = config_.odometry_clock_domain();
  odom.session = config_.odometry_session();
  odom.generation = config_.odometry_generation();
  odom.odom_from_base = odom_from_base;
  const auto prediction = alignment_.PredictSmoothed(
      odom,
      static_cast<int64_t>(config_.maximum_prediction_age_ms()) * 1'000'000);
  if (prediction) PublishContinuousLocked(timestamp_ns, *prediction);
}

void IndoorCyberNode::PublishContinuous(int64_t timestamp_ns,
                                        const MatchResult& result) {
  std::lock_guard<std::mutex> lock(output_mutex_);
  PublishContinuousLocked(timestamp_ns, result);
}

void IndoorCyberNode::PublishContinuousLocked(int64_t timestamp_ns,
                                              const MatchResult& result) {
  if (!continuous_output_ || !result.map_from_odom || !result.map_from_base ||
      odometry_epoch_fault_ || timestamp_ns <= last_continuous_timestamp_ns_ ||
      !IsMeasurementFresh(config_, timestamp_ns))
    return;
  IndoorLocalizationDiagnostic message;
  message.set_sequence(++output_sequence_);
  message.set_measurement_time_ns(timestamp_ns);
  message.set_map_id(config_.map_id());
  message.set_map_version(config_.map_version());
  message.set_status(result.reason);
  message.set_detail(result.detail);
  message.set_diagnostic_only(true);
  message.set_covariance_calibrated(false);
  message.set_recorded_input(config_.recorded_input());
  SetTransform(*result.map_from_odom, message.mutable_map_from_odom());
  SetTransform(*result.map_from_base, message.mutable_map_from_base());
  if (continuous_output_->Write(message))
    last_continuous_timestamp_ns_ = timestamp_ns;
  else
    AERROR << "Failed to publish continuous indoor diagnostic pose";
}

void IndoorCyberNode::PublishDiagnosticPose(int64_t timestamp_ns,
                                            const MatchResult& result) {
  std::lock_guard<std::mutex> lock(output_mutex_);
  if (odometry_epoch_fault_ || !IsMeasurementFresh(config_, timestamp_ns))
    return;
  const double time = timestamp_ns / 1e9;
  if (pose_output_) {
    LocalizationEstimate output;
    output.mutable_header()->set_timestamp_sec(time);
    output.mutable_header()->set_frame_id(config_.map_frame());
    output.mutable_header()->set_module_name("indoor_localization_diagnostic");
    output.set_measurement_time(time);
    const auto& transform = *result.map_from_base;
    auto* position = output.mutable_pose()->mutable_position();
    position->set_x(transform.translation().x());
    position->set_y(transform.translation().y());
    position->set_z(transform.translation().z());
    const Eigen::Quaterniond rotation(transform.linear());
    auto* orientation = output.mutable_pose()->mutable_orientation();
    orientation->set_qx(rotation.x());
    orientation->set_qy(rotation.y());
    orientation->set_qz(rotation.z());
    orientation->set_qw(rotation.w());
    if (!pose_output_->Write(output))
      AERROR << "Failed to publish diagnostic indoor pose";
  }
  if (tf_output_) {
    apollo::transform::TransformStampeds output;
    output.mutable_header()->set_timestamp_sec(time);
    auto* transform = output.add_transforms();
    transform->mutable_header()->set_timestamp_sec(time);
    transform->mutable_header()->set_frame_id(config_.map_frame());
    transform->mutable_header()->set_module_name(
        "indoor_localization_diagnostic");
    transform->set_child_frame_id(config_.odometry_frame());
    const auto& alignment = *result.map_from_odom;
    auto* translation = transform->mutable_transform()->mutable_translation();
    translation->set_x(alignment.translation().x());
    translation->set_y(alignment.translation().y());
    translation->set_z(alignment.translation().z());
    const Eigen::Quaterniond rotation(alignment.linear());
    auto* orientation = transform->mutable_transform()->mutable_rotation();
    orientation->set_qx(rotation.x());
    orientation->set_qy(rotation.y());
    orientation->set_qz(rotation.z());
    orientation->set_qw(rotation.w());
    if (!tf_output_->Write(output))
      AERROR << "Failed to publish diagnostic indoor transform";
  }
}

void IndoorCyberNode::PublishStatus(int64_t timestamp_ns,
                                    const std::string& status,
                                    const std::string& detail) {
  std::lock_guard<std::mutex> lock(output_mutex_);
  IndoorLocalizationDiagnostic message;
  message.set_sequence(++output_sequence_);
  message.set_measurement_time_ns(timestamp_ns);
  message.set_map_id(config_.map_id());
  message.set_map_version(config_.map_version());
  message.set_status(status);
  message.set_detail(detail);
  message.set_diagnostic_only(true);
  message.set_covariance_calibrated(false);
  message.set_recorded_input(config_.recorded_input());
  if (!output_->Write(message))
    AERROR << "Failed to publish indoor localization diagnostic status="
           << status;
}

IndoorTransform* IndoorCyberNode::SetTransform(
    const Eigen::Isometry3d& transform, IndoorTransform* output) const {
  const Eigen::Quaterniond rotation(transform.linear());
  output->set_x(transform.translation().x());
  output->set_y(transform.translation().y());
  output->set_z(transform.translation().z());
  output->set_qx(rotation.x());
  output->set_qy(rotation.y());
  output->set_qz(rotation.z());
  output->set_qw(rotation.w());
  return output;
}

void IndoorCyberNode::PublishMatch(int64_t timestamp_ns,
                                   const MatchResult& result) {
  std::lock_guard<std::mutex> lock(output_mutex_);
  if (odometry_epoch_fault_ || !IsMeasurementFresh(config_, timestamp_ns))
    return;
  IndoorLocalizationDiagnostic message;
  message.set_sequence(++output_sequence_);
  message.set_measurement_time_ns(timestamp_ns);
  message.set_map_id(config_.map_id());
  message.set_map_version(config_.map_version());
  message.set_status(result.reason);
  message.set_detail(result.detail);
  message.set_diagnostic_only(true);
  message.set_covariance_calibrated(false);
  message.set_recorded_input(config_.recorded_input());
  const auto& registration = result.registration;
  if (result.map_from_base)
    SetTransform(*result.map_from_base, message.mutable_map_from_base());
  if (result.map_from_odom)
    SetTransform(*result.map_from_odom, message.mutable_map_from_odom());
  if (registration.valid) {
    SetTransform(registration.map_from_base,
                 message.mutable_raw_map_from_base());
    if (result.map_from_odom)
      message.set_correction_weight(result.correction_weight);
    message.set_score_type(registration.score_type);
    message.set_score(registration.score);
    message.set_source_overlap(registration.source_overlap);
    message.set_target_overlap(registration.target_overlap);
    message.set_processing_time_ms(registration.processing_time_ms);
    message.set_geometry_full_rank(registration.geometry_full_rank);
  }
  if ((registration.observability_available ||
       (registration.iterations > 0 &&
        registration.hessian_condition_number > 0.0)) &&
      IsFinite(registration.hessian_min_eigenvalue) &&
      IsFinite(registration.hessian_condition_number)) {
    message.set_hessian_min_eigenvalue(registration.hessian_min_eigenvalue);
    message.set_hessian_condition_number(registration.hessian_condition_number);
  }
  if (config_.enable_icp_profiling() && registration.iterations > 0) {
    message.set_map_window_build_ms(registration.map_window_build_ms);
    message.set_target_voxelization_ms(registration.target_voxelization_ms);
    message.set_target_kdtree_build_ms(registration.target_kdtree_build_ms);
    message.set_target_normal_estimation_ms(
        registration.target_normal_estimation_ms);
    message.set_target_normal_neighbor_search_ms(
        registration.target_normal_neighbor_search_ms);
    message.set_icp_nearest_search_ms(registration.icp_nearest_search_ms);
    message.set_icp_linearization_ms(registration.icp_linearization_ms);
    message.set_icp_solver_ms(registration.icp_solver_ms);
  }
  if (!output_->Write(message))
    AERROR << "Failed to publish indoor localization diagnostic match";
}

}  // namespace indoor_localization
