// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0.

#include <cmath>
#include <filesystem>  // NOLINT(build/c++17)
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "indoor_localization/indoor_alignment.h"
#include "indoor_localization/sha256.h"
#include "pcl/io/pcd_io.h"

namespace {

std::vector<std::string> Split(const std::string& line) {
  std::vector<std::string> fields;
  std::stringstream stream(line);
  std::string field;
  while (std::getline(stream, field, ',')) fields.push_back(field);
  return fields;
}

std::string JsonEscape(const std::string& value) {
  std::string escaped;
  for (const char character : value) {
    if (character == '\\' || character == '"') escaped.push_back('\\');
    if (character == '\n') {
      escaped.append("\\n");
    } else if (character == '\r') {
      escaped.append("\\r");
    } else {
      escaped.push_back(character);
    }
  }
  return escaped;
}

double Number(const std::string& text) {
  size_t used = 0;
  const double value = std::stod(text, &used);
  if (used != text.size() || !std::isfinite(value))
    throw std::invalid_argument("pose CSV contains a nonfinite number");
  return value;
}

uint64_t Unsigned(const std::string& text) {
  size_t used = 0;
  const auto value = std::stoull(text, &used);
  if (used != text.size() || value == 0)
    throw std::invalid_argument("pose CSV contains an invalid identifier");
  return value;
}

int64_t Timestamp(const std::string& text) {
  size_t used = 0;
  const auto value = std::stoll(text, &used);
  if (used != text.size() || value <= 0)
    throw std::invalid_argument("pose CSV contains an invalid timestamp");
  return value;
}

Eigen::Isometry3d Pose(const std::vector<std::string>& fields, size_t offset) {
  Eigen::Quaterniond rotation(
      Number(fields[offset + 6]), Number(fields[offset + 3]),
      Number(fields[offset + 4]), Number(fields[offset + 5]));
  if (std::abs(rotation.norm() - 1.0) > 1e-3)
    throw std::invalid_argument("pose CSV quaternion is not normalized");
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.translation() =
      Eigen::Vector3d(Number(fields[offset]), Number(fields[offset + 1]),
                      Number(fields[offset + 2]));
  transform.linear() = rotation.normalized().toRotationMatrix();
  return transform;
}

std::vector<std::string> ReadPoseRow(const std::string& path) {
  std::ifstream input(path);
  std::string header, row;
  if (!input || !std::getline(input, header) || !std::getline(input, row) ||
      header !=
          "timestamp_ns,sequence,session,generation,clock_domain,"
          "odom_x,odom_y,odom_z,odom_qx,odom_qy,odom_qz,odom_qw,"
          "seed_x,seed_y,seed_z,seed_qx,seed_qy,seed_qz,seed_qw,"
          "base_lidar_x,base_lidar_y,base_lidar_z,"
          "base_lidar_qx,base_lidar_qy,base_lidar_qz,base_lidar_qw" ||
      row.empty())
    throw std::runtime_error(
        "pose CSV must contain the documented header and one row");
  std::string extra;
  if (std::getline(input, extra))
    throw std::runtime_error("pose CSV accepts exactly one sample row");
  return Split(row);
}

void PrintTransform(const Eigen::Isometry3d& transform) {
  const Eigen::Quaterniond q(transform.linear());
  std::cout << "{\"translation_m\":[" << transform.translation().x() << ','
            << transform.translation().y() << ',' << transform.translation().z()
            << "],\"quaternion_xyzw\":[" << q.x() << ',' << q.y() << ','
            << q.z() << ',' << q.w() << "]}";
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 4) {
    std::cerr
        << "Usage: indoor_map_replay MAP.pcd DESKEWED_SCAN.pcd POSE.csv\n";
    return 2;
  }
  try {
    if (!std::filesystem::is_regular_file(argv[1]) ||
        !std::filesystem::is_regular_file(argv[2]))
      throw std::runtime_error("map and scan must be regular PCD files");
    const auto fields = ReadPoseRow(argv[3]);
    if (fields.size() != 26)
      throw std::runtime_error("pose CSV row has " +
                               std::to_string(fields.size()) +
                               " fields; expected 26");

    const std::string map_hash = indoor_localization::Sha256File(argv[1]);
    auto map_cloud = std::make_shared<indoor_localization::map::PointCloud>();
    auto scan_cloud = std::make_shared<indoor_localization::map::PointCloud>();
    if (pcl::io::loadPCDFile(argv[1], *map_cloud) != 0 ||
        pcl::io::loadPCDFile(argv[2], *scan_cloud) != 0 || map_cloud->empty() ||
        scan_cloud->empty())
      throw std::runtime_error("cannot load non-empty map and scan PCD files");

    auto config = indoor_localization::map::ScanToMapConfig{};
    config.map_frame = "indoor_map";
    config.base_frame = "imu";
    config.cloud_frame = "lidar";
    config.calibration_id = "recorded-profile";
    config.algorithm =
        indoor_localization::map::ScanMatchingAlgorithm::kPointToPlaneIcp;
    config.scan_voxel_size_m = 0.1;
    config.normal_neighbors = 15;
    config.icp_minimum_pairs = 100;
    config.minimum_points = 100;
    config.icp_minimum_source_overlap = 0.3;
    config.icp_minimum_target_overlap = 0.3;
    config.local_window_radius_m = 40.0;
    config.window_cell_size_m = 50.0;

    indoor_localization::map::MapMetadata metadata;
    metadata.map_id = "indoor-prior";
    metadata.version = "sha256-" + map_hash.substr(0, 16);
    metadata.content_id = map_hash;
    metadata.map_frame = config.map_frame;
    metadata.source_cloud_frame = config.cloud_frame;
    metadata.reference_state =
        indoor_localization::map::MapReferenceState::kDiagnosticOnly;
    metadata.integrity_verified = true;

    std::string error;
    indoor_localization::OdomPose odom;
    odom.timestamp_ns = Timestamp(fields[0]);
    odom.clock_domain = fields[4];
    odom.session = fields[2];
    odom.generation = Unsigned(fields[3]);
    odom.odom_from_base = Pose(fields, 5);
    const uint64_t sequence = Unsigned(fields[1]);
    const Eigen::Isometry3d map_from_base_seed = Pose(fields, 12);
    config.base_from_cloud = Pose(fields, 19);
    indoor_localization::IndoorAlignment matcher(config);
    if (!matcher.Configure(metadata, map_cloud, &error))
      throw std::runtime_error("map rejected: " + error);
    if (!matcher.Initialize(odom, odom.timestamp_ns, odom.clock_domain,
                            map_from_base_seed, &error))
      throw std::runtime_error("initial hypothesis rejected: " + error);

    indoor_localization::DeskewedScan scan{
        odom.timestamp_ns, odom.clock_domain,  odom.session, odom.generation,
        sequence,          config.cloud_frame, scan_cloud};
    const auto result = matcher.Match(odom, scan);
    std::cout << "{\"status\":\"" << result.reason << "\",\"detail\":\""
              << JsonEscape(result.detail) << "\",\"diagnostic_only\":"
              << (result.registration.diagnostic_only ? "true" : "false")
              << ",\"covariance_calibrated\":"
              << (result.registration.covariance_calibrated ? "true" : "false")
              << ",\"score_type\":\"" << result.registration.score_type
              << "\",\"score\":" << result.registration.score
              << ",\"source_overlap\":" << result.registration.source_overlap
              << ",\"target_overlap\":" << result.registration.target_overlap
              << ",\"processing_time_ms\":"
              << result.registration.processing_time_ms
              << ",\"map_from_base\":";
    PrintTransform(result.registration.map_from_base);
    std::cout << ",\"map_from_odom\":";
    if (result.map_from_odom) {
      PrintTransform(*result.map_from_odom);
    } else {
      std::cout << "null";
    }
    std::cout << "}\n";
    return result.map_from_odom ? 0 : 1;
  } catch (const std::exception& error) {
    std::cerr << "indoor_map_replay: " << error.what() << '\n';
    return 1;
  }
}
