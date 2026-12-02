// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

#include "modules/localization/proto/vanjee_imu_wire.pb.h"
#include "wheelos_msgs/chassis_msgs/chassis.pb.h"
#include "wheelos_msgs/sensor_msgs/imu.pb.h"
#include "wheelos_msgs/sensor_msgs/pointcloud.pb.h"

#include "cyber/record/record_message.h"
#include "cyber/record/record_reader.h"
#include "modules/common/configs/config_gflags.h"
#include "modules/common/vehicle_state/vehicle_state_provider.h"
#include "modules/localization/odom/fast_lio2/chassis_wheel_adapter.h"
#include "modules/localization/odom/fast_lio2/fast_lio2_wheel_estimator.h"
#include "modules/localization/odom/sliding_window_odom_buffer.h"

namespace {

using apollo::canbus::Chassis;
using apollo::drivers::PointCloud;
using apollo::drivers::gnss::Imu;
using apollo::localization::fast_lio2::DecodeChassisWheelSample;
using apollo::localization::fast_lio2::FastLio2EstimatorConfig;
using apollo::localization::fast_lio2::FastLio2WheelEstimator;
using apollo::localization::fast_lio2::FastLioImuSample;
using apollo::localization::fast_lio2::FastLioPointCloudFrame;
using apollo::localization::fast_lio2::L1OdomEstimate;
using apollo::localization::fast_lio2::WheelAdapterConfig;
using apollo::localization::fast_lio2::WheelSample;
using apollo::localization::local_odom::EncodeLocalizationEstimate;
using apollo::localization::local_odom::OdomSample;
using apollo::localization::local_odom::RELATIVE_POSE_OK;
using apollo::localization::local_odom::SlidingWindowBufferOptions;
using apollo::localization::local_odom::SlidingWindowOdomBuffer;
using apollo::localization::local_odom::VanjeeImuWire;

struct ReplayOptions {
  std::string imu_topic = "/apollo/sensor/vanjeelidar/up/Imu";
  std::string lidar_topic = "/apollo/sensor/vanjeelidar/up/PointCloud2";
  std::string chassis_topic = "/apollo/canbus/chassis";
  std::string imu_type = "vanjee";  // vanjee | raw_gnss
  bool use_stdin = false;
  std::vector<std::string> record_paths;
  std::string trajectory_csv;

  int point_filter_num = 3;
  double blind_m = 0.5;
  double filter_size_surf_m = 0.15;
  double filter_size_map_m = 0.2;
  double det_range_m = 100.0;
  double cube_side_length_m = 2000.0;
  int max_iteration = 5;
  bool extrinsic_est_en = true;
  bool enable_wheel_fusion = false;
  int degeneracy_min_features = 40;
  double degeneracy_eig_thresh = 25.0;

  double tx = -0.0172;
  double ty = 0.0213;
  double tz = 0.0362;
  double qx = 0.0;
  double qy = 0.0;
  double qz = 0.0;
  double qw = 1.0;
};

double Percentile(std::vector<double> vals, double p) {
  if (vals.empty()) return 0.0;
  std::sort(vals.begin(), vals.end());
  const double idx = p * static_cast<double>(vals.size() - 1);
  const std::size_t lo = static_cast<std::size_t>(std::floor(idx));
  const std::size_t hi = std::min(vals.size() - 1, lo + 1);
  const double w = idx - static_cast<double>(lo);
  return vals[lo] * (1.0 - w) + vals[hi] * w;
}

class ReplayRunner {
 public:
  explicit ReplayRunner(const ReplayOptions& opts) : opts_(opts) {}

  bool Init(std::string* error) {
    FastLio2EstimatorConfig cfg;
    cfg.point_filter_num = opts_.point_filter_num;
    cfg.blind_m = opts_.blind_m;
    cfg.filter_size_surf_m = opts_.filter_size_surf_m;
    cfg.filter_size_map_m = opts_.filter_size_map_m;
    cfg.det_range_m = opts_.det_range_m;
    cfg.cube_side_length_m = opts_.cube_side_length_m;
    cfg.max_iteration = opts_.max_iteration;
    cfg.extrinsic_est_en = opts_.extrinsic_est_en;
    cfg.enable_wheel_fusion = opts_.enable_wheel_fusion;
    cfg.enable_zupt = opts_.enable_wheel_fusion;
    cfg.enable_nhc_on_degeneracy = opts_.enable_wheel_fusion;
    cfg.lidar_degeneracy_min_features = opts_.degeneracy_min_features;
    cfg.lidar_degeneracy_eigenvalue_threshold = opts_.degeneracy_eig_thresh;
    cfg.imu_from_lidar.translation() =
        Eigen::Vector3d(opts_.tx, opts_.ty, opts_.tz);
    cfg.imu_from_lidar.linear() =
        Eigen::Quaterniond(opts_.qw, opts_.qx, opts_.qy, opts_.qz)
            .normalized()
            .toRotationMatrix();
    cfg.imu_from_base = Eigen::Isometry3d::Identity();

    if (!estimator_.Init(cfg, error)) return false;

    SlidingWindowBufferOptions buf_opts;
    buf_opts.history_duration_ns = 10'000'000'000LL;
    buf_opts.history_capacity = 4096;
    buf_opts.maximum_interpolation_gap_ns = 100'000'000ULL;
    buffer_ = std::make_unique<SlidingWindowOdomBuffer>(buf_opts);
    vehicle_state_ = std::make_unique<apollo::common::VehicleStateProvider>();

    if (!opts_.trajectory_csv.empty()) {
      csv_out_.open(opts_.trajectory_csv);
      if (!csv_out_) {
        if (error) *error = "cannot open trajectory_csv";
        return false;
      }
      csv_out_
          << "t_ns,x3d,y3d,z3d,x2d,y2d,z2d,heading2d,pitch,roll,vx,speed\n";
    }
    return true;
  }

  void FeedVanjeeImu(const std::string& bytes) {
    VanjeeImuWire wire;
    if (!wire.ParseFromString(bytes) || !wire.has_measurement_time() ||
        !wire.has_linear_acceleration() || !wire.has_angular_velocity()) {
      ++imu_dropped_;
      return;
    }
    FastLioImuSample s;
    s.measurement_time_unix_ns =
        static_cast<int64_t>(std::llround(wire.measurement_time() * 1e9));
    s.sequence = ++imu_seq_;
    s.angular_velocity = Eigen::Vector3d(wire.angular_velocity().x(),
                                         wire.angular_velocity().y(),
                                         wire.angular_velocity().z());
    s.linear_acceleration = Eigen::Vector3d(wire.linear_acceleration().x(),
                                            wire.linear_acceleration().y(),
                                            wire.linear_acceleration().z());
    ProcessImuSample(s);
  }

  void FeedRawImu(const std::string& bytes) {
    Imu msg;
    if (!msg.ParseFromString(bytes) || !msg.has_linear_acceleration() ||
        !msg.has_angular_velocity()) {
      ++imu_dropped_;
      return;
    }
    const double sec =
        msg.has_measurement_time() && msg.measurement_time() > 0.0
            ? msg.measurement_time()
            : (msg.has_header() ? msg.header().timestamp_sec() : 0.0);
    if (!std::isfinite(sec) || sec <= 0.0) {
      ++imu_dropped_;
      return;
    }
    FastLioImuSample s;
    s.measurement_time_unix_ns = static_cast<int64_t>(std::llround(sec * 1e9));
    s.sequence = ++imu_seq_;
    s.angular_velocity =
        Eigen::Vector3d(msg.angular_velocity().x(), msg.angular_velocity().y(),
                        msg.angular_velocity().z());
    s.linear_acceleration = Eigen::Vector3d(msg.linear_acceleration().x(),
                                            msg.linear_acceleration().y(),
                                            msg.linear_acceleration().z());
    ProcessImuSample(s);
  }

  void FeedPointCloud(const std::string& bytes) {
    PointCloud msg;
    if (!msg.ParseFromString(bytes) || msg.point_size() <= 5) {
      ++scan_dropped_;
      return;
    }
    auto cloud = std::make_shared<PointCloudXYZI>();
    cloud->reserve(static_cast<std::size_t>(msg.point_size()));

    const int filter_num = std::max(1, opts_.point_filter_num);
    const double blind2 = opts_.blind_m * opts_.blind_m;
    uint64_t first_pt_ns = 0;
    uint64_t last_pt_ns = 0;
    int seen = 0;
    for (int i = 0; i < msg.point_size(); ++i) {
      const auto& src = msg.point(i);
      if (!std::isfinite(src.x()) || !std::isfinite(src.y()) ||
          !std::isfinite(src.z())) {
        continue;
      }
      const uint64_t pt_ns = src.timestamp();
      if (pt_ns == 0) continue;
      if (last_pt_ns > 0 && pt_ns < last_pt_ns) {
        ++scan_dropped_;
        return;
      }
      last_pt_ns = pt_ns;
      if (first_pt_ns == 0) first_pt_ns = pt_ns;
      const double r2 = static_cast<double>(src.x()) * src.x() +
                        static_cast<double>(src.y()) * src.y() +
                        static_cast<double>(src.z()) * src.z();
      if (r2 < blind2) continue;
      if ((seen++ % filter_num) != 0) continue;

      PointType pt{};
      pt.x = src.x();
      pt.y = src.y();
      pt.z = src.z();
      pt.intensity = static_cast<float>(src.intensity());
      pt.curvature =
          static_cast<float>(static_cast<double>(pt_ns - first_pt_ns) * 1e-6);
      cloud->push_back(pt);
    }
    if (cloud->size() <= 5 || last_pt_ns <= first_pt_ns) {
      ++scan_dropped_;
      return;
    }
    ++scans_received_;
    FastLioPointCloudFrame frame;
    frame.scan_start_unix_ns = static_cast<int64_t>(first_pt_ns);
    frame.scan_end_unix_ns = static_cast<int64_t>(last_pt_ns);
    frame.sequence = ++scan_seq_;
    frame.points = std::move(cloud);

    std::string err;
    if (!estimator_.AddPointCloud(frame, &err)) {
      ++scan_dropped_;
      return;
    }
    DrainPendingScans();
  }

  void FeedChassis(const std::string& bytes) {
    Chassis msg;
    if (!msg.ParseFromString(bytes)) return;
    latest_chassis_ = msg;
    has_chassis_ = true;
    WheelAdapterConfig wcfg;
    WheelSample w;
    std::string err;
    if (DecodeChassisWheelSample(msg, wcfg, 0, ++wheel_seq_, &w, &err)) {
      estimator_.AddWheel(w, &err);
    }
  }

  void FinishAndPrintSummary() {
    DrainPendingScans();
    std::cout << std::setprecision(9);
    std::cout
        << "{\n"
        << "  \"imu_received\": " << imu_seq_ << ",\n"
        << "  \"imu_dropped\": " << imu_dropped_ << ",\n"
        << "  \"scans_received\": " << scans_received_ << ",\n"
        << "  \"scans_dropped\": " << scan_dropped_ << ",\n"
        << "  \"synced_scans_processed\": " << synced_scans_ << ",\n"
        << "  \"degraded_scans\": " << degraded_scans_ << ",\n"
        << "  \"odom_samples_committed\": " << committed_count_ << ",\n"
        << "  \"zupt_locked_samples\": " << zupt_count_ << ",\n"
        << "  \"non_monotonic_errors\": " << non_monotonic_errors_ << ",\n"
        << "  \"non_finite_errors\": " << non_finite_errors_ << ",\n"
        << "  \"vehicle_state_ok\": " << vehicle_state_ok_ << ",\n"
        << "  \"vehicle_state_failed\": " << vehicle_state_failed_ << ",\n"
        << "  \"query_checks_ok\": " << query_ok_ << ",\n"
        << "  \"query_checks_failed\": " << query_failed_ << ",\n"
        << "  \"duration_sec\": "
        << (has_first_ ? static_cast<double>(last_t_ns_ - first_t_ns_) * 1e-9
                       : 0.0)
        << ",\n"
        << "  \"path_length_3d_m\": " << path_len_3d_ << ",\n"
        << "  \"path_length_2d_m\": " << path_len_2d_ << ",\n"
        << "  \"start_end_3d_m\": "
        << (has_first_ ? (last_sample_.odom3d_from_base.translation() -
                          first_sample_.odom3d_from_base.translation())
                             .norm()
                       : 0.0)
        << ",\n"
        << "  \"start_end_2d_m\": "
        << (has_first_
                ? std::hypot(last_sample_.odom_2d.x - first_sample_.odom_2d.x,
                             last_sample_.odom_2d.y - first_sample_.odom_2d.y)
                : 0.0)
        << ",\n"
        << "  \"max_step_3d_m\": " << max_step_3d_ << ",\n"
        << "  \"max_step_2d_m\": " << max_step_2d_ << ",\n"
        << "  \"max_speed_mps\": " << max_speed_ << ",\n"
        << "  \"final_gravity_norm_mps2\": "
        << last_sample_.gravity_odom3d.norm() << ",\n"
        << "  \"final_odom3d\": ["
        << last_sample_.odom3d_from_base.translation().x() << ", "
        << last_sample_.odom3d_from_base.translation().y() << ", "
        << last_sample_.odom3d_from_base.translation().z() << "],\n"
        << "  \"final_odom2d\": {\"x\": " << last_sample_.odom_2d.x
        << ", \"y\": " << last_sample_.odom_2d.y
        << ", \"z\": " << last_sample_.odom_2d.z
        << ", \"heading\": " << last_sample_.odom_2d.heading
        << ", \"pitch\": " << last_sample_.odom_2d.pitch
        << ", \"roll\": " << last_sample_.odom_2d.roll << "},\n"
        << "  \"map_point_count\": " << estimator_.map_point_count() << ",\n"
        << "  \"scan_latency_ms\": {\"median\": "
        << Percentile(scan_latencies_ms_, 0.5)
        << ", \"p95\": " << Percentile(scan_latencies_ms_, 0.95)
        << ", \"max\": " << Percentile(scan_latencies_ms_, 1.0) << "},\n"
        << "  \"imu_latency_us\": {\"median\": "
        << Percentile(imu_latencies_us_, 0.5)
        << ", \"p95\": " << Percentile(imu_latencies_us_, 0.95)
        << ", \"max\": " << Percentile(imu_latencies_us_, 1.0) << "},\n"
        << "  \"last_effective_features\": " << last_features_ << ",\n"
        << "  \"last_longitudinal_eigenvalue\": " << last_eigenvalue_ << "\n"
        << "}\n";
  }

 private:
  void ProcessImuSample(const FastLioImuSample& s) {
    const auto t0 = std::chrono::steady_clock::now();
    L1OdomEstimate l1;
    std::string err;
    if (!estimator_.AddImu(s, &l1, &err)) {
      ++non_monotonic_errors_;
      return;
    }
    const auto t1 = std::chrono::steady_clock::now();
    imu_latencies_us_.push_back(
        std::chrono::duration<double, std::micro>(t1 - t0).count());

    if (l1.initialized && l1.measurement_time_unix_ns > last_committed_ns_) {
      CommitEstimate(l1);
    }
    DrainPendingScans();
  }

  void DrainPendingScans() {
    while (true) {
      const auto t0 = std::chrono::steady_clock::now();
      L1OdomEstimate refreshed;
      std::string err;
      if (!estimator_.ProcessPendingScan(&refreshed, &err)) break;
      const auto t1 = std::chrono::steady_clock::now();
      scan_latencies_ms_.push_back(
          std::chrono::duration<double, std::milli>(t1 - t0).count());
      ++synced_scans_;
      if (refreshed.lidar_degraded) ++degraded_scans_;
      last_features_ = refreshed.effective_features;
      last_eigenvalue_ = refreshed.longitudinal_eigenvalue;
      if (refreshed.initialized &&
          refreshed.measurement_time_unix_ns > last_committed_ns_) {
        CommitEstimate(refreshed);
      }
    }
  }

  void CommitEstimate(const L1OdomEstimate& l1) {
    OdomSample committed;
    std::string err;
    if (!buffer_->AddL1Estimate(l1, Eigen::Isometry3d::Identity(), "replay", 1,
                                true, &committed, &err)) {
      ++non_monotonic_errors_;
      return;
    }
    last_committed_ns_ = committed.measurement_time_unix_ns;
    ++committed_count_;
    if (committed.zupt_locked) ++zupt_count_;

    if (!std::isfinite(committed.odom_2d.x) ||
        !std::isfinite(committed.odom_2d.y) ||
        !std::isfinite(committed.odom_2d.heading) ||
        !committed.odom3d_from_base.matrix().allFinite()) {
      ++non_finite_errors_;
      return;
    }

    const auto est = EncodeLocalizationEstimate(
        committed, "odom_2d", static_cast<uint32_t>(committed_count_),
        static_cast<double>(committed.measurement_time_unix_ns) * 1e-9);
    Chassis chassis = latest_chassis_;
    if (!has_chassis_) {
      chassis.set_speed_mps(static_cast<float>(committed.odom_2d.vx_flu));
      chassis.set_gear_location(Chassis::GEAR_DRIVE);
    }
    const auto st = vehicle_state_->Update(est, chassis);
    if (st.ok() && vehicle_state_->HasValidState() &&
        std::isfinite(vehicle_state_->state().x()) &&
        std::isfinite(vehicle_state_->state().y()) &&
        std::isfinite(vehicle_state_->state().linear_velocity())) {
      ++vehicle_state_ok_;
    } else {
      ++vehicle_state_failed_;
    }

    if (!has_first_) {
      first_t_ns_ = committed.measurement_time_unix_ns;
      first_sample_ = committed;
      has_first_ = true;
    } else {
      const double step3d = (committed.odom3d_from_base.translation() -
                             last_sample_.odom3d_from_base.translation())
                                .norm();
      const double step2d =
          std::hypot(committed.odom_2d.x - last_sample_.odom_2d.x,
                     committed.odom_2d.y - last_sample_.odom_2d.y);
      path_len_3d_ += step3d;
      path_len_2d_ += step2d;
      max_step_3d_ = std::max(max_step_3d_, step3d);
      max_step_2d_ = std::max(max_step_2d_, step2d);
    }
    const double speed = committed.velocity_odom3d_base.norm();
    max_speed_ = std::max(max_speed_, speed);
    last_t_ns_ = committed.measurement_time_unix_ns;
    last_sample_ = committed;

    if ((committed_count_ % 20) == 0 && committed_count_ >= 40) {
      const int64_t mid_t = committed.measurement_time_unix_ns - 50'000'000LL;
      const auto q2 = buffer_->QueryOdom2dPose(mid_t, "replay", 1);
      const auto q3 = buffer_->QueryOdom3dPose(mid_t, "replay", 1);
      const auto rel = buffer_->GetRelativePose(
          committed.measurement_time_unix_ns - 100'000'000LL,
          committed.measurement_time_unix_ns, "replay", 1);
      if (q2.status == RELATIVE_POSE_OK && q3.status == RELATIVE_POSE_OK &&
          rel.status == RELATIVE_POSE_OK) {
        ++query_ok_;
      } else {
        ++query_failed_;
      }
    }

    if (csv_out_.is_open() &&
        (committed_count_ % 10 == 0 || !l1.is_imu_predicted)) {
      const auto& p3 = committed.odom3d_from_base.translation();
      const auto& p2 = committed.odom_2d;
      csv_out_ << committed.measurement_time_unix_ns << ',' << p3.x() << ','
               << p3.y() << ',' << p3.z() << ',' << p2.x << ',' << p2.y << ','
               << p2.z << ',' << p2.heading << ',' << p2.pitch << ',' << p2.roll
               << ',' << p2.vx_flu << ',' << speed << '\n';
    }
  }

  ReplayOptions opts_;
  FastLio2WheelEstimator estimator_;
  std::unique_ptr<SlidingWindowOdomBuffer> buffer_;
  std::unique_ptr<apollo::common::VehicleStateProvider> vehicle_state_;
  std::ofstream csv_out_;
  Chassis latest_chassis_;
  bool has_chassis_ = false;

  uint64_t imu_seq_ = 0;
  uint64_t imu_dropped_ = 0;
  uint64_t scans_received_ = 0;
  uint64_t scan_seq_ = 0;
  uint64_t scan_dropped_ = 0;
  uint64_t wheel_seq_ = 0;
  uint64_t synced_scans_ = 0;
  uint64_t degraded_scans_ = 0;
  uint64_t committed_count_ = 0;
  uint64_t zupt_count_ = 0;
  uint64_t non_monotonic_errors_ = 0;
  uint64_t non_finite_errors_ = 0;
  uint64_t vehicle_state_ok_ = 0;
  uint64_t vehicle_state_failed_ = 0;
  uint64_t query_ok_ = 0;
  uint64_t query_failed_ = 0;
  int last_features_ = 0;
  double last_eigenvalue_ = 0.0;

  int64_t first_t_ns_ = 0;
  int64_t last_t_ns_ = 0;
  int64_t last_committed_ns_ = 0;
  bool has_first_ = false;
  OdomSample first_sample_;
  OdomSample last_sample_;
  double path_len_3d_ = 0.0;
  double path_len_2d_ = 0.0;
  double max_step_3d_ = 0.0;
  double max_step_2d_ = 0.0;
  double max_speed_ = 0.0;
  std::vector<double> scan_latencies_ms_;
  std::vector<double> imu_latencies_us_;
};

}  // namespace

int main(int argc, char** argv) {
  FLAGS_enable_map_reference_unify = true;
  FLAGS_vehicle_state_reference_point = apollo::common::REAR_AXLE_CENTER;
  FLAGS_vehicle_state_localization_reference_point =
      apollo::common::REAR_AXLE_CENTER;
  ReplayOptions opts;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto next_val = [&](const char* name) -> std::string {
      if (i + 1 >= argc) {
        throw std::invalid_argument(std::string("missing value for ") + name);
      }
      return argv[++i];
    };
    if (arg == "--stdin") {
      opts.use_stdin = true;
    } else if (arg == "--record") {
      opts.record_paths.push_back(next_val("--record"));
    } else if (arg == "--imu_topic") {
      opts.imu_topic = next_val("--imu_topic");
    } else if (arg == "--lidar_topic") {
      opts.lidar_topic = next_val("--lidar_topic");
    } else if (arg == "--chassis_topic") {
      opts.chassis_topic = next_val("--chassis_topic");
    } else if (arg == "--imu_type") {
      opts.imu_type = next_val("--imu_type");
    } else if (arg == "--trajectory_csv") {
      opts.trajectory_csv = next_val("--trajectory_csv");
    } else if (arg == "--point_filter_num") {
      opts.point_filter_num = std::stoi(next_val("--point_filter_num"));
    } else if (arg == "--filter_size_surf_m") {
      opts.filter_size_surf_m = std::stod(next_val("--filter_size_surf_m"));
    } else if (arg == "--filter_size_map_m") {
      opts.filter_size_map_m = std::stod(next_val("--filter_size_map_m"));
    } else if (arg == "--det_range_m") {
      opts.det_range_m = std::stod(next_val("--det_range_m"));
    } else if (arg == "--max_iteration") {
      opts.max_iteration = std::stoi(next_val("--max_iteration"));
    } else if (arg == "--extrinsic_est_en") {
      opts.extrinsic_est_en = std::stoi(next_val("--extrinsic_est_en")) != 0;
    } else if (arg == "--enable_wheel_fusion") {
      opts.enable_wheel_fusion =
          std::stoi(next_val("--enable_wheel_fusion")) != 0;
    } else if (arg == "--tx") {
      opts.tx = std::stod(next_val("--tx"));
    } else if (arg == "--ty") {
      opts.ty = std::stod(next_val("--ty"));
    } else if (arg == "--tz") {
      opts.tz = std::stod(next_val("--tz"));
    } else {
      std::cerr << "Unknown arg: " << arg << '\n';
      return 2;
    }
  }

  ReplayRunner runner(opts);
  std::string err;
  if (!runner.Init(&err)) {
    std::cerr << "Init failed: " << err << '\n';
    return 1;
  }

  if (opts.use_stdin) {
    std::string buf;
    while (true) {
      uint8_t tag = 0;
      if (!std::cin.read(reinterpret_cast<char*>(&tag), 1) || tag == 0) {
        break;
      }
      uint32_t len = 0;
      if (!std::cin.read(reinterpret_cast<char*>(&len), 4)) {
        std::cerr << "Truncated stream header\n";
        return 1;
      }
      buf.resize(len);
      if (len > 0 && !std::cin.read(buf.data(), len)) {
        std::cerr << "Truncated stream payload\n";
        return 1;
      }
      if (tag == 1) {
        runner.FeedVanjeeImu(buf);
      } else if (tag == 2) {
        runner.FeedPointCloud(buf);
      } else if (tag == 3) {
        runner.FeedRawImu(buf);
      } else if (tag == 4) {
        runner.FeedChassis(buf);
      }
    }
  } else {
    for (const auto& path : opts.record_paths) {
      apollo::cyber::record::RecordReader reader(path);
      if (!reader.IsValid()) {
        std::cerr << "Invalid record: " << path << '\n';
        return 1;
      }
      apollo::cyber::record::RecordMessage msg;
      while (reader.ReadMessage(&msg)) {
        if (msg.channel_name == opts.imu_topic) {
          if (opts.imu_type == "vanjee") {
            runner.FeedVanjeeImu(msg.content);
          } else {
            runner.FeedRawImu(msg.content);
          }
        } else if (msg.channel_name == opts.lidar_topic) {
          runner.FeedPointCloud(msg.content);
        } else if (msg.channel_name == opts.chassis_topic) {
          runner.FeedChassis(msg.content);
        }
      }
    }
  }

  runner.FinishAndPrintSummary();
  return 0;
}
