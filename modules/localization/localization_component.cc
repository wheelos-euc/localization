// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#include "modules/localization/localization_component.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "wheelos_msgs/transform_msgs/transform.pb.h"

#include "cyber/common/file.h"
#include "cyber/common/log.h"
#include "modules/common/vehicle_calibration/registry.h"
#include "modules/transform/buffer.h"
#include "modules/transform/transform_query.h"

namespace apollo::localization::local_odom {
namespace {

int64_t SystemTimeNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

Eigen::Isometry3d LookupStaticTransform(const transform::TransformQuery& query,
                                        const std::string& target,
                                        const std::string& source,
                                        float timeout_s) {
  Eigen::Affine3d affine;
  if (target.empty() || source.empty() ||
      !query.GetLatestStaticTransformToAffine(target, source, &affine,
                                              timeout_s)) {
    throw std::invalid_argument("missing static transform: " + target + " <- " +
                                source);
  }
  return Eigen::Isometry3d(affine.matrix());
}

void FillTf(const OdomSample& sample, const std::string& odom_frame,
            const std::string& base_frame,
            apollo::transform::TransformStamped* tf) {
  auto* header = tf->mutable_header();
  header->set_timestamp_sec(
      static_cast<double>(sample.measurement_time_unix_ns) * 1e-9);
  header->set_frame_id(odom_frame);
  tf->set_child_frame_id(base_frame);
  auto* tr = tf->mutable_transform()->mutable_translation();
  tr->set_x(sample.odom_2d.x);
  tr->set_y(sample.odom_2d.y);
  tr->set_z(sample.odom_2d.z);
  // TF retains FLU body axes while orientation encodes heading_2d + 3D tilt.
  const Eigen::Quaterniond q =
      Eigen::AngleAxisd(sample.odom_2d.heading, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(sample.odom_2d.pitch, Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(sample.odom_2d.roll, Eigen::Vector3d::UnitX());
  auto* rot = tf->mutable_transform()->mutable_rotation();
  rot->set_qx(q.x());
  rot->set_qy(q.y());
  rot->set_qz(q.z());
  rot->set_qw(q.w());
}

bool ValidateConfig(const LocalizationConfig& config) {
  if (!config.IsInitialized() || !config.deployment_configured() ||
      config.imu_sensor().empty() || config.lidar_sensor().empty() ||
      config.odom_frame().empty() || config.base_frame().empty() ||
      config.imu_topic().empty() || config.lidar_topic().empty() ||
      config.chassis_topic().empty() || config.odometry_topic().empty() ||
      config.status_topic().empty() || config.query_odom2d_service().empty() ||
      config.get_relative_pose_service().empty() ||
      config.buffer().maximum_interpolation_gap_ns() == 0 ||
      config.buffer().history_duration_ns() <= 0 ||
      config.buffer().history_capacity() < 2 ||
      !std::isfinite(config.static_tf_timeout_s()) ||
      config.static_tf_timeout_s() < 0.0F ||
      config.odometry_topic() == config.status_topic()) {
    return false;
  }
  if (config.imu_message_type() == LocalizationConfig::CORRECTED_IMU &&
      !config.corrected_imu_body_frame_verified()) {
    AERROR << "CORRECTED_IMU requires corrected_imu_body_frame_verified=true";
    return false;
  }
  return true;
}

}  // namespace

LocalizationComponent::~LocalizationComponent() { Clear(); }

void LocalizationComponent::Clear() {
  if (raw_imu_reader_) raw_imu_reader_->Shutdown();
  if (corrected_imu_reader_) corrected_imu_reader_->Shutdown();
  if (vanjee_imu_reader_) vanjee_imu_reader_->Shutdown();
  if (lidar_reader_) lidar_reader_->Shutdown();
  if (chassis_reader_) chassis_reader_->Shutdown();
  if (gnss_reader_) gnss_reader_->Shutdown();
  if (heading_reader_) heading_reader_->Shutdown();
  if (gnss_diagnostics_reader_) gnss_diagnostics_reader_->Shutdown();
  if (scan2map_seed_reader_) scan2map_seed_reader_->Shutdown();
  running_.store(false);
  queue_cv_.notify_all();
  global_cv_.notify_all();
  if (worker_thread_.joinable()) {
    if (worker_thread_.get_id() == std::this_thread::get_id()) {
      worker_thread_.detach();
    } else {
      worker_thread_.join();
    }
  }
  if (global_worker_thread_.joinable()) {
    if (global_worker_thread_.get_id() == std::this_thread::get_id()) {
      global_worker_thread_.detach();
    } else {
      global_worker_thread_.join();
    }
  }
}

bool LocalizationComponent::Init() {
  if (!cyber::common::GetProtoFromFile(config_file_path_, &config_) ||
      !ValidateConfig(config_)) {
    AERROR << "Invalid or unconfigured localization profile: "
           << config_file_path_;
    return false;
  }

  try {
    common::vehicle_calibration::Registry registry;
    if (!registry.LoadFromEnvironment()) {
      throw std::invalid_argument(
          "cannot load selected common vehicle calibration");
    }
    const auto* imu_cal = registry.FindSensor(config_.imu_sensor());
    const auto* lidar_cal = registry.FindSensor(config_.lidar_sensor());
    if (imu_cal == nullptr ||
        imu_cal->calibration.sensor_type() !=
            common::vehicle_calibration::IMU ||
        lidar_cal == nullptr ||
        lidar_cal->calibration.sensor_type() !=
            common::vehicle_calibration::LIDAR) {
      throw std::invalid_argument(
          "missing or mistyped IMU/LiDAR sensor in vehicle calibration");
    }
    imu_frame_ = imu_cal->calibration.frame_id();
    lidar_frame_ = lidar_cal->calibration.frame_id();

    const transform::TransformQuery query(transform::Buffer::Instance());
    imu_from_base_ = LookupStaticTransform(
        query, imu_frame_, config_.base_frame(), config_.static_tf_timeout_s());
    imu_from_lidar_ = LookupStaticTransform(query, imu_frame_, lidar_frame_,
                                            config_.static_tf_timeout_s());

    fast_lio2::FastLio2EstimatorConfig est_cfg;
    const auto& fe = config_.frontend();
    est_cfg.point_filter_num = fe.point_filter_num();
    est_cfg.blind_m = fe.blind_m();
    est_cfg.filter_size_surf_m = fe.filter_size_surf_m();
    est_cfg.filter_size_map_m = fe.filter_size_map_m();
    est_cfg.det_range_m = fe.det_range_m();
    est_cfg.cube_side_length_m = fe.cube_side_length_m();
    est_cfg.max_iteration = fe.max_iteration();
    est_cfg.extrinsic_est_en = fe.extrinsic_est_en();
    est_cfg.gyr_cov = fe.gyr_cov();
    est_cfg.acc_cov = fe.acc_cov();
    est_cfg.b_gyr_cov = fe.b_gyr_cov();
    est_cfg.b_acc_cov = fe.b_acc_cov();
    est_cfg.lidar_point_cov = fe.lidar_point_cov();
    est_cfg.imu_init_samples = fe.imu_init_samples();

    const auto& wd = config_.wheel_degeneracy();
    est_cfg.enable_wheel_fusion = wd.enable_wheel_fusion();
    est_cfg.enable_zupt = wd.enable_zupt();
    est_cfg.enable_nhc_on_degeneracy = wd.enable_nhc_on_degeneracy();
    est_cfg.wheel_speed_variance = wd.wheel_speed_variance();
    est_cfg.degraded_wheel_speed_variance = wd.degraded_wheel_speed_variance();
    est_cfg.wheel_max_accel_mps2 = wd.wheel_max_accel_mps2();
    est_cfg.enable_online_wheel_scale = wd.enable_online_wheel_scale();
    est_cfg.initial_wheel_scale = wd.initial_wheel_scale();
    est_cfg.enable_shadow_dr = wd.enable_shadow_dr();
    est_cfg.shadow_residual_warn_m = wd.shadow_residual_warn_m();
    est_cfg.scan_process_timeout_ms = wd.scan_process_timeout_ms();
    est_cfg.zupt_freeze_ikdtree = wd.zupt_freeze_ikdtree();
    est_cfg.nhc_lateral_variance = wd.nhc_lateral_variance();
    est_cfg.nhc_vertical_variance = wd.nhc_vertical_variance();
    est_cfg.wheel_innovation_gate = wd.wheel_innovation_gate();
    est_cfg.max_wheel_age_s = config_.max_chassis_age_s();
    est_cfg.zupt_speed_threshold_mps = wd.zupt_speed_threshold_mps();
    est_cfg.zupt_gyro_threshold_radps = wd.zupt_gyro_threshold_radps();
    est_cfg.zupt_accel_tolerance_mps2 = wd.zupt_accel_tolerance_mps2();
    est_cfg.zupt_dwell_s = wd.zupt_dwell_s();
    est_cfg.zupt_required_samples = wd.zupt_required_samples();
    est_cfg.zupt_velocity_variance = wd.zupt_velocity_variance();
    est_cfg.zupt_gyro_bias_variance = wd.zupt_gyro_bias_variance();
    est_cfg.lidar_degeneracy_min_features = wd.lidar_degeneracy_min_features();
    est_cfg.lidar_degeneracy_eigenvalue_threshold =
        wd.lidar_degeneracy_eigenvalue_threshold();
    est_cfg.lidar_wheel_velocity_diff_threshold_mps =
        wd.lidar_wheel_velocity_diff_threshold_mps();
    est_cfg.imu_from_lidar = imu_from_lidar_;
    est_cfg.imu_from_base = imu_from_base_;

    estimator_ = std::make_unique<fast_lio2::FastLio2WheelEstimator>();
    std::string error;
    if (!estimator_->Init(est_cfg, &error)) {
      throw std::invalid_argument(error);
    }

    SlidingWindowBufferOptions buf_opts;
    buf_opts.history_duration_ns = config_.buffer().history_duration_ns();
    buf_opts.history_capacity =
        static_cast<std::size_t>(config_.buffer().history_capacity());
    buf_opts.maximum_interpolation_gap_ns =
        config_.buffer().maximum_interpolation_gap_ns();
    buf_opts.calibration_yaw_warn_threshold_rad =
        config_.buffer().calibration_yaw_warn_threshold_rad();
    buf_opts.calibration_yaw_check_min_speed_mps =
        config_.buffer().calibration_yaw_check_min_speed_mps();
    buf_opts.calibration_yaw_check_max_wz_radps =
        config_.buffer().calibration_yaw_check_max_wz_radps();
    buffer_ = std::make_unique<SlidingWindowOdomBuffer>(buf_opts);

    global_manager_ =
        std::make_unique<global_alignment::GlobalAlignmentManager>();
    if (!global_manager_->Init(config_.global_alignment(), config_.odom_frame(),
                               config_.base_frame(), config_.diagnostic_only(),
                               &error)) {
      throw std::invalid_argument(error);
    }

    producer_session_ = "odom-" + std::to_string(SystemTimeNs());
    generation_ = 1;

    odometry_writer_ =
        node_->CreateWriter<LocalOdometryState>(config_.odometry_topic());
    status_writer_ =
        node_->CreateWriter<LocalOdometryStatus>(config_.status_topic());
    if (!odometry_writer_ || !status_writer_) {
      throw std::runtime_error("failed to create local ODOM writers");
    }
    if (!config_.odom_health_topic().empty()) {
      odom_health_writer_ =
          node_->CreateWriter<OdomHealth>(config_.odom_health_topic());
    }
    if (config_.publish_localization_estimate()) {
      pose_writer_ = node_->CreateWriter<LocalizationEstimate>(
          config_.localization_topic());
      if (!pose_writer_) {
        throw std::runtime_error(
            "failed to create LocalizationEstimate writer");
      }
    }
    if (config_.global_alignment().enabled()) {
      global_alignment_writer_ = node_->CreateWriter<GlobalAlignment>(
          config_.global_alignment_topic());
      if (!config_.global_alignment_health_topic().empty()) {
        global_alignment_health_writer_ =
            node_->CreateWriter<GlobalAlignmentHealth>(
                config_.global_alignment_health_topic());
      }
      if ((global_manager_->rtk_enabled() ||
           global_manager_->sdmap_enabled()) &&
          !config_.gnss_health_topic().empty()) {
        gnss_health_writer_ =
            node_->CreateWriter<GnssHealth>(config_.gnss_health_topic());
      }
      if (config_.global_alignment().scan2map().enabled() &&
          !config_.scan2map_diagnostic_topic().empty()) {
        scan2map_diag_writer_ = node_->CreateWriter<Scan2MapDiagnostic>(
            config_.scan2map_diagnostic_topic());
      }
    }
    if (config_.publish_tf()) {
      broadcaster_ = std::make_unique<transform::TransformBroadcaster>(node_);
    }

    query_odom2d_service_ =
        node_->CreateService<QueryOdom2dPoseRequest, QueryOdom2dPoseResponse>(
            config_.query_odom2d_service(),
            [this](const std::shared_ptr<QueryOdom2dPoseRequest>& req,
                   std::shared_ptr<QueryOdom2dPoseResponse>& res) {
              if (!req || !req->IsInitialized()) {
                res->set_status(RELATIVE_POSE_INVALID_REQUEST);
                res->set_detail("incomplete ODOM2D query request");
                return;
              }
              const auto r = buffer_->QueryOdom2dPose(req->time_unix_ns(),
                                                      req->producer_session(),
                                                      req->generation());
              res->set_status(r.status);
              res->set_detail(r.detail);
              if (r.status == RELATIVE_POSE_OK) {
                auto* p = res->mutable_odom_2d_pose();
                p->set_x(r.odom_2d.x);
                p->set_y(r.odom_2d.y);
                p->set_z(r.odom_2d.z);
                p->set_heading(r.odom_2d.heading);
                p->set_pitch(r.odom_2d.pitch);
                p->set_roll(r.odom_2d.roll);
                p->set_vx_flu(r.odom_2d.vx_flu);
                p->set_vy_flu(r.odom_2d.vy_flu);
                p->set_wz_base(r.odom_2d.wz_base);
                p->set_ax_flu(r.odom_2d.ax_flu);
                auto* q = res->mutable_orientation_odom3d_base();
                q->set_qx(r.orientation_odom3d_base.x());
                q->set_qy(r.orientation_odom3d_base.y());
                q->set_qz(r.orientation_odom3d_base.z());
                q->set_qw(r.orientation_odom3d_base.w());
                res->set_position_error_bound_m(r.position_error_bound_m);
                res->set_health(r.health);
                res->set_stationary(r.stationary);
              }
            });

    get_relative_pose_service_ =
        node_->CreateService<GetRelativePoseRequest, GetRelativePoseResponse>(
            config_.get_relative_pose_service(),
            [this](const std::shared_ptr<GetRelativePoseRequest>& req,
                   std::shared_ptr<GetRelativePoseResponse>& res) {
              if (!req || !req->IsInitialized()) {
                res->set_status(RELATIVE_POSE_INVALID_REQUEST);
                res->set_detail("incomplete relative-pose request");
                return;
              }
              const auto r = buffer_->GetRelativePose(
                  req->time_from_unix_ns(), req->time_to_unix_ns(),
                  req->producer_session(), req->generation());
              res->set_status(r.status);
              res->set_detail(r.detail);
              if (r.status == RELATIVE_POSE_OK) {
                auto* tr = res->mutable_translation();
                tr->set_x(r.base_to_from.translation().x());
                tr->set_y(r.base_to_from.translation().y());
                tr->set_z(r.base_to_from.translation().z());
                const Eigen::Quaterniond rot(r.base_to_from.linear());
                auto* qr = res->mutable_rotation();
                qr->set_qx(rot.x());
                qr->set_qy(rot.y());
                qr->set_qz(rot.z());
                qr->set_qw(rot.w());
                res->set_dx_2d(r.dx_2d);
                res->set_dy_2d(r.dy_2d);
                res->set_dheading_2d(r.dheading_2d);
              }
            });

    if (!query_odom2d_service_ || !get_relative_pose_service_) {
      throw std::runtime_error("failed to create ODOM query RPC services");
    }

    cyber::ReaderConfig imu_rc;
    imu_rc.channel_name = config_.imu_topic();
    imu_rc.pending_queue_size = 512;
    if (config_.imu_message_type() == LocalizationConfig::RAW_GNSS_IMU) {
      raw_imu_reader_ = node_->CreateReader<drivers::gnss::Imu>(
          imu_rc, [this](const std::shared_ptr<drivers::gnss::Imu>& msg) {
            OnRawImu(msg);
          });
    } else if (config_.imu_message_type() == LocalizationConfig::VANJEE_IMU) {
      imu_rc.qos_profile.set_depth(512);
      vanjee_imu_reader_ = node_->CreateReader<cyber::message::RawMessage>(
          imu_rc,
          [this](const std::shared_ptr<cyber::message::RawMessage>& msg) {
            OnVanjeeImu(msg);
          });
    } else {
      corrected_imu_reader_ = node_->CreateReader<CorrectedImu>(
          imu_rc, [this](const std::shared_ptr<CorrectedImu>& msg) {
            OnCorrectedImu(msg);
          });
    }

    cyber::ReaderConfig lidar_rc;
    lidar_rc.channel_name = config_.lidar_topic();
    lidar_rc.pending_queue_size =
        std::max(1, config_.frontend().max_pending_clouds());
    lidar_reader_ = node_->CreateReader<drivers::PointCloud>(
        lidar_rc, [this](const std::shared_ptr<drivers::PointCloud>& msg) {
          OnPointCloud(msg);
        });

    cyber::ReaderConfig chassis_rc;
    chassis_rc.channel_name = config_.chassis_topic();
    chassis_rc.pending_queue_size = 128;
    chassis_reader_ = node_->CreateReader<canbus::Chassis>(
        chassis_rc, [this](const std::shared_ptr<canbus::Chassis>& msg) {
          OnChassis(msg);
        });

    if ((!raw_imu_reader_ && !corrected_imu_reader_ && !vanjee_imu_reader_) ||
        !lidar_reader_ || !chassis_reader_) {
      throw std::runtime_error("failed to create sensor readers");
    }

    if (config_.global_alignment().enabled()) {
      if ((global_manager_->rtk_enabled() ||
           global_manager_->sdmap_enabled()) &&
          !config_.gnss_topic().empty()) {
        cyber::ReaderConfig gnss_rc;
        gnss_rc.channel_name = config_.gnss_topic();
        gnss_rc.pending_queue_size = 32;
        gnss_reader_ = node_->CreateReader<drivers::gnss::GnssBestPose>(
            gnss_rc,
            [this](const std::shared_ptr<drivers::gnss::GnssBestPose>& msg) {
              OnGnss(msg);
            });
      }
      if (global_manager_->rtk_enabled() &&
          !config_.gnss_heading_topic().empty()) {
        cyber::ReaderConfig head_rc;
        head_rc.channel_name = config_.gnss_heading_topic();
        head_rc.pending_queue_size = 32;
        heading_reader_ = node_->CreateReader<drivers::gnss::Heading>(
            head_rc,
            [this](const std::shared_ptr<drivers::gnss::Heading>& msg) {
              OnHeading(msg);
            });
      }
      if (global_manager_->rtk_enabled() &&
          !config_.gnss_diagnostics_topic().empty()) {
        cyber::ReaderConfig diag_rc;
        diag_rc.channel_name = config_.gnss_diagnostics_topic();
        diag_rc.pending_queue_size = 128;
        gnss_diagnostics_reader_ =
            node_->CreateReader<drivers::gnss::GnssDiagnostics>(
                diag_rc,
                [this](const std::shared_ptr<drivers::gnss::GnssDiagnostics>&
                           msg) { OnGnssDiagnostics(msg); });
        if (!gnss_diagnostics_reader_) {
          throw std::runtime_error("failed to create GNSS diagnostics reader");
        }
      }
      if (global_manager_->scan2map_enabled() &&
          !config_.global_alignment().scan2map().initial_pose_topic().empty()) {
        cyber::ReaderConfig seed_rc;
        seed_rc.channel_name =
            config_.global_alignment().scan2map().initial_pose_topic();
        seed_rc.pending_queue_size = 8;
        scan2map_seed_reader_ = node_->CreateReader<LocalizationEstimate>(
            seed_rc, [this](const std::shared_ptr<LocalizationEstimate>& msg) {
              OnScan2MapInitialPose(msg);
            });
      }
    }

    running_.store(true);
    worker_thread_ = std::thread(&LocalizationComponent::WorkerLoop, this);
    if (config_.global_alignment().enabled()) {
      global_worker_thread_ =
          std::thread(&LocalizationComponent::GlobalAlignmentLoop, this);
    }
    return true;
  } catch (const std::exception& e) {
    AERROR << "Mapless localization initialization failed: " << e.what();
    Clear();
    return false;
  }
}

void LocalizationComponent::EnqueueImu(
    const fast_lio2::FastLioImuSample& sample) {
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    const std::size_t max_imus = static_cast<std::size_t>(
        std::max(128, config_.frontend().max_pending_imus()));
    while (imu_queue_.size() >= max_imus) {
      imu_queue_.pop_front();
    }
    imu_queue_.push_back(sample);
  }
  queue_cv_.notify_one();
}

void LocalizationComponent::OnRawImu(
    const std::shared_ptr<drivers::gnss::Imu>& msg) {
  if (!msg || !msg->has_linear_acceleration() || !msg->has_angular_velocity()) {
    return;
  }
  const double sec =
      msg->has_measurement_time() && msg->measurement_time() > 0.0
          ? msg->measurement_time()
          : (msg->has_header() ? msg->header().timestamp_sec() : 0.0);
  if (!std::isfinite(sec) || sec <= 0.0) return;

  fast_lio2::FastLioImuSample sample;
  sample.measurement_time_unix_ns =
      static_cast<int64_t>(std::llround(sec * 1e9));
  sample.sequence = ++imu_seq_;
  sample.angular_velocity =
      Eigen::Vector3d(msg->angular_velocity().x(), msg->angular_velocity().y(),
                      msg->angular_velocity().z());
  sample.linear_acceleration = Eigen::Vector3d(msg->linear_acceleration().x(),
                                               msg->linear_acceleration().y(),
                                               msg->linear_acceleration().z());
  EnqueueImu(sample);
}

void LocalizationComponent::OnCorrectedImu(
    const std::shared_ptr<CorrectedImu>& msg) {
  if (!msg || !msg->has_imu()) return;
  const double sec =
      msg->has_measurement_time() && msg->measurement_time() > 0.0
          ? msg->measurement_time()
          : (msg->has_header() ? msg->header().timestamp_sec() : 0.0);
  const auto& imu = msg->imu();
  if (!std::isfinite(sec) || sec <= 0.0 || !imu.has_angular_velocity_vrf() ||
      !imu.has_linear_acceleration_vrf()) {
    return;
  }
  fast_lio2::FastLioImuSample sample;
  sample.measurement_time_unix_ns =
      static_cast<int64_t>(std::llround(sec * 1e9));
  sample.sequence = ++imu_seq_;
  // VRF is Right/Forward/Up -> FLU is (Forward, -Right, Up).
  sample.angular_velocity = Eigen::Vector3d(imu.angular_velocity_vrf().y(),
                                            -imu.angular_velocity_vrf().x(),
                                            imu.angular_velocity_vrf().z());
  sample.linear_acceleration = Eigen::Vector3d(
      imu.linear_acceleration_vrf().y(), -imu.linear_acceleration_vrf().x(),
      imu.linear_acceleration_vrf().z());
  EnqueueImu(sample);
}

void LocalizationComponent::OnVanjeeImu(
    const std::shared_ptr<cyber::message::RawMessage>& msg) {
  if (!msg) return;
  VanjeeImuWire wire;
  if (!wire.ParseFromString(msg->message) || !wire.has_measurement_time() ||
      !wire.has_linear_acceleration() || !wire.has_angular_velocity()) {
    return;
  }
  const double sec = wire.measurement_time();
  if (!std::isfinite(sec) || sec <= 0.0) return;

  fast_lio2::FastLioImuSample sample;
  sample.measurement_time_unix_ns =
      static_cast<int64_t>(std::llround(sec * 1e9));
  sample.sequence = ++imu_seq_;
  sample.angular_velocity =
      Eigen::Vector3d(wire.angular_velocity().x(), wire.angular_velocity().y(),
                      wire.angular_velocity().z());
  sample.linear_acceleration = Eigen::Vector3d(wire.linear_acceleration().x(),
                                               wire.linear_acceleration().y(),
                                               wire.linear_acceleration().z());
  EnqueueImu(sample);
}

void LocalizationComponent::OnPointCloud(
    const std::shared_ptr<drivers::PointCloud>& msg) {
  if (!msg || msg->point_size() <= 5) return;
  if (!lidar_frame_.empty() && msg->has_frame_id() &&
      !msg->frame_id().empty() && msg->frame_id() != lidar_frame_) {
    AWARN << "Ignoring LiDAR scan with unexpected frame_id=" << msg->frame_id()
          << " expected=" << lidar_frame_;
    return;
  }
  auto cloud = std::make_shared<PointCloudXYZI>();
  cloud->reserve(static_cast<std::size_t>(msg->point_size()));

  const int filter_num = std::max(1, config_.frontend().point_filter_num());
  const double blind2 =
      config_.frontend().blind_m() * config_.frontend().blind_m();
  uint64_t first_pt_ns = 0;
  uint64_t last_pt_ns = 0;
  int seen = 0;

  for (int i = 0; i < msg->point_size(); ++i) {
    const auto& src = msg->point(i);
    if (!std::isfinite(src.x()) || !std::isfinite(src.y()) ||
        !std::isfinite(src.z())) {
      continue;
    }
    const uint64_t pt_ns = src.timestamp();
    if (pt_ns == 0) continue;
    if (last_pt_ns > 0 && pt_ns < last_pt_ns) {
      AWARN << "Drop non-monotonic LiDAR scan";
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
    pt.curvature = static_cast<float>(static_cast<double>(pt_ns - first_pt_ns) *
                                      1e-6);  // ms
    cloud->push_back(pt);
  }
  if (cloud->size() <= 5 || last_pt_ns <= first_pt_ns) return;

  fast_lio2::FastLioPointCloudFrame frame;
  frame.scan_start_unix_ns = static_cast<int64_t>(first_pt_ns);
  frame.scan_end_unix_ns = static_cast<int64_t>(last_pt_ns);
  frame.sequence = ++lidar_seq_;
  frame.points = std::move(cloud);

  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    const std::size_t max_clouds = static_cast<std::size_t>(
        std::max(1, config_.frontend().max_pending_clouds()));
    while (cloud_queue_.size() >= max_clouds) {
      cloud_queue_.pop_front();
    }
    cloud_queue_.push_back(std::move(frame));
  }
  queue_cv_.notify_one();
}

void LocalizationComponent::OnChassis(
    const std::shared_ptr<canbus::Chassis>& msg) {
  if (!msg) return;
  fast_lio2::WheelAdapterConfig wheel_cfg;
  wheel_cfg.speed_variance = config_.wheel_degeneracy().wheel_speed_variance();
  wheel_cfg.slip_diff_threshold_mps =
      config_.wheel_degeneracy().wheel_slip_diff_threshold_mps();
  wheel_cfg.zupt_speed_threshold_mps =
      config_.wheel_degeneracy().zupt_speed_threshold_mps();
  wheel_cfg.can_delay_s = config_.wheel_degeneracy().can_delay_s();

  fast_lio2::WheelSample sample;
  std::string error;
  if (!fast_lio2::DecodeChassisWheelSample(*msg, wheel_cfg, SystemTimeNs(),
                                           ++wheel_seq_, &sample, &error)) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    while (wheel_queue_.size() >= 256) {
      wheel_queue_.pop_front();
    }
    wheel_queue_.push_back(sample);
  }
  queue_cv_.notify_one();
}

void LocalizationComponent::OnGnss(
    const std::shared_ptr<drivers::gnss::GnssBestPose>& msg) {
  if (!msg || !config_.global_alignment().enabled()) return;
  {
    std::lock_guard<std::mutex> lock(global_mutex_);
    while (global_gnss_queue_.size() >= 32) {
      global_gnss_queue_.pop_front();
    }
    global_gnss_queue_.push_back(*msg);
  }
  global_cv_.notify_one();
}

void LocalizationComponent::OnHeading(
    const std::shared_ptr<drivers::gnss::Heading>& msg) {
  if (!msg || !config_.global_alignment().enabled()) return;
  {
    std::lock_guard<std::mutex> lock(global_mutex_);
    while (global_heading_queue_.size() >= 32) {
      global_heading_queue_.pop_front();
    }
    global_heading_queue_.push_back(*msg);
  }
  global_cv_.notify_one();
}

void LocalizationComponent::OnGnssDiagnostics(
    const std::shared_ptr<drivers::gnss::GnssDiagnostics>& msg) {
  if (!msg || !config_.global_alignment().enabled()) return;
  {
    std::lock_guard<std::mutex> lock(global_mutex_);
    while (global_diagnostics_queue_.size() >= 128) {
      global_diagnostics_queue_.pop_front();
    }
    global_diagnostics_queue_.push_back(*msg);
  }
  global_cv_.notify_one();
}

void LocalizationComponent::OnScan2MapInitialPose(
    const std::shared_ptr<LocalizationEstimate>& msg) {
  if (!msg || !msg->has_pose() || !msg->has_measurement_time()) return;
  const auto& p = msg->pose();
  if (!p.has_position() || !p.has_orientation()) return;
  const int64_t ts_ns =
      static_cast<int64_t>(std::llround(msg->measurement_time() * 1e9));
  Eigen::Quaterniond q(p.orientation().qw(), p.orientation().qx(),
                       p.orientation().qy(), p.orientation().qz());
  if (ts_ns <= 0 || !q.coeffs().allFinite() || q.norm() < 1e-9) return;
  Eigen::Isometry3d tf = Eigen::Isometry3d::Identity();
  tf.translation() =
      Eigen::Vector3d(p.position().x(), p.position().y(), p.position().z());
  tf.linear() = q.normalized().toRotationMatrix();
  global_manager_->SubmitScan2MapManualSeed(ts_ns, config_.clock_id(), tf);
}

void LocalizationComponent::EnqueueScanForGlobalAlignment(
    const fast_lio2::L1OdomEstimate& l1) {
  if (!global_manager_ || !global_manager_->scan2map_enabled() ||
      !l1.deskewed_scan_base || l1.scan_end_unix_ns <= 0 ||
      l1.scan_sequence == 0) {
    return;
  }
  const auto q3d = buffer_->QueryOdom3dPose(l1.scan_end_unix_ns,
                                            producer_session_, generation_);
  if (q3d.status != RELATIVE_POSE_OK) return;

  PendingScanAlignment item;
  item.odom_at_scan.measurement_time_unix_ns = l1.scan_end_unix_ns;
  item.odom_at_scan.source_sequence = l1.scan_sequence;
  item.odom_at_scan.producer_session = q3d.producer_session;
  item.odom_at_scan.generation = q3d.generation;
  item.odom_at_scan.odom3d_from_base =
      l1.has_scan_pose ? (l1.scan_odom3d_from_imu * imu_from_base_)
                       : q3d.odom3d_from_base;
  item.odom_at_scan.odom_2d = q3d.odom_2d;
  item.odom_at_scan.health = q3d.health;
  item.deskewed_scan_base = l1.deskewed_scan_base;
  item.scan_sequence = l1.scan_sequence;

  {
    std::lock_guard<std::mutex> lock(global_mutex_);
    const std::size_t max_scans = static_cast<std::size_t>(
        std::max(1, config_.global_alignment().max_pending_scans()));
    while (global_scan_queue_.size() >= max_scans) {
      global_scan_queue_.pop_front();
    }
    global_scan_queue_.push_back(std::move(item));
  }
  global_cv_.notify_one();
}

void LocalizationComponent::WorkerLoop() {
  while (running_.load()) {
    std::deque<fast_lio2::FastLioImuSample> imus;
    std::deque<fast_lio2::WheelSample> wheels;
    std::deque<fast_lio2::FastLioPointCloudFrame> clouds;
    {
      std::unique_lock<std::mutex> lock(queue_mutex_);
      queue_cv_.wait(lock, [this]() {
        return !running_.load() || !imu_queue_.empty() ||
               !wheel_queue_.empty() || !cloud_queue_.empty();
      });
      if (!running_.load()) break;
      imus.swap(imu_queue_);
      wheels.swap(wheel_queue_);
      clouds.swap(cloud_queue_);
    }

    std::string error;
    for (auto& cloud : clouds) {
      estimator_->AddPointCloud(cloud, &error);
    }

    while (!imus.empty()) {
      const auto imu = imus.front();
      imus.pop_front();

      while (!wheels.empty() && wheels.front().measurement_time_unix_ns <=
                                    imu.measurement_time_unix_ns) {
        estimator_->AddWheel(wheels.front(), &error);
        wheels.pop_front();
      }

      const int64_t receive_ns = SystemTimeNs();
      fast_lio2::L1OdomEstimate l1;
      if (!estimator_->AddImu(imu, &l1, &error)) {
        PublishStatus(false, error, nullptr, nullptr);
        continue;
      }
      if (!l1.initialized) {
        PublishStatus(true, "waiting for IMU initialization", nullptr, &l1);
        continue;
      }

      OdomSample committed;
      if (l1.measurement_time_unix_ns > last_published_time_ns_ &&
          buffer_->AddL1Estimate(l1, imu_from_base_, producer_session_,
                                 generation_, config_.diagnostic_only(),
                                 &committed, &error)) {
        last_published_time_ns_ = committed.measurement_time_unix_ns;
        HandleCommittedSample(committed, receive_ns);
        PublishStatus(true, "", &committed, &l1);
      }

      fast_lio2::L1OdomEstimate refreshed;
      while (estimator_->ProcessPendingScan(&refreshed, &error)) {
        if (refreshed.initialized &&
            refreshed.measurement_time_unix_ns > last_published_time_ns_) {
          OdomSample scan_sample;
          if (buffer_->AddL1Estimate(
                  refreshed, imu_from_base_, producer_session_, generation_,
                  config_.diagnostic_only(), &scan_sample, &error)) {
            last_published_time_ns_ = scan_sample.measurement_time_unix_ns;
            HandleCommittedSample(scan_sample, SystemTimeNs());
            PublishStatus(true, "", &scan_sample, &refreshed);
          }
        }
        if (refreshed.initialized && refreshed.deskewed_scan_base) {
          EnqueueScanForGlobalAlignment(refreshed);
        }
      }
    }

    while (!wheels.empty()) {
      estimator_->AddWheel(wheels.front(), &error);
      wheels.pop_front();
    }
  }
}

void LocalizationComponent::GlobalAlignmentLoop() {
  std::deque<drivers::gnss::GnssBestPose> deferred_gnss;
  while (running_.load()) {
    std::deque<drivers::gnss::Heading> headings;
    std::deque<drivers::gnss::GnssDiagnostics> diagnostics;
    std::deque<drivers::gnss::GnssBestPose> gnss_msgs;
    std::deque<PendingScanAlignment> scan_msgs;
    {
      std::unique_lock<std::mutex> lock(global_mutex_);
      const auto predicate = [this]() {
        return !running_.load() || !global_heading_queue_.empty() ||
               !global_gnss_queue_.empty() || !global_scan_queue_.empty() ||
               !global_diagnostics_queue_.empty();
      };
      if (deferred_gnss.empty()) {
        global_cv_.wait(lock, predicate);
      } else {
        global_cv_.wait_for(lock, std::chrono::milliseconds(20), predicate);
      }
      if (!running_.load()) break;
      headings.swap(global_heading_queue_);
      diagnostics.swap(global_diagnostics_queue_);
      gnss_msgs.swap(global_gnss_queue_);
      scan_msgs.swap(global_scan_queue_);
    }

    for (const auto& h : headings) {
      global_manager_->UpdateHeading(h);
    }
    for (const auto& d : diagnostics) {
      if (global_manager_->UpdateGnssDiagnostics(d) && gnss_health_writer_) {
        gnss_health_writer_->Write(global_manager_->GetGnssHealth());
      }
    }

    OdomSample latest_odom;
    const bool has_latest_odom = buffer_->Latest(&latest_odom);
    for (const auto& g : gnss_msgs) {
      deferred_gnss.push_back(g);
    }
    while (deferred_gnss.size() > 32) {
      deferred_gnss.pop_front();
    }

    const int64_t future_hold_ns = 250'000'000LL;
    std::deque<drivers::gnss::GnssBestPose> still_future;
    for (const auto& g : deferred_gnss) {
      const int64_t t_ns =
          g.has_measurement_time() && std::isfinite(g.measurement_time())
              ? static_cast<int64_t>(std::llround(g.measurement_time() * 1e9))
              : 0;
      if (t_ns > 0 && has_latest_odom &&
          t_ns > latest_odom.measurement_time_unix_ns &&
          t_ns - latest_odom.measurement_time_unix_ns <= future_hold_ns) {
        still_future.push_back(g);
        continue;
      }
      PublishGlobalAlignment(global_manager_->ProcessGnss(g, *buffer_));
      if (gnss_health_writer_) {
        gnss_health_writer_->Write(global_manager_->GetGnssHealth());
      }
    }
    deferred_gnss.swap(still_future);

    for (const auto& s : scan_msgs) {
      Scan2MapDiagnostic diag;
      const auto est = global_manager_->ProcessScan(
          s.odom_at_scan, s.deskewed_scan_base, s.scan_sequence,
          config_.clock_id(), *buffer_,
          scan2map_diag_writer_ ? &diag : nullptr);
      PublishGlobalAlignment(est);
      if (scan2map_diag_writer_ && diag.IsInitialized()) {
        scan2map_diag_writer_->Write(diag);
      }
    }
  }
}

void LocalizationComponent::PublishGlobalAlignment(
    const global_alignment::GlobalAlignmentEstimate& est) {
  const int64_t now_ns = SystemTimeNs();
  if (global_alignment_writer_) {
    global_alignment_writer_->Write(
        global_alignment::EncodeGlobalAlignmentProto(est, now_ns));
  }
  if (global_alignment_health_writer_ && global_manager_) {
    global_alignment_health_writer_->Write(global_manager_->GetHealth(now_ns));
  }
}

void LocalizationComponent::HandleCommittedSample(const OdomSample& sample,
                                                  int64_t receive_ns) {
  const int64_t publish_ns = SystemTimeNs();
  const int64_t validity_ns =
      static_cast<int64_t>(std::llround(config_.validity_horizon_s() * 1e9));
  const auto odom_state = EncodeLocalOdometryState(
      sample, config_.odom_frame(), config_.base_frame(), config_.clock_id(),
      receive_ns, publish_ns, validity_ns);
  odometry_writer_->Write(odom_state);

  if (odom_health_writer_) {
    odom_health_writer_->Write(EncodeOdomHealth(sample, publish_ns));
  }
  if (pose_writer_) {
    pose_writer_->Write(EncodeLocalizationEstimate(
        sample, config_.odom_frame(), ++localization_seq_,
        static_cast<double>(publish_ns) * 1e-9));
  }
  if (broadcaster_) {
    apollo::transform::TransformStamped tf;
    FillTf(sample, config_.odom_frame(), config_.base_frame(), &tf);
    broadcaster_->SendTransform(tf);
  }
}

void LocalizationComponent::PublishStatus(bool accepted,
                                          const std::string& reason,
                                          const OdomSample* sample,
                                          const fast_lio2::L1OdomEstimate* l1) {
  LocalOdometryStatus status;
  status.set_accepted(accepted);
  status.set_status_time_unix_ns(SystemTimeNs());
  if (!reason.empty()) status.set_reason(reason);
  if (sample != nullptr) {
    status.set_measurement_time_unix_ns(sample->measurement_time_unix_ns);
    status.set_source_sequence(sample->source_sequence);
    status.set_producer_session(sample->producer_session);
    status.set_generation(sample->generation);
    status.set_health(sample->health);
    status.set_calibration_yaw_bias_rad(sample->calibration_yaw_bias_rad);
  } else if (l1 != nullptr) {
    status.set_measurement_time_unix_ns(l1->measurement_time_unix_ns);
    status.set_source_sequence(l1->source_sequence);
    status.set_producer_session(producer_session_);
    status.set_generation(generation_);
    status.set_health(ODOM_UNINITIALIZED);
  }
  if (l1 != nullptr) {
    status.set_effective_features(l1->effective_features);
    status.set_longitudinal_eigenvalue(l1->longitudinal_eigenvalue);
    status.set_wheel_residual_mps(l1->wheel_residual_mps);
  }
  status_writer_->Write(status);
}

}  // namespace apollo::localization::local_odom
