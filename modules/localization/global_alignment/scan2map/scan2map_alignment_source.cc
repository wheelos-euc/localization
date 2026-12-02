// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#include "modules/localization/global_alignment/scan2map/scan2map_alignment_source.h"

#include <algorithm>
#include <cmath>
#include <filesystem>  // NOLINT(build/c++17)
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "pcl/io/pcd_io.h"

#include "modules/localization/global_alignment/scan2map/sha256.h"
#include "modules/localization/global_alignment/scan2map/small_gicp_backend.h"

namespace apollo::localization::global_alignment {
namespace {

bool IsFinite(double v) { return std::isfinite(v); }

bool IsRigid(const Eigen::Isometry3d& tf) {
  return tf.matrix().allFinite() &&
         (tf.linear().transpose() * tf.linear())
             .isApprox(Eigen::Matrix3d::Identity(), 1e-6) &&
         std::abs(tf.linear().determinant() - 1.0) <= 1e-6;
}

scan2map::map::ScanToMapConfig BuildMatcherConfig(
    const local_odom::Scan2MapConfig& cfg, const std::string& base_frame) {
  scan2map::map::ScanToMapConfig m;
  m.map_frame = cfg.global_frame();
  m.base_frame = base_frame;
  m.cloud_frame = base_frame;
  m.calibration_id = "in_process_fast_lio2_base_v1";
  m.algorithm = scan2map::map::ScanMatchingAlgorithm::kPointToPlaneIcp;
  m.score_type = "point_to_plane_rmse_m";
  m.scan_voxel_size_m = cfg.scan_voxel_size_m();
  m.map_voxel_size_m = cfg.scan_voxel_size_m();
  m.normal_neighbors = cfg.normal_neighbors();
  m.icp_minimum_pairs = cfg.minimum_correspondences();
  m.icp_minimum_source_overlap = cfg.minimum_overlap();
  if (cfg.has_submap_search()) {
    m.icp_minimum_source_overlap = cfg.submap_search().low_overlap();
  }
  m.icp_minimum_target_overlap = cfg.minimum_overlap();
  m.icp_max_rmse_m = cfg.maximum_rmse_m();
  m.icp_maximum_correction_translation_m =
      cfg.maximum_correction_translation_m();
  m.icp_maximum_correction_rotation_rad = cfg.maximum_correction_rotation_rad();
  m.maximum_registration_points = cfg.maximum_scan_points();
  m.minimum_points = cfg.minimum_correspondences();
  m.local_window_radius_m = cfg.local_window_radius_m();
  m.window_cell_size_m = cfg.window_cell_size_m();
  m.maximum_cached_windows = cfg.maximum_cached_windows();
  m.enable_icp_profiling = cfg.enable_icp_profiling();
  return m;
}

scan2map::map::MapMetadata BuildMapMetadata(
    const local_odom::Scan2MapConfig& cfg, const std::string& base_frame) {
  scan2map::map::MapMetadata meta;
  meta.map_id = cfg.map_id();
  meta.version = cfg.map_version();
  meta.content_id = cfg.map_sha256();
  meta.map_frame = cfg.global_frame();
  meta.source_cloud_frame = base_frame;
  meta.reference_state = scan2map::map::MapReferenceState::kDiagnosticOnly;
  meta.integrity_verified = true;
  meta.physical_up_qualified = false;
  meta.independent_reference = false;
  return meta;
}

scan2map::map::DiagnosticRegionConfig BuildRegionConfig(
    const local_odom::Scan2MapConfig& cfg) {
  const auto& input = cfg.regional_search();
  const auto vec = [](const local_odom::Scan2MapPoint3d& p) {
    return Eigen::Vector3d(p.x(), p.y(), p.z());
  };
  scan2map::map::DiagnosticRegionConfig r;
  r.calibration_id = "in_process_fast_lio2_base_v1";
  r.field_minimum = vec(input.field_minimum());
  r.field_maximum = vec(input.field_maximum());
  r.search_minimum = vec(input.search_minimum());
  r.search_maximum = vec(input.search_maximum());
  r.observed_minimum = vec(input.observed_minimum());
  r.observed_maximum = vec(input.observed_maximum());
  r.yaw_minimum = input.yaw_minimum_rad();
  r.yaw_maximum = input.yaw_maximum_rad();
  r.tilt = Eigen::Quaterniond(input.tilt_qw(), input.tilt_qx(), input.tilt_qy(),
                              input.tilt_qz());
  r.field_resolution_m = input.field_resolution_m();
  r.distance_sigma_m = input.distance_sigma_m();
  r.inlier_distance_m = input.inlier_distance_m();
  return r;
}

scan2map::SubmapSearchConfig BuildSubmapConfig(
    const local_odom::Scan2MapConfig& cfg) {
  const auto& input = cfg.submap_search();
  scan2map::SubmapSearchConfig r;
  r.region = BuildRegionConfig(cfg);
  r.translation_step_m = Eigen::Vector3d(input.translation_step_m().x(),
                                         input.translation_step_m().y(),
                                         input.translation_step_m().z());
  r.yaw_step_rad = input.yaw_step_rad();
  r.maximum_grid_poses = input.maximum_grid_poses();
  r.grid_poses_per_scan = input.grid_poses_per_scan();
  r.coarse_points = input.coarse_points();
  r.minimum_coarse_points = input.minimum_coarse_points();
  r.maximum_coarse_range_m = input.maximum_coarse_range_m();
  r.coarse_minimum_overlap = input.coarse_minimum_overlap();
  r.minimum_observed_fraction = input.minimum_observed_fraction();
  r.maximum_candidates = input.maximum_candidates();
  r.candidate_distance_m = input.candidate_distance_m();
  r.candidate_yaw_rad = input.candidate_yaw_rad();
  r.minimum_scans = input.minimum_scans();
  r.minimum_duration_sec = input.minimum_duration_sec();
  r.maximum_duration_sec = input.maximum_duration_sec();
  r.minimum_translation_m = input.minimum_translation_m();
  r.minimum_rotation_rad = input.minimum_rotation_rad();
  r.voxel_size_m = input.voxel_size_m();
  r.maximum_scan_points = input.maximum_scan_points();
  r.maximum_submap_points = input.maximum_submap_points();
  r.high_overlap = input.high_overlap();
  r.minimum_overlap_gap = input.minimum_overlap_gap();
  return r;
}

std::optional<scan2map::GroundConstraintConfig> BuildGroundConfig(
    const local_odom::Scan2MapConfig& cfg) {
  if (!cfg.has_ground_constraint()) return std::nullopt;
  const auto& g = cfg.ground_constraint();
  if (!g.IsInitialized() || !g.map_up_declared()) {
    throw std::invalid_argument("ground constraint needs declared map up");
  }
  return scan2map::GroundConstraintConfig{g.base_height_m(),
                                          g.roll_rad(),
                                          g.pitch_rad(),
                                          g.weight(),
                                          g.maximum_height_error_m(),
                                          g.maximum_tilt_error_rad(),
                                          g.maximum_match_age_sec()};
}

scan2map::map::PointCloud::Ptr LoadVerifiedMap(
    const local_odom::Scan2MapConfig& cfg) {
  namespace fs = std::filesystem;
  std::error_code ec;
  const auto st = fs::status(cfg.map_pcd(), ec);
  if (ec || !fs::is_regular_file(st)) {
    throw std::runtime_error("scan2map PCD is not a readable regular file");
  }
  const auto sz = fs::file_size(cfg.map_pcd(), ec);
  if (ec || sz == 0 || sz > 256ULL * 1024 * 1024) {
    throw std::runtime_error("scan2map PCD exceeds 256 MiB limit");
  }
  const auto before_hash = scan2map::Sha256File(cfg.map_pcd());
  if (before_hash != cfg.map_sha256()) {
    throw std::runtime_error("scan2map PCD SHA-256 mismatch");
  }
  auto cloud = std::make_shared<scan2map::map::PointCloud>();
  if (pcl::io::loadPCDFile(cfg.map_pcd(), *cloud) < 0 || cloud->empty() ||
      cloud->size() > 2'000'000) {
    throw std::runtime_error("scan2map PCD failed to load or exceeds 2M pts");
  }
  for (const auto& pt : cloud->points) {
    if (!IsFinite(pt.x) || !IsFinite(pt.y) || !IsFinite(pt.z)) {
      throw std::runtime_error("scan2map PCD contains non-finite points");
    }
  }
  if (scan2map::Sha256File(cfg.map_pcd()) != before_hash) {
    throw std::runtime_error("scan2map PCD changed during load");
  }
  return cloud;
}

void WritePose3dProto(const Eigen::Isometry3d& tf,
                      local_odom::Pose3dTransform* out) {
  out->set_x(tf.translation().x());
  out->set_y(tf.translation().y());
  out->set_z(tf.translation().z());
  const Eigen::Quaterniond q(tf.linear());
  out->set_qx(q.x());
  out->set_qy(q.y());
  out->set_qz(q.z());
  out->set_qw(q.w());
}

}  // namespace

bool Scan2MapAlignmentSource::Init(
    const local_odom::Scan2MapConfig& config, const std::string& odom_frame,
    const std::string& base_frame, bool diagnostic_only, std::string* error,
    scan2map::map::DiagnosticRegistrationFactory factory) {
  config_ = config;
  odom_frame_ = odom_frame;
  base_frame_ = base_frame;
  diagnostic_only_ = diagnostic_only;
  Reset();
  alignment_.reset();
  submap_search_.reset();
  submap_matcher_.reset();
  submap_extra_matchers_.clear();
  tiled_map_.reset();
  overview_cloud_.reset();
  active_tile_.reset();

  if (!config_.enabled()) {
    if (error != nullptr) error->clear();
    return true;
  }

  try {
    if (config_.map_pcd().empty() || config_.map_id().empty() ||
        config_.map_version().empty() || config_.global_frame().empty() ||
        config_.map_sha256().size() != 64 ||
        config_.map_sha256().find_first_not_of("0123456789abcdef") !=
            std::string::npos ||
        !IsFinite(config_.valid_radius_m()) ||
        config_.valid_radius_m() <= 0.0) {
      throw std::invalid_argument("invalid scan2map identity or SHA-256");
    }

    const auto matcher_cfg = BuildMatcherConfig(config_, base_frame_);
    auto reg_factory = std::move(factory);
    if (!reg_factory && config_.enable_small_gicp()) {
      reg_factory = scan2map::SmallGicpFactory(
          matcher_cfg, static_cast<int>(config_.small_gicp_threads()));
    }

    alignment_ = std::make_unique<scan2map::Scan2MapAlignment>(
        matcher_cfg, config_.smoothing_time_constant_sec(),
        config_.has_quality_full_weight_rmse_m()
            ? std::optional<double>(config_.quality_full_weight_rmse_m())
            : std::nullopt,
        BuildGroundConfig(config_),
        config_.has_quality_full_weight_condition_ratio()
            ? std::optional<double>(
                  config_.quality_full_weight_condition_ratio())
            : std::nullopt,
        reg_factory);

    if (config_.has_tile_map()) {
      tiled_map_ = std::make_unique<scan2map::TiledMap>(
          config_.tile_map().manifest_path(),
          config_.tile_map().manifest_sha256(),
          config_.tile_map().maximum_snapshot_points());
      if (tiled_map_->overview_sha256() != config_.map_sha256()) {
        throw std::invalid_argument("tiled overview SHA-256 mismatch");
      }
    }

    auto cloud = LoadVerifiedMap(config_);
    if (tiled_map_) overview_cloud_ = cloud;
    const auto metadata = BuildMapMetadata(config_, base_frame_);

    std::string cfg_err;
    if (config_.has_submap_search()) {
      if (!config_.has_regional_search() || config_.has_tile_map()) {
        throw std::invalid_argument(
            "submap_search requires regional_search and forbids tile_map");
      }
      submap_search_ = std::make_unique<scan2map::SubmapRelocalizer>(
          BuildSubmapConfig(config_), metadata, *cloud);
      submap_matcher_ = std::make_unique<scan2map::map::ScanToMapLocalizer>(
          matcher_cfg, reg_factory);
      if (!submap_matcher_->Configure(metadata, cloud, &cfg_err)) {
        throw std::runtime_error("submap matcher config failed: " + cfg_err);
      }
      const uint32_t workers = std::clamp<uint32_t>(
          config_.submap_search().verification_workers(), 1U, 4U);
      for (uint32_t i = 1; i < workers; ++i) {
        auto extra = std::make_unique<scan2map::map::ScanToMapLocalizer>(
            matcher_cfg, reg_factory);
        if (!extra->Configure(metadata, cloud, &cfg_err)) {
          throw std::runtime_error("submap extra matcher failed: " + cfg_err);
        }
        submap_extra_matchers_.push_back(std::move(extra));
      }
    }

    const auto region =
        config_.has_regional_search() && !config_.has_submap_search()
            ? std::optional<scan2map::map::DiagnosticRegionConfig>(
                  BuildRegionConfig(config_))
            : std::nullopt;
    if (!alignment_->Configure(metadata, std::move(cloud), &cfg_err,
                               region ? &*region : nullptr)) {
      throw std::runtime_error("scan2map alignment configure failed: " +
                               cfg_err);
    }

    if (config_.has_seed_timestamp_ns() && config_.has_seed_x() &&
        config_.has_seed_y() && config_.has_seed_z() && config_.has_seed_qx() &&
        config_.has_seed_qy() && config_.has_seed_qz() &&
        config_.has_seed_qw()) {
      Eigen::Quaterniond q(config_.seed_qw(), config_.seed_qx(),
                           config_.seed_qy(), config_.seed_qz());
      const Eigen::Vector3d t(config_.seed_x(), config_.seed_y(),
                              config_.seed_z());
      if (!t.allFinite() || !q.coeffs().allFinite() || q.norm() < 1e-9) {
        throw std::invalid_argument("configured scan2map seed is invalid");
      }
      Eigen::Isometry3d seed = Eigen::Isometry3d::Identity();
      seed.translation() = t;
      seed.linear() = q.normalized().toRotationMatrix();
      SubmitManualSeed(config_.seed_timestamp_ns(), "unix", seed);
    }

    if (error != nullptr) error->clear();
    return true;
  } catch (const std::exception& e) {
    if (error != nullptr) *error = e.what();
    return false;
  }
}

void Scan2MapAlignmentSource::ResetTracking() {
  if (alignment_) alignment_->Reset();
  if (submap_search_) submap_search_->Reset();
  seed_initialized_ = false;
  seed_failure_reported_ = false;
  consecutive_failures_ = 0;
  search_retry_frames_ = 0;
}

void Scan2MapAlignmentSource::Reset() {
  ResetTracking();
  std::lock_guard<std::mutex> lock(seed_mutex_);
  has_pending_seed_ = false;
  pending_seed_timestamp_ns_ = 0;
  pending_seed_clock_domain_.clear();
  pending_seed_ = Eigen::Isometry3d::Identity();
}

bool Scan2MapAlignmentSource::SubmitManualSeed(
    int64_t timestamp_ns, const std::string& clock_domain,
    const Eigen::Isometry3d& map_from_base) {
  if (timestamp_ns <= 0 || clock_domain.empty() || !IsRigid(map_from_base)) {
    return false;
  }
  std::lock_guard<std::mutex> lock(seed_mutex_);
  if (seed_initialized_) return false;
  has_pending_seed_ = true;
  pending_seed_timestamp_ns_ = timestamp_ns;
  pending_seed_clock_domain_ = clock_domain;
  pending_seed_ = map_from_base;
  return true;
}

void Scan2MapAlignmentSource::FillDiagnostic(
    int64_t timestamp_ns, const std::string& status, const std::string& detail,
    const scan2map::MatchResult* match, local_odom::Scan2MapDiagnostic* diag) {
  if (diag == nullptr) return;
  diag->Clear();
  diag->set_sequence(++diagnostic_seq_);
  diag->set_measurement_time_ns(timestamp_ns);
  diag->set_map_id(config_.map_id());
  diag->set_map_version(config_.map_version());
  diag->set_status(status);
  diag->set_detail(detail);
  diag->set_diagnostic_only(true);
  diag->set_covariance_calibrated(false);
  if (match == nullptr) return;
  diag->set_score_type(match->registration.score_type);
  diag->set_score(match->registration.score);
  diag->set_source_overlap(match->registration.source_overlap);
  diag->set_target_overlap(match->registration.target_overlap);
  diag->set_processing_time_ms(match->registration.processing_time_ms);
  diag->set_geometry_full_rank(match->registration.geometry_full_rank);
  diag->set_hessian_min_eigenvalue(match->registration.hessian_min_eigenvalue);
  diag->set_hessian_condition_number(
      match->registration.hessian_condition_number);
  diag->set_correction_weight(match->correction_weight);
  if (match->map_from_odom) {
    WritePose3dProto(*match->map_from_odom, diag->mutable_map_from_odom());
  }
  if (match->map_from_base) {
    WritePose3dProto(*match->map_from_base, diag->mutable_map_from_base());
  }
  if (IsRigid(match->registration.map_from_base)) {
    WritePose3dProto(match->registration.map_from_base,
                     diag->mutable_raw_map_from_base());
  }
}

GlobalAlignmentEstimate Scan2MapAlignmentSource::ProcessScan(
    const local_odom::OdomSample& odom_at_scan,
    const scan2map::map::PointCloud::ConstPtr& deskewed_scan_base,
    uint64_t scan_sequence, const std::string& clock_domain,
    const local_odom::SlidingWindowOdomBuffer& odom_buffer,
    local_odom::Scan2MapDiagnostic* diagnostic_out) {
  GlobalAlignmentEstimate out;
  out.measurement_time_unix_ns = odom_at_scan.measurement_time_unix_ns;
  out.odom_session = odom_at_scan.producer_session;
  out.odom_generation = odom_at_scan.generation;
  out.global_frame = config_.global_frame();
  out.odom_frame = odom_frame_;
  out.source_type = local_odom::GLOBAL_ALIGNMENT_SCAN2MAP;
  out.valid_radius_m = config_.valid_radius_m();
  out.diagnostic_only = diagnostic_only_;

  if (!config_.enabled() || !alignment_) {
    out.reason = "scan2map_disabled";
    return out;
  }
  if (!deskewed_scan_base || deskewed_scan_base->empty() ||
      odom_at_scan.measurement_time_unix_ns <= 0 ||
      odom_at_scan.producer_session.empty() || odom_at_scan.generation == 0 ||
      scan_sequence == 0) {
    out.reason = "invalid_scan2map_input";
    return out;
  }

  scan2map::OdomPose odom_pose;
  odom_pose.timestamp_ns = odom_at_scan.measurement_time_unix_ns;
  odom_pose.clock_domain = clock_domain;
  odom_pose.session = odom_at_scan.producer_session;
  odom_pose.generation = odom_at_scan.generation;
  odom_pose.odom_from_base = odom_at_scan.odom3d_from_base;

  scan2map::DeskewedScan scan;
  scan.timestamp_ns = odom_at_scan.measurement_time_unix_ns;
  scan.clock_domain = clock_domain;
  scan.session = odom_at_scan.producer_session;
  scan.generation = odom_at_scan.generation;
  scan.sequence = scan_sequence;
  scan.cloud_frame = base_frame_;
  scan.points = deskewed_scan_base;

  if (!seed_initialized_) {
    if (submap_search_) {
      if (search_retry_frames_ > 0) {
        --search_retry_frames_;
        out.reason = "submap_retry_cooldown";
        FillDiagnostic(scan.timestamp_ns, out.reason, "", nullptr,
                       diagnostic_out);
        return out;
      }
      std::vector<scan2map::map::ScanToMapLocalizer*> extras;
      extras.reserve(submap_extra_matchers_.size());
      for (const auto& m : submap_extra_matchers_) extras.push_back(m.get());
      const auto submap_res = submap_search_->Observe(
          odom_pose, scan, submap_matcher_.get(), {}, extras);
      if (!submap_res.map_from_base) {
        if (submap_res.status != "searching" &&
            submap_res.status != "waiting_for_motion") {
          search_retry_frames_ = config_.relocalization_retry_interval_frames();
        }
        out.reason = "submap_relocalization:" + submap_res.status;
        FillDiagnostic(scan.timestamp_ns, submap_res.status, submap_res.detail,
                       nullptr, diagnostic_out);
        return out;
      }
      std::string init_err;
      if (!alignment_->Initialize(odom_pose, odom_pose.timestamp_ns,
                                  odom_pose.clock_domain,
                                  *submap_res.map_from_base, &init_err)) {
        out.reason = "submap_seed_rejected:" + init_err;
        FillDiagnostic(scan.timestamp_ns, "seed_rejected", init_err, nullptr,
                       diagnostic_out);
        return out;
      }
      seed_initialized_ = true;
    } else if (config_.has_regional_search()) {
      const auto reg_res = alignment_->Relocalize(odom_pose, scan);
      if (!reg_res.map_from_base) {
        if (reg_res.status == "attempt_budget_exhausted") {
          alignment_->NextRegionalSearchCycle();
          search_retry_frames_ = config_.relocalization_retry_interval_frames();
        } else if (reg_res.status != "searching") {
          alignment_->RetryRegionalSearch();
        }
        out.reason = "regional_relocalization:" + reg_res.status;
        FillDiagnostic(scan.timestamp_ns, reg_res.status, reg_res.message,
                       nullptr, diagnostic_out);
        return out;
      }
      std::string init_err;
      if (!alignment_->Initialize(odom_pose, odom_pose.timestamp_ns,
                                  odom_pose.clock_domain,
                                  *reg_res.map_from_base, &init_err)) {
        out.reason = "regional_seed_rejected:" + init_err;
        FillDiagnostic(scan.timestamp_ns, "seed_rejected", init_err, nullptr,
                       diagnostic_out);
        return out;
      }
      seed_initialized_ = true;
    } else {
      bool match_seed = false;
      Eigen::Isometry3d seed = Eigen::Isometry3d::Identity();
      std::string seed_clock;
      int64_t seed_ts = 0;
      {
        std::lock_guard<std::mutex> lock(seed_mutex_);
        if (has_pending_seed_ &&
            odom_pose.timestamp_ns >= pending_seed_timestamp_ns_) {
          match_seed = true;
          seed = pending_seed_;
          seed_clock = pending_seed_clock_domain_;
          seed_ts = pending_seed_timestamp_ns_;
        }
      }
      if (!match_seed) {
        out.reason = "waiting_for_seed";
        FillDiagnostic(scan.timestamp_ns, out.reason, "", nullptr,
                       diagnostic_out);
        return out;
      }
      // Look up ODOM pose at seed timestamp when seed precedes current scan.
      scan2map::OdomPose seed_odom = odom_pose;
      if (seed_ts != odom_pose.timestamp_ns) {
        const auto q3d = odom_buffer.QueryOdom3dPose(seed_ts, odom_pose.session,
                                                     odom_pose.generation);
        if (q3d.status != local_odom::RELATIVE_POSE_OK) {
          out.reason = "seed_odom_unavailable:" + q3d.detail;
          FillDiagnostic(scan.timestamp_ns, "seed_rejected", out.reason,
                         nullptr, diagnostic_out);
          return out;
        }
        seed_odom.timestamp_ns = seed_ts;
        seed_odom.odom_from_base = q3d.odom3d_from_base;
      }
      std::string init_err;
      if (!alignment_->Initialize(seed_odom, seed_ts, seed_clock, seed,
                                  &init_err)) {
        out.reason = "manual_seed_rejected:" + init_err;
        if (!seed_failure_reported_) {
          seed_failure_reported_ = true;
          FillDiagnostic(scan.timestamp_ns, "seed_rejected", init_err, nullptr,
                         diagnostic_out);
        }
        return out;
      }
      seed_initialized_ = true;
    }
  }

  if (tiled_map_) {
    const auto pred = alignment_->PredictMapFromBase(odom_pose);
    if (pred) {
      const auto tile_res =
          tiled_map_->Request(pred->translation().x(), pred->translation().y());
      if (tile_res.status == scan2map::TiledMap::Status::kReady &&
          (!active_tile_ || *active_tile_ != tile_res.key)) {
        std::string rep_err;
        if (alignment_->ReplaceMap(BuildMapMetadata(config_, base_frame_),
                                   tile_res.cloud, &rep_err)) {
          active_tile_ = tile_res.key;
        }
      } else if (tile_res.status == scan2map::TiledMap::Status::kUnavailable &&
                 overview_cloud_ && active_tile_) {
        std::string rep_err;
        if (alignment_->ReplaceMap(BuildMapMetadata(config_, base_frame_),
                                   overview_cloud_, &rep_err)) {
          active_tile_.reset();
        }
      }
    }
  }

  const auto match = alignment_->Match(odom_pose, scan);
  FillDiagnostic(scan.timestamp_ns, match.reason, match.detail, &match,
                 diagnostic_out);

  if (!match.map_from_odom) {
    ++consecutive_failures_;
    out.reason = "scan2map_match_failed:" + match.reason;
    if ((config_.has_regional_search() || config_.has_submap_search()) &&
        consecutive_failures_ >= config_.relocalization_failure_limit()) {
      ResetTracking();
      out.reason = "scan2map_relocalization_triggered";
    }
    return out;
  }

  if (!match.registration.valid || !match.registration.geometry_full_rank ||
      !match.registration.observability_available) {
    out.reason = "scan2map_no_independent_full_rank_observation";
    return out;
  }

  consecutive_failures_ = 0;

  // Re-anchor at latest available ODOM sample of the same epoch so the
  // tangent-plane ODOM2D alignment reflects current vehicle surface pose.
  local_odom::OdomSample anchor = odom_at_scan;
  local_odom::OdomSample latest;
  if (odom_buffer.Latest(&latest) &&
      latest.producer_session == odom_at_scan.producer_session &&
      latest.generation == odom_at_scan.generation) {
    anchor = latest;
  }

  Eigen::Isometry3d global_from_base = Eigen::Isometry3d::Identity();
  if (!ProjectGlobal3dToOdom2dPair(
          anchor.odom3d_from_base, anchor.odom_2d, *match.map_from_odom,
          &out.odom2d_from_global, &out.global_from_odom2d,
          &global_from_base)) {
    out.reason = "scan2map_projection_failed";
    return out;
  }
  out.measurement_time_unix_ns = anchor.measurement_time_unix_ns;
  out.global_from_odom3d = *match.map_from_odom;
  out.global_from_base = global_from_base;
  out.confidence = std::clamp(
      match.correction_weight * match.registration.source_overlap * 1.5, 0.2,
      0.99);
  out.valid = true;
  out.reason = match.reason;
  out.source_detail =
      "rmse=" + std::to_string(match.registration.score) +
      ",overlap=" + std::to_string(match.registration.source_overlap);

  out.odom_2d_anchor = anchor.odom_2d;
  out.global_base_x = global_from_base.translation().x();
  out.global_base_y = global_from_base.translation().y();
  out.global_base_yaw = std::atan2(global_from_base.linear()(1, 0),
                                   global_from_base.linear()(0, 0));
  out.has_yaw_observation = true;
  out.high_confidence_reanchor =
      match.registration.geometry_full_rank && match.correction_weight > 0.2;
  const double w = std::max(0.1, match.correction_weight);
  const double sigma_xy =
      std::max(0.03, match.registration.score) / std::sqrt(w);
  const double sigma_yaw = std::max(0.005, 0.03 / std::sqrt(w));
  out.observation_cov_xy = Eigen::Matrix2d::Identity() * (sigma_xy * sigma_xy);
  out.observation_yaw_var_rad2 = sigma_yaw * sigma_yaw;
  return out;
}

}  // namespace apollo::localization::global_alignment
