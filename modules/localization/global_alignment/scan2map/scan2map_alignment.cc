// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0.

#include "modules/localization/global_alignment/scan2map/scan2map_alignment.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

namespace apollo::localization::scan2map {
namespace {

bool Rigid(const Eigen::Isometry3d& value) {
  return value.matrix().allFinite() &&
         (value.linear().transpose() * value.linear())
             .isApprox(Eigen::Matrix3d::Identity(), 1e-6) &&
         std::abs(value.linear().determinant() - 1.0) <= 1e-6;
}

bool Valid(const OdomPose& pose) {
  return pose.timestamp_ns > 0 && !pose.clock_domain.empty() &&
         !pose.session.empty() && pose.generation > 0 &&
         Rigid(pose.odom_from_base);
}

Eigen::Matrix3d Skew(const Eigen::Vector3d& value) {
  Eigen::Matrix3d result;
  result << 0.0, -value.z(), value.y(), value.z(), 0.0, -value.x(), -value.y(),
      value.x(), 0.0;
  return result;
}

Eigen::Isometry3d Interpolate(const Eigen::Isometry3d& from,
                              const Eigen::Isometry3d& to, double alpha) {
  const Eigen::Isometry3d delta = from.inverse() * to;
  const Eigen::AngleAxisd rotation(delta.linear());
  const Eigen::Vector3d omega = rotation.angle() * rotation.axis();
  const double theta = omega.norm();
  const Eigen::Matrix3d skew = Skew(omega);
  const double inverse_coefficient =
      theta < 1e-4
          ? 1.0 / 12.0 + theta * theta / 720.0
          : (1.0 - 0.5 * theta / std::tan(0.5 * theta)) / (theta * theta);
  const Eigen::Vector3d velocity = (Eigen::Matrix3d::Identity() - 0.5 * skew +
                                    inverse_coefficient * skew * skew) *
                                   delta.translation();
  const Eigen::Vector3d scaled_omega = alpha * omega;
  const double scaled_theta = scaled_omega.norm();
  const Eigen::Matrix3d scaled_skew = Skew(scaled_omega);
  const double squared = scaled_theta * scaled_theta;
  const double a = scaled_theta < 1e-4
                       ? 0.5 - squared / 24.0
                       : (1.0 - std::cos(scaled_theta)) / squared;
  const double b =
      scaled_theta < 1e-4
          ? 1.0 / 6.0 - squared / 120.0
          : (scaled_theta - std::sin(scaled_theta)) / (squared * scaled_theta);
  Eigen::Isometry3d step = Eigen::Isometry3d::Identity();
  if (scaled_theta > 0.0)
    step.linear() = Eigen::AngleAxisd(scaled_theta, scaled_omega / scaled_theta)
                        .toRotationMatrix();
  step.translation() = (Eigen::Matrix3d::Identity() + a * scaled_skew +
                        b * scaled_skew * scaled_skew) *
                       (alpha * velocity);
  return from * step;
}

std::optional<Eigen::Isometry3d> ConstrainGround(
    const Eigen::Isometry3d& pose, const GroundConstraintConfig& config) {
  const double horizontal =
      std::hypot(pose.linear()(0, 0), pose.linear()(1, 0));
  if (horizontal < 1e-6 ||
      std::abs(pose.translation().z() - config.base_height_m) >
          config.maximum_height_error_m)
    return std::nullopt;
  const double yaw = std::atan2(pose.linear()(1, 0), pose.linear()(0, 0));
  const Eigen::Quaterniond target(
      Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(config.pitch_rad, Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(config.roll_rad, Eigen::Vector3d::UnitX()));
  const Eigen::Quaterniond input(pose.linear());
  if (input.angularDistance(target) > config.maximum_tilt_error_rad)
    return std::nullopt;
  Eigen::Isometry3d result = pose;
  result.translation().z() +=
      config.weight * (config.base_height_m - result.translation().z());
  result.linear() = input.slerp(config.weight, target).toRotationMatrix();
  return result;
}

}  // namespace

AlignmentSmoother::AlignmentSmoother(double time_constant_sec)
    : time_constant_sec_(time_constant_sec) {
  if (!std::isfinite(time_constant_sec_) || time_constant_sec_ < 0.0)
    throw std::invalid_argument("invalid alignment smoothing time constant");
}

Eigen::Isometry3d AlignmentSmoother::Update(int64_t timestamp_ns,
                                            const Eigen::Isometry3d& target,
                                            double weight) {
  if (timestamp_ns <= 0 || !Rigid(target) || !std::isfinite(weight) ||
      weight < 0.0 || weight > 1.0 ||
      (output_ && timestamp_ns <= last_timestamp_ns_))
    throw std::invalid_argument("invalid alignment smoothing input");
  if (!output_) {
    output_ = target;
  } else {
    const double dt = (timestamp_ns - last_timestamp_ns_) * 1e-9;
    const double alpha = time_constant_sec_ == 0.0
                             ? weight
                             : -std::expm1(-weight * dt / time_constant_sec_);
    output_ = Interpolate(*output_, target, alpha);
  }
  last_timestamp_ns_ = timestamp_ns;
  return *output_;
}

void AlignmentSmoother::Reset() {
  output_.reset();
  last_timestamp_ns_ = 0;
}

Scan2MapAlignment::Scan2MapAlignment(
    const map::ScanToMapConfig& config, double smoothing_time_constant_sec,
    std::optional<double> full_weight_rmse_m,
    std::optional<GroundConstraintConfig> ground,
    std::optional<double> full_weight_condition_ratio,
    map::DiagnosticRegistrationFactory registration_factory)
    : matcher_(config, std::move(registration_factory)),
      smoother_(smoothing_time_constant_sec),
      regional_frame_supported_(config.cloud_frame == config.base_frame &&
                                config.base_from_cloud.matrix().isApprox(
                                    Eigen::Matrix4d::Identity(), 1e-12)),
      full_weight_rmse_m_(full_weight_rmse_m),
      maximum_rmse_m_(config.icp_max_rmse_m),
      full_weight_condition_ratio_(full_weight_condition_ratio),
      minimum_condition_ratio_(config.icp_condition_ratio),
      ground_(ground) {
  if (full_weight_rmse_m_ &&
      (!std::isfinite(*full_weight_rmse_m_) || *full_weight_rmse_m_ < 0.0 ||
       !std::isfinite(maximum_rmse_m_) ||
       *full_weight_rmse_m_ >= maximum_rmse_m_))
    throw std::invalid_argument("invalid correction weight RMSE bounds");
  if (full_weight_condition_ratio_ &&
      (config.algorithm != map::ScanMatchingAlgorithm::kPointToPlaneIcp ||
       !std::isfinite(minimum_condition_ratio_) ||
       minimum_condition_ratio_ <= 0.0 ||
       !std::isfinite(*full_weight_condition_ratio_) ||
       *full_weight_condition_ratio_ <= minimum_condition_ratio_ ||
       *full_weight_condition_ratio_ > 1.0))
    throw std::invalid_argument("invalid correction weight condition bounds");
  if (ground_ &&
      (!std::isfinite(ground_->base_height_m) ||
       !std::isfinite(ground_->roll_rad) ||
       !std::isfinite(ground_->pitch_rad) ||
       std::abs(ground_->roll_rad) > std::acos(-1.0) ||
       std::abs(ground_->pitch_rad) >= std::acos(-1.0) / 2.0 ||
       !std::isfinite(ground_->weight) || ground_->weight <= 0 ||
       ground_->weight > 1 || !std::isfinite(ground_->maximum_height_error_m) ||
       ground_->maximum_height_error_m <= 0 ||
       !std::isfinite(ground_->maximum_tilt_error_rad) ||
       ground_->maximum_tilt_error_rad <= 0 ||
       ground_->maximum_tilt_error_rad > std::acos(-1.0) ||
       !std::isfinite(ground_->maximum_match_age_sec) ||
       ground_->maximum_match_age_sec <= 0))
    throw std::invalid_argument("invalid ground constraint");
}

bool Scan2MapAlignment::Configure(const map::MapMetadata& metadata,
                                  map::PointCloud::ConstPtr map_cloud,
                                  std::string* error,
                                  const map::DiagnosticRegionConfig* region) {
  Reset();
  configured_ = false;
  regional_search_.reset();
  if (metadata.reference_state != map::MapReferenceState::kDiagnosticOnly) {
    if (error) *error = "indoor baseline requires a diagnostic-only map";
    return false;
  }
  if (region && !regional_frame_supported_) {
    if (error) *error = "regional search requires base-frame scan points";
    return false;
  }
  configured_ = matcher_.Configure(metadata, map_cloud, error);
  if (configured_) metadata_ = metadata;
  if (configured_ && region) {
    try {
      regional_search_ = std::make_unique<map::DiagnosticRegionalSearch>(
          *region, metadata, *map_cloud);
    } catch (const std::exception& exception) {
      configured_ = false;
      if (error) *error = exception.what();
    }
  }
  return configured_;
}

map::DiagnosticRegionResult Scan2MapAlignment::Relocalize(
    const OdomPose& odom, const DeskewedScan& scan) {
  if (!configured_ || !regional_search_ || !Valid(odom) ||
      scan.timestamp_ns != odom.timestamp_ns ||
      scan.clock_domain != odom.clock_domain || scan.session != odom.session ||
      scan.generation != odom.generation || scan.sequence == 0 || !scan.points)
    throw std::invalid_argument("invalid regional relocalization input");
  namespace unified = ::openloc::localization::unified;
  unified::LocalState local;
  const double seconds = odom.timestamp_ns / 1e9;
  local.stamp = {seconds, seconds, scan.sequence, odom.clock_domain};
  local.epoch = {odom.session, odom.generation};
  local.position = odom.odom_from_base.translation();
  local.orientation = Eigen::Quaterniond(odom.odom_from_base.linear());
  local.valid = true;
  local.covariance_model_valid = false;
  local.uncertainty_qualified = false;
  map::ScanToMapRequest request;
  request.timestamp_ns = scan.timestamp_ns;
  request.clock_domain = scan.clock_domain;
  request.cloud_frame = scan.cloud_frame;
  request.deskewed = true;
  request.cloud = scan.points;
  return regional_search_->Observe(local, scan.sequence, request, &matcher_);
}

void Scan2MapAlignment::RetryRegionalSearch() {
  if (regional_search_) regional_search_->Retry();
}

void Scan2MapAlignment::NextRegionalSearchCycle() {
  if (regional_search_) regional_search_->NextCycle();
}

std::optional<Eigen::Isometry3d> Scan2MapAlignment::PredictMapFromBase(
    const OdomPose& odom) const {
  if (!alignment_ || !Valid(odom) || odom.clock_domain != clock_domain_ ||
      odom.session != session_ || odom.generation != generation_)
    return std::nullopt;
  return *alignment_ * odom.odom_from_base;
}

std::optional<MatchResult> Scan2MapAlignment::PredictSmoothed(
    const OdomPose& odom, int64_t max_age_ns) const {
  std::lock_guard<std::mutex> lock(prediction_mutex_);
  if (!prediction_ || !Valid(odom) || max_age_ns <= 0 ||
      odom.clock_domain != prediction_->clock_domain ||
      odom.session != prediction_->session ||
      odom.generation != prediction_->generation ||
      odom.timestamp_ns < prediction_->last_match_time_ns ||
      odom.timestamp_ns - prediction_->last_match_time_ns > max_age_ns)
    return std::nullopt;
  MatchResult result;
  result.reason = "odom_prediction";
  result.detail =
      "last accepted map match age_ns=" +
      std::to_string(odom.timestamp_ns - prediction_->last_match_time_ns);
  result.map_from_odom = prediction_->map_from_odom;
  result.map_from_base = *result.map_from_odom * odom.odom_from_base;
  return result;
}

bool Scan2MapAlignment::ReplaceMap(const map::MapMetadata& metadata,
                                   map::PointCloud::ConstPtr cloud,
                                   std::string* error) {
  if (metadata.map_id != metadata_.map_id ||
      metadata.version != metadata_.version ||
      metadata.map_frame != metadata_.map_frame ||
      metadata.source_cloud_frame != metadata_.source_cloud_frame ||
      metadata.reference_state != map::MapReferenceState::kDiagnosticOnly ||
      !metadata.integrity_verified) {
    if (error) *error = "replacement map identity does not match";
    return false;
  }
  configured_ = matcher_.Configure(metadata, std::move(cloud), error);
  return configured_;
}

bool Scan2MapAlignment::Initialize(const OdomPose& odom,
                                   int64_t seed_timestamp_ns,
                                   const std::string& seed_clock_domain,
                                   const Eigen::Isometry3d& map_from_base,
                                   std::string* error) {
  Reset();
  if (!configured_ || !Valid(odom) || !Rigid(map_from_base) ||
      seed_timestamp_ns != odom.timestamp_ns ||
      seed_clock_domain != odom.clock_domain) {
    if (error) *error = "map, valid odometry, and same-time seed are required";
    return false;
  }
  alignment_ = map_from_base * odom.odom_from_base.inverse();
  clock_domain_ = odom.clock_domain;
  session_ = odom.session;
  generation_ = odom.generation;
  last_time_ns_ = odom.timestamp_ns;
  if (error) error->clear();
  return true;
}

MatchResult Scan2MapAlignment::Match(const OdomPose& odom,
                                     const DeskewedScan& scan,
                                     const CommitGuard& commit_guard) {
  MatchResult output;
  if (!configured_ || !alignment_) {
    output.reason = "not_initialized";
    return output;
  }
  if (!Valid(odom) || odom.clock_domain != clock_domain_ ||
      odom.session != session_ || odom.generation != generation_) {
    Reset();
    output.reason = "odometry_epoch_or_pose_invalid";
    return output;
  }
  if (scan.clock_domain != clock_domain_ || scan.session != session_ ||
      scan.generation != generation_) {
    output.reason = "scan_epoch_mismatch";
    return output;
  }
  if (scan.timestamp_ns != odom.timestamp_ns ||
      scan.timestamp_ns < last_time_ns_ ||
      (last_sequence_ > 0 && scan.timestamp_ns == last_time_ns_) ||
      scan.sequence == 0 || scan.sequence <= last_sequence_) {
    output.reason = "scan_time_or_sequence_invalid";
    return output;
  }
  last_time_ns_ = scan.timestamp_ns;
  last_sequence_ = scan.sequence;
  map::ScanToMapRequest request;
  request.timestamp_ns = scan.timestamp_ns;
  request.clock_domain = scan.clock_domain;
  request.cloud_frame = scan.cloud_frame;
  request.deskewed = true;
  request.cloud = scan.points;
  request.map_from_base_initial = *alignment_ * odom.odom_from_base;
  output.registration = matcher_.Match(request);
  const auto commit = [&commit_guard](const std::function<void()>& action) {
    if (commit_guard) return commit_guard(action);
    action();
    return true;
  };
  if (!output.registration.valid || !output.registration.converged ||
      output.registration.ambiguous ||
      !output.registration.geometry_full_rank ||
      !output.registration.observability_available ||
      !Rigid(output.registration.map_from_base)) {
    output.reason = output.registration.reason.empty()
                        ? "registration_not_full_pose"
                        : output.registration.reason;
    output.detail = output.registration.detail;
    if (ground_ && last_match_time_ns_ > 0 &&
        (scan.timestamp_ns - last_match_time_ns_) * 1e-9 <=
            ground_->maximum_match_age_sec) {
      const auto predicted = *alignment_ * odom.odom_from_base;
      const auto constrained = ConstrainGround(predicted, *ground_);
      if (constrained) {
        const auto candidate = *constrained * odom.odom_from_base.inverse();
        if (!commit([&] {
              output.map_from_odom =
                  smoother_.Update(scan.timestamp_ns, candidate);
              output.map_from_base =
                  *output.map_from_odom * odom.odom_from_base;
              StorePrediction(*output.map_from_odom);
              output.reason = "ground_constrained_odometry";
              output.detail =
                  "map match rejected; bounded ODOM/ground prediction";
            }))
          output.reason = "match_result_stale";
      }
    }
    return output;
  }
  if (full_weight_rmse_m_) {
    if (!std::isfinite(output.registration.score)) {
      output.reason = "quality_invalid";
      return output;
    }
    output.correction_weight =
        std::clamp((maximum_rmse_m_ - output.registration.score) /
                       (maximum_rmse_m_ - *full_weight_rmse_m_),
                   0.0, 1.0);
    if (output.correction_weight == 0.0) {
      output.reason = "quality_rejected";
      return output;
    }
  }
  if (full_weight_condition_ratio_) {
    const double condition = output.registration.hessian_condition_number;
    if (!std::isfinite(condition) || condition < 1.0) {
      output.reason = "quality_invalid";
      return output;
    }
    const double weight = std::clamp(
        (1.0 / condition - minimum_condition_ratio_) /
            (*full_weight_condition_ratio_ - minimum_condition_ratio_),
        0.0, 1.0);
    output.correction_weight = std::min(output.correction_weight, weight);
    if (output.correction_weight == 0.0) {
      output.reason = "quality_rejected";
      return output;
    }
  }
  auto output_pose = output.registration.map_from_base;
  if (ground_) {
    const auto constrained = ConstrainGround(output_pose, *ground_);
    if (!constrained) {
      output.reason = "ground_constraint_rejected";
      output.detail = "map pose violates configured height or tilt bounds";
      return output;
    }
    output_pose = *constrained;
  }
  if (!commit([&] {
        alignment_ =
            output.registration.map_from_base * odom.odom_from_base.inverse();
        const auto output_alignment =
            output_pose * odom.odom_from_base.inverse();
        output.map_from_odom = smoother_.Update(
            scan.timestamp_ns, output_alignment, output.correction_weight);
        output.map_from_base = *output.map_from_odom * odom.odom_from_base;
        last_match_time_ns_ = scan.timestamp_ns;
        StorePrediction(*output.map_from_odom);
        output.reason = "diagnostic_match";
      }))
    output.reason = "match_result_stale";
  return output;
}

void Scan2MapAlignment::Reset() {
  {
    std::lock_guard<std::mutex> lock(prediction_mutex_);
    prediction_.reset();
  }
  alignment_.reset();
  smoother_.Reset();
  if (regional_search_) regional_search_->Restart();
  clock_domain_.clear();
  session_.clear();
  generation_ = 0;
  last_sequence_ = 0;
  last_time_ns_ = 0;
  last_match_time_ns_ = 0;
}

void Scan2MapAlignment::StorePrediction(
    const Eigen::Isometry3d& map_from_odom) {
  std::lock_guard<std::mutex> lock(prediction_mutex_);
  prediction_ = PredictionState{map_from_odom, last_match_time_ns_,
                                clock_domain_, session_, generation_};
}

}  // namespace apollo::localization::scan2map
