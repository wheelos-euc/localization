// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0.

#include "modules/localization/global_alignment/scan2map/submap_relocalizer.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <exception>
#include <limits>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "modules/localization/global_alignment/scan2map/core/likelihood_field.h"
#include "pcl/filters/voxel_grid.h"

namespace apollo::localization::scan2map {
namespace {
namespace unified = ::openloc::localization::unified;

bool Rigid(const Eigen::Isometry3d& pose) {
  return pose.matrix().allFinite() &&
         (pose.linear().transpose() * pose.linear())
             .isApprox(Eigen::Matrix3d::Identity(), 1e-6) &&
         std::abs(pose.linear().determinant() - 1.0) < 1e-6;
}

bool Fraction(double x) { return std::isfinite(x) && x >= 0.0 && x <= 1.0; }

double RotationDistance(const Eigen::Isometry3d& a,
                        const Eigen::Isometry3d& b) {
  return Eigen::Quaterniond(a.linear())
      .angularDistance(Eigen::Quaterniond(b.linear()));
}

struct Candidate {
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  double overlap = 0.0;
  double residual = 0.0;
  size_t order = 0;
};

}  // namespace

class SubmapRelocalizer::Impl {
 public:
  Impl(const SubmapSearchConfig& config, const map::MapMetadata& metadata,
       const map::PointCloud& cloud)
      : config_(config) {
    const auto& r = config.region;
    if (!metadata.integrity_verified ||
        metadata.reference_state != map::MapReferenceState::kDiagnosticOnly ||
        r.calibration_id.empty() || !r.search_minimum.allFinite() ||
        !r.search_maximum.allFinite() ||
        (r.search_maximum.array() <= r.search_minimum.array()).any() ||
        !config.translation_step_m.allFinite() ||
        (config.translation_step_m.array() <= 0.0).any() ||
        !std::isfinite(r.yaw_minimum) || !std::isfinite(r.yaw_maximum) ||
        r.yaw_minimum >= r.yaw_maximum || r.yaw_minimum < -std::acos(-1.0) ||
        r.yaw_maximum > std::acos(-1.0) || !r.tilt.coeffs().allFinite() ||
        std::abs(r.tilt.norm() - 1.0) > 1e-9 ||
        !std::isfinite(config.yaw_step_rad) || config.yaw_step_rad <= 0 ||
        !config.maximum_grid_poses || !config.grid_poses_per_scan ||
        !config.coarse_points || !config.minimum_coarse_points ||
        config.minimum_coarse_points > config.coarse_points ||
        !std::isfinite(config.maximum_coarse_range_m) ||
        config.maximum_coarse_range_m <= 0 || !config.maximum_candidates ||
        !Fraction(config.coarse_minimum_overlap) ||
        !Fraction(config.minimum_observed_fraction) ||
        config.minimum_observed_fraction == 0 ||
        !Fraction(config.high_overlap) || config.high_overlap == 0 ||
        !Fraction(config.minimum_overlap_gap) ||
        !std::isfinite(config.candidate_distance_m) ||
        config.candidate_distance_m <= 0 ||
        !std::isfinite(config.candidate_yaw_rad) ||
        config.candidate_yaw_rad <= 0 || config.minimum_scans < 2 ||
        !std::isfinite(config.minimum_duration_sec) ||
        config.minimum_duration_sec <= 0 ||
        !std::isfinite(config.maximum_duration_sec) ||
        config.maximum_duration_sec < config.minimum_duration_sec ||
        !std::isfinite(config.minimum_translation_m) ||
        config.minimum_translation_m < 0 ||
        !std::isfinite(config.minimum_rotation_rad) ||
        config.minimum_rotation_rad < 0 ||
        (config.minimum_translation_m == 0 &&
         config.minimum_rotation_rad == 0) ||
        !std::isfinite(config.voxel_size_m) || config.voxel_size_m <= 0 ||
        !config.maximum_scan_points ||
        config.maximum_submap_points < config.maximum_scan_points ||
        !std::isfinite(r.inlier_distance_m) || r.inlier_distance_m <= 0 ||
        r.inlier_distance_m >= 3.0)
      throw std::invalid_argument(
          "invalid bounded submap search configuration");

    unified::FieldConfig field;
    field.identity = {metadata.map_id, metadata.version, metadata.map_frame,
                      r.calibration_id};
    field.minimum = r.field_minimum;
    field.maximum = r.field_maximum;
    field.support_regions = {{"search", r.search_minimum, r.search_maximum}};
    field.observed_regions = {
        {"observed", r.observed_minimum, r.observed_maximum}};
    field.resolution = r.field_resolution_m;
    field.maximum_distance = 3.0;
    field.maximum_cells = 500000;
    field.maximum_map_points = 2000000;
    const auto result = unified::LikelihoodField::Build(cloud, field, &field_);
    if (!result.ok()) throw std::invalid_argument(result.message);
    if (r.inlier_distance_m <= field_->quantization_radius())
      throw std::invalid_argument("inlier distance below field quantization");

    total_ = 1;
    for (size_t i = 0; i < 4; ++i) {
      const double width = i < 3 ? r.search_maximum[i] - r.search_minimum[i]
                                 : r.yaw_maximum - r.yaw_minimum;
      const double step =
          i < 3 ? config.translation_step_m[i] : config.yaw_step_rad;
      const double count =
          i < 3 ? std::floor(width / step) + 1 : std::ceil(width / step);
      if (!std::isfinite(count) || count < 1 ||
          count > static_cast<double>(config.maximum_grid_poses) ||
          total_ > config.maximum_grid_poses / static_cast<size_t>(count))
        throw std::invalid_argument(
            "search grid exceeds configured pose budget");
      dimensions_[i] = static_cast<size_t>(count);
      total_ *= dimensions_[i];
    }
  }

  SubmapSearchResult Observe(
      const OdomPose& odom, const DeskewedScan& scan,
      map::ScanToMapLocalizer* matcher,
      const std::function<bool()>& still_fresh,
      const std::vector<map::ScanToMapLocalizer*>& extra_matchers) {
    if (!matcher || !matcher->ready() || !Rigid(odom.odom_from_base) ||
        odom.timestamp_ns <= 0 || odom.clock_domain.empty() ||
        odom.session.empty() || !odom.generation ||
        scan.timestamp_ns != odom.timestamp_ns ||
        scan.clock_domain != odom.clock_domain ||
        scan.session != odom.session || scan.generation != odom.generation ||
        !scan.sequence || scan.cloud_frame.empty() || !scan.points ||
        scan.points->empty())
      throw std::invalid_argument("invalid submap input");
    if (extra_matchers.size() > 3)
      throw std::invalid_argument("too many submap matchers");
    for (size_t i = 0; i < extra_matchers.size(); ++i) {
      if (!extra_matchers[i] || !extra_matchers[i]->ready() ||
          extra_matchers[i] == matcher ||
          std::find(extra_matchers.begin(), extra_matchers.begin() + i,
                    extra_matchers[i]) != extra_matchers.begin() + i)
        throw std::invalid_argument("invalid submap matcher set");
    }
    if (anchor_) {
      if (odom.clock_domain != clock_ || odom.session != session_ ||
          odom.generation != generation_ || scan.cloud_frame != frame_ ||
          odom.timestamp_ns <= last_time_ || scan.sequence <= last_sequence_) {
        Reset();
        return Status("epoch_or_order_invalid");
      }
      if ((odom.timestamp_ns - anchor_time_) * 1e-9 >
          config_.maximum_duration_sec) {
        Reset();
        return Status("submap_expired");
      }
    } else {
      anchor_ = odom.odom_from_base;
      anchor_time_ = odom.timestamp_ns;
      clock_ = odom.clock_domain;
      session_ = odom.session;
      generation_ = odom.generation;
      frame_ = scan.cloud_frame;
    }
    for (const auto& p : *scan.points)
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        Reset();
        return Status("nonfinite_scan");
      }
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setLeafSize(config_.voxel_size_m, config_.voxel_size_m,
                      config_.voxel_size_m);
    voxel.setInputCloud(scan.points);
    map::PointCloud filtered;
    voxel.filter(filtered);
    if (filtered.empty()) {
      Reset();
      return Status("empty_scan");
    }
    const size_t stride = std::max<size_t>(
        1, (filtered.size() + config_.maximum_scan_points - 1) /
               config_.maximum_scan_points);
    const size_t count = (filtered.size() + stride - 1) / stride;
    if (count > config_.maximum_submap_points - submap_->size()) {
      Reset();
      return Status("submap_point_budget_exhausted");
    }
    const Eigen::Isometry3d anchor_from_base =
        anchor_->inverse() * odom.odom_from_base;
    for (size_t i = 0; i < filtered.size(); i += stride) {
      const auto& p = filtered[i];
      const Eigen::Vector3d transformed =
          anchor_from_base * Eigen::Vector3d(p.x, p.y, p.z);
      submap_->emplace_back(transformed.x(), transformed.y(), transformed.z());
    }
    if (scans_ == 0) {
      std::vector<Eigen::Vector3d> within_range;
      within_range.reserve(filtered.size());
      const double maximum_squared =
          config_.maximum_coarse_range_m * config_.maximum_coarse_range_m;
      for (const auto& point : filtered) {
        const Eigen::Vector3d p(point.x, point.y, point.z);
        if (p.squaredNorm() <= maximum_squared) within_range.push_back(p);
      }
      const size_t coarse_stride = std::max<size_t>(
          1, (within_range.size() + config_.coarse_points - 1) /
                 config_.coarse_points);
      for (size_t i = 0; i < within_range.size(); i += coarse_stride)
        coarse_.push_back(within_range[i]);
      if (coarse_.size() < config_.minimum_coarse_points) {
        Reset();
        return Status("coarse_scan_too_small");
      }
    }
    ++scans_;
    last_time_ = odom.timestamp_ns;
    last_sequence_ = scan.sequence;
    const size_t end =
        next_ + std::min(config_.grid_poses_per_scan, total_ - next_);
    while (next_ < end) Score(next_++);
    if (next_ != total_) return Status("searching");
    if (!selected_) {
      if (insufficient_coverage_ != 0) {
        const auto result = Status("coverage_incomplete");
        Reset();
        return result;
      }
      std::sort(scored_.begin(), scored_.end(),
                [](const Candidate& a, const Candidate& b) {
                  return a.overlap != b.overlap ? a.overlap > b.overlap
                                                : a.order < b.order;
                });
      for (const auto& candidate : scored_) {
        bool duplicate = false;
        for (const auto& selected : candidates_)
          if (Similar(candidate.pose, selected.pose)) {
            duplicate = true;
            break;
          }
        if (!duplicate) {
          if (candidates_.size() == config_.maximum_candidates) {
            const auto result = Status("candidate_budget_exhausted");
            Reset();
            return result;
          }
          candidates_.push_back(candidate);
        }
      }
      selected_ = true;
      scored_.clear();
      if (candidates_.empty()) {
        const auto result = Status("no_candidates");
        Reset();
        return result;
      }
    }
    const auto delta = anchor_->inverse() * odom.odom_from_base;
    const bool moved =
        (config_.minimum_translation_m > 0 &&
         delta.translation().norm() >= config_.minimum_translation_m) ||
        (config_.minimum_rotation_rad > 0 &&
         RotationDistance(Eigen::Isometry3d::Identity(), delta) >=
             config_.minimum_rotation_rad);
    if (scans_ < config_.minimum_scans ||
        (odom.timestamp_ns - anchor_time_) * 1e-9 <
            config_.minimum_duration_sec ||
        !moved)
      return Status("waiting_for_motion");

    // Reuse nearby map windows while preserving the original ranking below.
    std::vector<size_t> order(candidates_.size());
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(), [this](size_t a, size_t b) {
      const auto& x = candidates_[a].pose.translation();
      const auto& y = candidates_[b].pose.translation();
      return x.x() != y.x() ? x.x() < y.x() : x.y() < y.y();
    });
    std::vector<std::optional<Candidate>> matches(candidates_.size());
    std::vector<map::ScanToMapLocalizer*> matchers{matcher};
    matchers.insert(matchers.end(), extra_matchers.begin(),
                    extra_matchers.end());
    const size_t workers = std::min(matchers.size(), order.size());
    std::atomic<bool> cancelled{false};
    std::vector<std::exception_ptr> errors(workers);
    auto verify = [&](size_t worker) {
      try {
        const size_t begin = order.size() * worker / workers;
        const size_t end = order.size() * (worker + 1) / workers;
        for (size_t j = begin; j < end && !cancelled.load(); ++j) {
          if (still_fresh && !still_fresh()) {
            cancelled.store(true);
            return;
          }
          const auto i = order[j];
          const auto& candidate = candidates_[i];
          map::ScanToMapRequest request;
          request.timestamp_ns = anchor_time_;
          request.clock_domain = clock_;
          request.cloud_frame = frame_;
          request.deskewed = true;
          request.cloud = submap_;
          request.map_from_base_initial = candidate.pose;
          const auto match = matchers[worker]->Match(request);
          if (!match.valid || !match.converged || match.ambiguous ||
              !match.geometry_full_rank || !match.observability_available ||
              !Rigid(match.map_from_base) ||
              !std::isfinite(match.source_overlap) ||
              !std::isfinite(match.score))
            continue;
          matches[i] = Candidate{match.map_from_base, match.source_overlap,
                                 match.score, candidate.order};
        }
      } catch (...) {
        errors[worker] = std::current_exception();
        cancelled.store(true);
      }
    };
    std::vector<std::thread> threads;
    try {
      for (size_t i = 1; i < workers; ++i) threads.emplace_back(verify, i);
      verify(0);
    } catch (...) {
      cancelled.store(true);
      for (auto& thread : threads) thread.join();
      throw;
    }
    for (auto& thread : threads) thread.join();
    for (const auto& error : errors)
      if (error) std::rethrow_exception(error);
    if (!cancelled.load() && still_fresh && !still_fresh())
      cancelled.store(true);
    if (cancelled.load()) {
      const auto result = Status("verification_expired");
      Reset();
      return result;
    }
    std::vector<Candidate> verified;
    for (const auto& match : matches) {
      if (!match) continue;
      const auto& refined = *match;
      auto duplicate = std::find_if(verified.begin(), verified.end(),
                                    [&](const Candidate& other) {
                                      return Similar(other.pose, refined.pose);
                                    });
      if (duplicate == verified.end()) {
        verified.push_back(refined);
      } else if (refined.overlap > duplicate->overlap ||
                 (refined.overlap == duplicate->overlap &&
                  refined.residual < duplicate->residual)) {
        *duplicate = refined;
      }
    }
    std::sort(verified.begin(), verified.end(),
              [](const Candidate& a, const Candidate& b) {
                return a.overlap != b.overlap ? a.overlap > b.overlap
                                              : a.residual < b.residual;
              });
    if (verified.empty() || verified.front().overlap < config_.high_overlap)
      return Status("verification_failed");
    if (verified.size() > 1 && verified.front().overlap - verified[1].overlap <=
                                   config_.minimum_overlap_gap)
      return Status("ambiguous");
    auto output = Status("diagnostic_proposal");
    output.map_from_base = verified.front().pose * delta;
    return output;
  }

  void Reset() {
    anchor_.reset();
    clock_.clear();
    session_.clear();
    frame_.clear();
    generation_ = 0;
    anchor_time_ = last_time_ = 0;
    last_sequence_ = 0;
    next_ = scans_ = insufficient_coverage_ = 0;
    coarse_.clear();
    scored_.clear();
    candidates_.clear();
    selected_ = false;
    submap_.reset(new map::PointCloud);
  }

 private:
  bool Similar(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b) const {
    return (a.translation() - b.translation()).norm() <=
               config_.candidate_distance_m &&
           RotationDistance(a, b) <= config_.candidate_yaw_rad;
  }

  void Score(size_t index) {
    size_t index_copy = index;
    std::array<size_t, 4> cell;
    for (size_t i = 0; i < 4; ++i) {
      cell[i] = index_copy % dimensions_[i];
      index_copy /= dimensions_[i];
    }
    Candidate candidate;
    candidate.order = index;
    const auto& region = config_.region;
    for (size_t i = 0; i < 3; ++i)
      candidate.pose.translation()[i] =
          region.search_minimum[i] + cell[i] * config_.translation_step_m[i];
    const double yaw = region.yaw_minimum + cell[3] * config_.yaw_step_rad;
    candidate.pose.linear() =
        (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * region.tilt)
            .toRotationMatrix();
    size_t observed = 0, inliers = 0;
    for (const auto& p : coarse_) {
      double distance = 0.0;
      if (field_->Query(candidate.pose * p, &distance) ==
          unified::FieldCellStatus::OBSERVED) {
        ++observed;
        if (distance <= region.inlier_distance_m) ++inliers;
      }
    }
    const double observed_fraction =
        static_cast<double>(observed) / coarse_.size();
    const double lower_overlap = static_cast<double>(inliers) / coarse_.size();
    const double upper_overlap =
        static_cast<double>(inliers + coarse_.size() - observed) /
        coarse_.size();
    if (observed_fraction < config_.minimum_observed_fraction ||
        lower_overlap < config_.coarse_minimum_overlap) {
      if (upper_overlap >= config_.coarse_minimum_overlap)
        ++insufficient_coverage_;
      return;
    }
    candidate.overlap = lower_overlap;
    scored_.push_back(candidate);
  }

  SubmapSearchResult Status(const std::string& status) const {
    SubmapSearchResult result;
    result.status = status;
    result.grid_evaluated = next_;
    result.grid_total = total_;
    result.insufficient_coverage = insufficient_coverage_;
    result.candidates = candidates_.size();
    result.scans = scans_;
    return result;
  }

  SubmapSearchConfig config_;
  std::shared_ptr<const unified::LikelihoodField> field_;
  std::array<size_t, 4> dimensions_{};
  size_t total_ = 0;
  size_t next_ = 0;
  size_t scans_ = 0;
  size_t insufficient_coverage_ = 0;
  bool selected_ = false;
  std::optional<Eigen::Isometry3d> anchor_;
  int64_t anchor_time_ = 0;
  int64_t last_time_ = 0;
  uint64_t last_sequence_ = 0;
  std::string clock_, session_, frame_;
  uint64_t generation_ = 0;
  map::PointCloud::Ptr submap_{new map::PointCloud};
  std::vector<Eigen::Vector3d> coarse_;
  std::vector<Candidate> scored_, candidates_;
};

SubmapRelocalizer::SubmapRelocalizer(const SubmapSearchConfig& config,
                                     const map::MapMetadata& metadata,
                                     const map::PointCloud& cloud)
    : impl_(std::make_unique<Impl>(config, metadata, cloud)) {}
SubmapRelocalizer::~SubmapRelocalizer() = default;
SubmapSearchResult SubmapRelocalizer::Observe(
    const OdomPose& odom, const DeskewedScan& scan,
    map::ScanToMapLocalizer* matcher, const std::function<bool()>& still_fresh,
    const std::vector<map::ScanToMapLocalizer*>& extra_matchers) {
  return impl_->Observe(odom, scan, matcher, still_fresh, extra_matchers);
}
void SubmapRelocalizer::Reset() { impl_->Reset(); }

}  // namespace apollo::localization::scan2map
