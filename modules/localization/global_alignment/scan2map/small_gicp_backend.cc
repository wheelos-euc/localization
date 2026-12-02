// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0.

#include "modules/localization/global_alignment/scan2map/small_gicp_backend.h"

#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "small_gicp/ann/kdtree_omp.hpp"
#include "small_gicp/factors/gicp_factor.hpp"
#include "small_gicp/points/point_cloud.hpp"
#include "small_gicp/registration/reduction_omp.hpp"
#include "small_gicp/registration/registration.hpp"
#include "small_gicp/util/downsampling_omp.hpp"
#include "small_gicp/util/normal_estimation_omp.hpp"

namespace apollo::localization::scan2map {
namespace {

using Cloud = small_gicp::PointCloud;
using Tree = small_gicp::KdTree<Cloud>;

Cloud::Ptr Convert(const map::PointCloud& input) {
  auto output = std::make_shared<Cloud>();
  output->resize(input.size());
  for (size_t i = 0; i < input.size(); ++i) {
    const auto& point = input[i];
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z))
      throw std::invalid_argument("small_gicp input contains nonfinite points");
    output->point(i) = Eigen::Vector4d(point.x, point.y, point.z, 1.0);
  }
  return output;
}

class SmallGicpBackend final : public map::DiagnosticRegistrationBackend {
 public:
  SmallGicpBackend(const map::ScanToMapConfig& config, int threads)
      : config_(config), threads_(threads) {}

  bool Prepare(map::PointCloud::ConstPtr target, std::string* error) override {
    target_.reset();
    target_tree_.reset();
    if (!target || target->size() < config_.normal_neighbors) {
      if (error) *error = "small_gicp target has too few points";
      return false;
    }
    auto cloud = Convert(*target);
    auto tree =
        std::make_shared<Tree>(cloud, small_gicp::KdTreeBuilderOMP(threads_));
    small_gicp::estimate_covariances_omp(
        *cloud, *tree, static_cast<int>(config_.normal_neighbors), threads_);
    target_ = std::move(cloud);
    target_tree_ = std::move(tree);
    if (error) error->clear();
    return true;
  }

  map::DiagnosticRegistrationResult Align(
      map::PointCloud::ConstPtr source,
      const Eigen::Isometry3d& initial) override {
    map::DiagnosticRegistrationResult output;
    if (!target_ || !target_tree_ || !source ||
        source->size() < config_.normal_neighbors) {
      output.detail = "small_gicp target or source is not ready";
      return output;
    }
    auto raw = Convert(*source);
    auto cloud = small_gicp::voxelgrid_sampling_omp(
        *raw, config_.scan_voxel_size_m, threads_);
    if (cloud->size() > config_.maximum_registration_points) {
      auto limited = std::make_shared<Cloud>();
      limited->resize(config_.maximum_registration_points);
      for (size_t i = 0; i < limited->size(); ++i)
        limited->point(i) = cloud->point(i * cloud->size() / limited->size());
      cloud = std::move(limited);
    }
    if (cloud->size() < config_.normal_neighbors ||
        cloud->size() < config_.icp_minimum_pairs) {
      output.detail = "small_gicp filtered source is too sparse";
      return output;
    }
    auto source_tree =
        std::make_shared<Tree>(cloud, small_gicp::KdTreeBuilderOMP(threads_));
    small_gicp::estimate_covariances_omp(
        *cloud, *source_tree, static_cast<int>(config_.normal_neighbors),
        threads_);
    small_gicp::Registration<small_gicp::GICPFactor,
                             small_gicp::ParallelReductionOMP>
        registration;
    registration.reduction.num_threads = threads_;
    registration.rejector.max_dist_sq =
        config_.icp_distance_m * config_.icp_distance_m;
    registration.optimizer.max_iterations = config_.icp_maximum_iterations;
    registration.criteria.translation_eps = config_.icp_translation_tolerance_m;
    registration.criteria.rotation_eps = config_.icp_rotation_tolerance_rad;
    const auto result =
        registration.align(*target_, *cloud, *target_tree_, initial);
    if (!result.converged || result.num_inliers < config_.icp_minimum_pairs ||
        !result.T_target_source.matrix().allFinite()) {
      output.detail = "small_gicp did not converge with sufficient inliers";
      return output;
    }
    output.converged = true;
    output.iterations = result.iterations + 1;
    output.map_from_cloud = result.T_target_source;
    return output;
  }

 private:
  map::ScanToMapConfig config_;
  int threads_;
  Cloud::Ptr target_;
  std::shared_ptr<Tree> target_tree_;
};

}  // namespace

map::DiagnosticRegistrationFactory SmallGicpFactory(
    const map::ScanToMapConfig& config, int threads) {
  if (threads < 1 || threads > 8)
    throw std::invalid_argument("small_gicp threads must be between 1 and 8");
  return [config, threads] {
    return std::make_unique<SmallGicpBackend>(config, threads);
  };
}

}  // namespace apollo::localization::scan2map
