// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0.

#include "modules/localization/global_alignment/scan2map/scan2map_alignment.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>

#include "gtest/gtest.h"

#include "modules/localization/global_alignment/scan2map/small_gicp_backend.h"

namespace apollo::localization::scan2map {
namespace {

map::ScanToMapConfig Config() {
  map::ScanToMapConfig config;
  config.map_frame = "indoor_map";
  config.base_frame = "base";
  config.cloud_frame = "lidar";
  config.calibration_id = "fixture";
  config.algorithm = map::ScanMatchingAlgorithm::kPointToPlaneIcp;
  config.base_from_cloud.translation() = Eigen::Vector3d(0.2, -0.1, 0.3);
  config.base_from_cloud.linear() =
      Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  config.scan_voxel_size_m = 0.1;
  config.normal_neighbors = 8;
  config.icp_minimum_pairs = 20;
  config.minimum_points = 20;
  config.icp_minimum_source_overlap = 0.3;
  config.icp_minimum_target_overlap = 0.3;
  config.local_window_radius_m = 12.0;
  return config;
}

map::MapMetadata Metadata() {
  map::MapMetadata metadata;
  metadata.map_id = "synthetic";
  metadata.version = "v1";
  metadata.content_id = "fixture";
  metadata.map_frame = "indoor_map";
  metadata.source_cloud_frame = "lidar";
  metadata.reference_state = map::MapReferenceState::kDiagnosticOnly;
  metadata.integrity_verified = true;
  return metadata;
}

map::PointCloud::Ptr Map() {
  map::PointCloud::Ptr cloud(new map::PointCloud);
  for (int a = 0; a <= 25; ++a) {
    for (int b = 0; b <= 20; ++b) {
      const float x = 0.2f * a - 2.5f;
      const float y = 0.2f * b - 2.0f;
      cloud->emplace_back(x, y, 0.0f);
      cloud->emplace_back(3.0f, x, y + 2.0f);
      cloud->emplace_back(x, 2.5f, y + 2.0f);
    }
  }
  return cloud;
}

OdomPose Odom() {
  OdomPose odom;
  odom.timestamp_ns = 1000000000;
  odom.clock_domain = "sensor";
  odom.session = "fixture";
  odom.generation = 1;
  odom.odom_from_base.translation() = Eigen::Vector3d(0.5, 0.2, -0.1);
  odom.odom_from_base.linear() =
      Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return odom;
}

Eigen::Isometry3d MapFromBase() {
  Eigen::Isometry3d value = Eigen::Isometry3d::Identity();
  value.translation() = Eigen::Vector3d(0.3, -0.4, 0.1);
  value.linear() =
      Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return value;
}

DeskewedScan Scan(const map::PointCloud& cloud,
                  const Eigen::Isometry3d& map_from_cloud) {
  map::PointCloud::Ptr scan(new map::PointCloud);
  for (const auto& point : cloud) {
    const Eigen::Vector3d value =
        map_from_cloud.inverse() * Eigen::Vector3d(point.x, point.y, point.z);
    scan->emplace_back(value.x(), value.y(), value.z());
  }
  return {1000000000, "sensor", "fixture", 1, 1, "lidar", scan};
}

TEST(Scan2MapAlignmentTest, MatchesWithNonidentityOdomAndSensorExtrinsic) {
  const auto config = Config();
  const auto cloud = Map();
  const auto odom = Odom();
  const auto map_from_base = MapFromBase();
  Scan2MapAlignment alignment(config);
  std::string error;
  ASSERT_TRUE(alignment.Configure(Metadata(), cloud, &error)) << error;
  ASSERT_TRUE(alignment.Initialize(odom, odom.timestamp_ns, odom.clock_domain,
                                   map_from_base, &error))
      << error;
  const auto scan = Scan(*cloud, map_from_base * config.base_from_cloud);
  const auto result = alignment.Match(odom, scan);
  ASSERT_TRUE(result.map_from_odom) << result.reason << ": " << result.detail;
  EXPECT_EQ(result.reason, "diagnostic_match");
  EXPECT_TRUE(result.registration.diagnostic_only);
  EXPECT_FALSE(result.registration.covariance_calibrated);
  EXPECT_TRUE(result.map_from_odom->matrix().isApprox(
      (map_from_base * odom.odom_from_base.inverse()).matrix(), 1e-3));
  EXPECT_EQ(alignment.Match(odom, scan).reason,
            "scan_time_or_sequence_invalid");
}

TEST(Scan2MapAlignmentTest, SmallGicpMatchesWithNonidentityExtrinsic) {
  const auto config = Config();
  const auto cloud = Map();
  const auto odom = Odom();
  const auto truth = MapFromBase();
  auto seed = truth;
  seed.translation().x() += 0.1;
  Scan2MapAlignment alignment(config, 0.0, {}, {}, {},
                              SmallGicpFactory(config, 2));
  std::string error;
  ASSERT_TRUE(alignment.Configure(Metadata(), cloud, &error)) << error;
  ASSERT_TRUE(alignment.Initialize(odom, odom.timestamp_ns, odom.clock_domain,
                                   seed, &error))
      << error;
  const auto result =
      alignment.Match(odom, Scan(*cloud, truth * config.base_from_cloud));
  ASSERT_TRUE(result.map_from_base) << result.reason << ": " << result.detail;
  EXPECT_LT((result.map_from_base->translation() - truth.translation()).norm(),
            0.03);
  EXPECT_LT(Eigen::AngleAxisd(truth.linear().transpose() *
                              result.map_from_base->linear())
                .angle(),
            0.02);
  EXPECT_TRUE(result.registration.diagnostic_only);
  EXPECT_FALSE(result.registration.covariance_calibrated);
  auto backend = SmallGicpFactory(config, 2)();
  ASSERT_TRUE(backend->Prepare(cloud, &error)) << error;
  const auto exact = backend->Align(cloud, Eigen::Isometry3d::Identity());
  ASSERT_TRUE(exact.converged) << exact.detail;
  EXPECT_EQ(exact.iterations, 1);
  EXPECT_THROW(SmallGicpFactory(config, 0), std::invalid_argument);
  EXPECT_THROW(SmallGicpFactory(config, 9), std::invalid_argument);
}

TEST(Scan2MapAlignmentTest, SmoothsOutputWithoutChangingRegistrationSeed) {
  const auto config = Config();
  const auto cloud = Map();
  auto odom = Odom();
  auto map_from_base = MapFromBase();
  Scan2MapAlignment alignment(config, 1.0 / std::log(2.0));
  std::string error;
  ASSERT_TRUE(alignment.Configure(Metadata(), cloud, &error)) << error;
  ASSERT_TRUE(alignment.Initialize(odom, odom.timestamp_ns, odom.clock_domain,
                                   map_from_base, &error))
      << error;
  auto scan = Scan(*cloud, map_from_base * config.base_from_cloud);
  const auto first = alignment.Match(odom, scan);
  ASSERT_TRUE(first.map_from_base) << first.reason;
  odom.timestamp_ns += 1000000000;
  map_from_base.translation().x() += 0.2;
  scan = Scan(*cloud, map_from_base * config.base_from_cloud);
  scan.timestamp_ns = odom.timestamp_ns;
  scan.sequence = 2;
  const auto second = alignment.Match(odom, scan);
  ASSERT_TRUE(second.map_from_base) << second.reason << ": " << second.detail;
  ASSERT_TRUE(second.map_from_odom);
  EXPECT_TRUE(second.map_from_base->translation().isApprox(
      (first.registration.map_from_base.translation() +
       second.registration.map_from_base.translation()) *
          0.5,
      1e-3));
  EXPECT_TRUE(second.map_from_base->matrix().isApprox(
      (*second.map_from_odom * odom.odom_from_base).matrix(), 1e-9));
  EXPECT_LT((second.registration.map_from_base.translation() -
             map_from_base.translation())
                .norm(),
            1e-3);
  odom.timestamp_ns += 100000000;
  odom.odom_from_base.translation().x() += 0.3;
  const auto predicted = alignment.PredictSmoothed(odom, 500000000);
  ASSERT_TRUE(predicted);
  EXPECT_EQ(predicted->reason, "odom_prediction");
  EXPECT_TRUE(predicted->map_from_base->matrix().isApprox(
      (*second.map_from_odom * odom.odom_from_base).matrix(), 1e-9));
  EXPECT_TRUE(predicted->map_from_odom->matrix().isApprox(
      second.map_from_odom->matrix(), 1e-9));
  EXPECT_FALSE(alignment.PredictSmoothed(odom, 99999999));
  ++odom.generation;
  EXPECT_FALSE(alignment.PredictSmoothed(odom, 500000000));
  --odom.generation;
  alignment.Reset();
  EXPECT_FALSE(alignment.PredictSmoothed(odom, 500000000));
}

TEST(Scan2MapAlignmentTest, ExpiredRegistrationDoesNotUpdatePredictionOrSeed) {
  const auto config = Config();
  const auto cloud = Map();
  auto odom = Odom();
  auto truth = MapFromBase();
  Scan2MapAlignment alignment(config);
  std::string error;
  ASSERT_TRUE(alignment.Configure(Metadata(), cloud, &error)) << error;
  ASSERT_TRUE(alignment.Initialize(odom, odom.timestamp_ns, odom.clock_domain,
                                   truth, &error))
      << error;
  auto scan = Scan(*cloud, truth * config.base_from_cloud);
  const auto first = alignment.Match(odom, scan);
  ASSERT_TRUE(first.map_from_odom) << first.reason;
  odom.timestamp_ns += 100000000;
  truth.translation().x() += 0.2;
  scan = Scan(*cloud, truth * config.base_from_cloud);
  scan.timestamp_ns = odom.timestamp_ns;
  scan.sequence = 2;
  const auto expired = alignment.Match(
      odom, scan, [](const std::function<void()>&) { return false; });
  ASSERT_TRUE(expired.registration.valid) << expired.registration.reason;
  EXPECT_EQ(expired.reason, "match_result_stale");
  EXPECT_FALSE(expired.map_from_base);
  const auto prediction = alignment.PredictSmoothed(odom, 500000000);
  ASSERT_TRUE(prediction);
  EXPECT_TRUE(prediction->map_from_odom->matrix().isApprox(
      first.map_from_odom->matrix(), 1e-12));
  const auto next_seed = alignment.PredictMapFromBase(odom);
  ASSERT_TRUE(next_seed);
  EXPECT_TRUE(next_seed->matrix().isApprox(
      (*first.map_from_odom * odom.odom_from_base).matrix(), 1e-12));
}

struct BlockingRegistrationState {
  std::mutex mutex;
  std::condition_variable changed;
  bool block = false;
  bool entered = false;
  bool release = false;
};

class BlockingRegistration : public map::DiagnosticRegistrationBackend {
 public:
  explicit BlockingRegistration(
      std::shared_ptr<BlockingRegistrationState> state)
      : state_(std::move(state)) {}
  bool Prepare(map::PointCloud::ConstPtr, std::string*) override {
    return true;
  }
  map::DiagnosticRegistrationResult Align(
      map::PointCloud::ConstPtr, const Eigen::Isometry3d& initial) override {
    std::unique_lock<std::mutex> lock(state_->mutex);
    if (state_->block) {
      state_->entered = true;
      state_->changed.notify_all();
      state_->changed.wait(lock, [&] { return state_->release; });
    }
    map::DiagnosticRegistrationResult result;
    result.converged = true;
    result.iterations = 1;
    result.map_from_cloud = initial;
    return result;
  }

 private:
  std::shared_ptr<BlockingRegistrationState> state_;
};

TEST(Scan2MapAlignmentTest, PredictionDoesNotWaitForSlowRegistration) {
  const auto config = Config();
  const auto cloud = Map();
  auto odom = Odom();
  const auto truth = MapFromBase();
  auto state = std::make_shared<BlockingRegistrationState>();
  Scan2MapAlignment alignment(config, 0.0, {}, {}, {}, [state] {
    return std::make_unique<BlockingRegistration>(state);
  });
  std::string error;
  ASSERT_TRUE(alignment.Configure(Metadata(), cloud, &error)) << error;
  ASSERT_TRUE(alignment.Initialize(odom, odom.timestamp_ns, odom.clock_domain,
                                   truth, &error))
      << error;
  auto scan = Scan(*cloud, truth * config.base_from_cloud);
  ASSERT_TRUE(alignment.Match(odom, scan).map_from_base);
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->block = true;
  }
  odom.timestamp_ns += 100000000;
  scan.timestamp_ns = odom.timestamp_ns;
  scan.sequence = 2;
  auto matching = std::async(std::launch::async,
                             [&] { return alignment.Match(odom, scan); });
  bool entered;
  {
    std::unique_lock<std::mutex> lock(state->mutex);
    entered = state->changed.wait_for(lock, std::chrono::seconds(10),
                                      [&] { return state->entered; });
  }
  EXPECT_TRUE(entered);
  auto prediction = std::async(std::launch::async, [&] {
    return alignment.PredictSmoothed(odom, 500000000);
  });
  EXPECT_EQ(prediction.wait_for(std::chrono::milliseconds(500)),
            std::future_status::ready);
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->release = true;
  }
  state->changed.notify_all();
  EXPECT_TRUE(prediction.get());
  EXPECT_TRUE(matching.get().map_from_base);
}

TEST(Scan2MapAlignmentTest, RejectsRegistrationInvalidatedWhileBlocked) {
  const auto config = Config();
  const auto cloud = Map();
  auto odom = Odom();
  const auto truth = MapFromBase();
  auto state = std::make_shared<BlockingRegistrationState>();
  Scan2MapAlignment alignment(config, 0.0, {}, {}, {}, [state] {
    return std::make_unique<BlockingRegistration>(state);
  });
  std::string error;
  ASSERT_TRUE(alignment.Configure(Metadata(), cloud, &error)) << error;
  ASSERT_TRUE(alignment.Initialize(odom, odom.timestamp_ns, odom.clock_domain,
                                   truth, &error))
      << error;
  auto scan = Scan(*cloud, truth * config.base_from_cloud);
  ASSERT_TRUE(alignment.Match(odom, scan).map_from_base);
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->block = true;
  }
  odom.timestamp_ns += 100000000;
  scan.timestamp_ns = odom.timestamp_ns;
  scan.sequence = 2;
  std::atomic<bool> valid{true};
  auto matching = std::async(std::launch::async, [&] {
    return alignment.Match(odom, scan,
                           [&](const std::function<void()>& commit) {
                             if (!valid.load()) return false;
                             commit();
                             return true;
                           });
  });
  bool entered;
  {
    std::unique_lock<std::mutex> lock(state->mutex);
    entered = state->changed.wait_for(lock, std::chrono::seconds(10),
                                      [&] { return state->entered; });
  }
  valid.store(false);
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->release = true;
  }
  state->changed.notify_all();
  EXPECT_TRUE(entered);
  EXPECT_EQ(matching.get().reason, "match_result_stale");
  odom.timestamp_ns += 500000000;
  EXPECT_FALSE(alignment.PredictSmoothed(odom, 550000000));
}

TEST(Scan2MapAlignmentTest, WeakensCorrectionWhenAcceptedResidualIncreases) {
  const auto config = Config();
  const auto cloud = Map();
  auto odom = Odom();
  auto map_from_base = MapFromBase();
  Scan2MapAlignment alignment(config, 0.0, 0.0);
  std::string error;
  ASSERT_TRUE(alignment.Configure(Metadata(), cloud, &error)) << error;
  ASSERT_TRUE(alignment.Initialize(odom, odom.timestamp_ns, odom.clock_domain,
                                   map_from_base, &error))
      << error;
  auto scan = Scan(*cloud, map_from_base * config.base_from_cloud);
  const auto first = alignment.Match(odom, scan);
  ASSERT_TRUE(first.map_from_base) << first.reason;
  odom.timestamp_ns += 1000000000;
  map_from_base.translation().x() += 0.2;
  scan = Scan(*cloud, map_from_base * config.base_from_cloud);
  auto noisy = std::make_shared<map::PointCloud>(*scan.points);
  for (size_t i = 0; i < noisy->size(); ++i)
    (*noisy)[i].z += i % 2 == 0 ? 0.01f : -0.01f;
  scan.points = noisy;
  scan.timestamp_ns = odom.timestamp_ns;
  scan.sequence = 2;
  const auto second = alignment.Match(odom, scan);
  ASSERT_TRUE(second.map_from_base) << second.reason << ": " << second.detail;
  EXPECT_GT(second.correction_weight, 0.0);
  EXPECT_LT(second.correction_weight, 1.0);
  EXPECT_LT(
      (second.map_from_base->translation() - first.map_from_base->translation())
          .norm(),
      (second.registration.map_from_base.translation() -
       first.map_from_base->translation())
          .norm());
}

TEST(Scan2MapAlignmentTest, WeakensCorrectionNearGeometricDegeneracy) {
  const auto config = Config();
  const auto cloud = Map();
  auto odom = Odom();
  auto map_from_base = MapFromBase();
  Scan2MapAlignment alignment(config, 0.0, {}, {}, 1.0);
  std::string error;
  ASSERT_TRUE(alignment.Configure(Metadata(), cloud, &error)) << error;
  ASSERT_TRUE(alignment.Initialize(odom, odom.timestamp_ns, odom.clock_domain,
                                   map_from_base, &error))
      << error;
  auto scan = Scan(*cloud, map_from_base * config.base_from_cloud);
  const auto first = alignment.Match(odom, scan);
  ASSERT_TRUE(first.map_from_base) << first.reason;
  odom.timestamp_ns += 1000000000;
  map_from_base.translation().x() += 0.2;
  scan = Scan(*cloud, map_from_base * config.base_from_cloud);
  scan.timestamp_ns = odom.timestamp_ns;
  scan.sequence = 2;
  const auto second = alignment.Match(odom, scan);
  ASSERT_TRUE(second.map_from_base) << second.reason << ": " << second.detail;
  const double ratio = 1.0 / second.registration.hessian_condition_number;
  EXPECT_NEAR(
      second.correction_weight,
      (ratio - config.icp_condition_ratio) / (1.0 - config.icp_condition_ratio),
      1e-12);
  EXPECT_GT(second.correction_weight, 0.0);
  EXPECT_LT(second.correction_weight, 1.0);
  EXPECT_LT(
      (second.map_from_base->translation() - first.map_from_base->translation())
          .norm(),
      (second.registration.map_from_base.translation() -
       first.map_from_base->translation())
          .norm());
  EXPECT_THROW(
      Scan2MapAlignment(config, 0.0, {}, {}, config.icp_condition_ratio),
      std::invalid_argument);
  EXPECT_THROW(Scan2MapAlignment(config, 0.0, {}, {}, 1.1),
               std::invalid_argument);
}

TEST(AlignmentSmootherTest, InterpolatesRigidScrewAndResets) {
  AlignmentSmoother smoother(1.0 / std::log(2.0));
  const Eigen::Isometry3d identity = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d target = identity;
  const Eigen::Vector3d center(1.0, 0.0, 0.0);
  target.linear() =
      Eigen::AngleAxisd(std::acos(-1.0) / 2.0, Eigen::Vector3d::UnitZ())
          .toRotationMatrix();
  target.translation() = center - target.linear() * center;
  EXPECT_TRUE(smoother.Update(1000000000, identity)
                  .matrix()
                  .isApprox(identity.matrix(), 1e-12));
  const auto halfway = smoother.Update(2000000000, target);
  const Eigen::Matrix3d expected =
      Eigen::AngleAxisd(std::acos(-1.0) / 4.0, Eigen::Vector3d::UnitZ())
          .toRotationMatrix();
  EXPECT_TRUE(halfway.linear().isApprox(expected, 1e-12));
  EXPECT_TRUE(
      halfway.translation().isApprox(center - expected * center, 1e-12));
  EXPECT_THROW(smoother.Update(2000000000, target), std::invalid_argument);
  smoother.Reset();
  EXPECT_TRUE(smoother.Update(1, target).matrix().isApprox(target.matrix()));
  EXPECT_THROW(AlignmentSmoother(-1.0), std::invalid_argument);
  AlignmentSmoother disabled(0.0);
  disabled.Update(1, identity);
  EXPECT_TRUE(disabled.Update(2, target, 0.5)
                  .matrix()
                  .isApprox(halfway.matrix(), 1e-12));
  EXPECT_TRUE(disabled.Update(3, target).matrix().isApprox(target.matrix()));
  EXPECT_THROW(disabled.Update(4, target, -0.1), std::invalid_argument);
  EXPECT_THROW(Scan2MapAlignment(Config(), 0.0, 0.2), std::invalid_argument);
}

TEST(AlignmentSmootherTest, QualityWeightIsIndependentOfUpdateFrequency) {
  const Eigen::Isometry3d identity = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d target = identity;
  target.translation().x() = 1.0;
  target.linear() =
      Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  AlignmentSmoother sparse(1.0);
  AlignmentSmoother frequent(1.0);
  AlignmentSmoother irregular(1.0);
  sparse.Update(1000000000, identity);
  frequent.Update(1000000000, identity);
  irregular.Update(1000000000, identity);
  const auto once = sparse.Update(2000000000, target, 0.4);
  EXPECT_TRUE(sparse.Update(2100000000, identity, 0.0)
                  .matrix()
                  .isApprox(once.matrix(), 1e-12));
  Eigen::Isometry3d repeated = identity;
  for (int i = 1; i <= 10; ++i) {
    repeated = frequent.Update(1000000000 + i * 100000000, target, 0.4);
  }
  irregular.Update(1100000000, target, 0.4);
  irregular.Update(1500000000, target, 0.4);
  const auto uneven = irregular.Update(2000000000, target, 0.4);
  EXPECT_TRUE(once.matrix().isApprox(repeated.matrix(), 1e-12));
  EXPECT_TRUE(once.matrix().isApprox(uneven.matrix(), 1e-12));
  EXPECT_NEAR(Eigen::AngleAxisd(once.linear()).angle(),
              0.5 * (1.0 - std::exp(-0.4)), 1e-12);
}

TEST(Scan2MapAlignmentTest,
     RegionalSearchRequiresConsistentScansBeforeSeeding) {
  auto config = Config();
  config.cloud_frame = config.base_frame;
  config.base_from_cloud = Eigen::Isometry3d::Identity();
  const auto cloud = Map();
  map::DiagnosticRegionConfig region;
  region.calibration_id = config.calibration_id;
  region.field_minimum = Eigen::Vector3d(-7, -7, -2);
  region.field_maximum = Eigen::Vector3d(7, 7, 5);
  region.search_minimum = Eigen::Vector3d(-0.5, -0.5, -0.3);
  region.search_maximum = Eigen::Vector3d(0.5, 0.5, 0.3);
  region.observed_minimum = region.field_minimum;
  region.observed_maximum = region.field_maximum;
  region.yaw_minimum = -0.15;
  region.yaw_maximum = 0.15;
  region.tilt = Eigen::Quaterniond::Identity();
  region.field_resolution_m = 0.5;
  region.distance_sigma_m = 1.0;
  region.inlier_distance_m = 1.5;
  auto odom = Odom();
  odom.odom_from_base = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d truth = Eigen::Isometry3d::Identity();
  truth.translation() = Eigen::Vector3d(0.2, -0.1, 0.1);
  truth.linear() =
      Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  auto scan = Scan(*cloud, truth);
  scan.cloud_frame = config.base_frame;
  Scan2MapAlignment alignment(config);
  std::string error;
  auto metadata = Metadata();
  metadata.source_cloud_frame = config.base_frame;
  ASSERT_TRUE(alignment.Configure(metadata, cloud, &error, &region)) << error;
  const auto initial = alignment.Relocalize(odom, scan);
  EXPECT_EQ(initial.attempt, 1);
  alignment.RetryRegionalSearch();
  odom.timestamp_ns += 100000000;
  scan.timestamp_ns = odom.timestamp_ns;
  scan.sequence = 2;
  const auto retried = alignment.Relocalize(odom, scan);
  EXPECT_EQ(retried.attempt, 2);
  EXPECT_EQ(retried.cycle, 0);
  EXPECT_FALSE(retried.map_from_base);
  for (int attempt = 3; attempt <= 10; ++attempt) {
    alignment.RetryRegionalSearch();
    odom.timestamp_ns += 100000000;
    scan.timestamp_ns = odom.timestamp_ns;
    ++scan.sequence;
    const auto result = alignment.Relocalize(odom, scan);
    EXPECT_EQ(result.attempt, attempt);
    EXPECT_EQ(result.cycle, 0);
    EXPECT_FALSE(result.map_from_base);
  }
  alignment.RetryRegionalSearch();
  odom.timestamp_ns += 100000000;
  scan.timestamp_ns = odom.timestamp_ns;
  ++scan.sequence;
  const auto exhausted = alignment.Relocalize(odom, scan);
  EXPECT_EQ(exhausted.status, "attempt_budget_exhausted");
  alignment.NextRegionalSearchCycle();
  odom.timestamp_ns += 100000000;
  scan.timestamp_ns = odom.timestamp_ns;
  ++scan.sequence;
  const auto next_cycle = alignment.Relocalize(odom, scan);
  EXPECT_EQ(next_cycle.attempt, 1);
  EXPECT_EQ(next_cycle.cycle, 1);
  EXPECT_FALSE(next_cycle.map_from_base);
  alignment.Reset();
  map::DiagnosticRegionResult search;
  for (int i = 0; i < 12; ++i) {
    odom.timestamp_ns = 1000000000 + i * 100000000;
    scan.timestamp_ns = odom.timestamp_ns;
    scan.sequence = i + 1;
    search = alignment.Relocalize(odom, scan);
    if (i < 2) {
      EXPECT_FALSE(search.map_from_base);
    }
    if (search.map_from_base) break;
  }
  ASSERT_TRUE(search.map_from_base)
      << search.status << ": " << search.message << " modes=" << search.modes
      << " verified=" << search.verified_modes;
  EXPECT_LT((search.map_from_base->translation() - truth.translation()).norm(),
            0.05);
  ASSERT_TRUE(alignment.Initialize(odom, scan.timestamp_ns, odom.clock_domain,
                                   *search.map_from_base, &error))
      << error;
  const auto matched = alignment.Match(odom, scan);
  ASSERT_TRUE(matched.map_from_base)
      << matched.reason << ": " << matched.detail;
}

TEST(Scan2MapAlignmentTest, RegionalSearchTracksMovingOdometry) {
  auto config = Config();
  config.cloud_frame = config.base_frame;
  config.base_from_cloud = Eigen::Isometry3d::Identity();
  const auto cloud = Map();
  map::DiagnosticRegionConfig region;
  region.calibration_id = config.calibration_id;
  region.field_minimum = Eigen::Vector3d(-7, -7, -2);
  region.field_maximum = Eigen::Vector3d(7, 7, 5);
  region.search_minimum = Eigen::Vector3d(-0.5, -0.5, -0.3);
  region.search_maximum = Eigen::Vector3d(0.5, 0.5, 0.3);
  region.observed_minimum = region.field_minimum;
  region.observed_maximum = region.field_maximum;
  region.yaw_minimum = -0.15;
  region.yaw_maximum = 0.15;
  region.tilt = Eigen::Quaterniond::Identity();
  region.field_resolution_m = 0.5;
  region.distance_sigma_m = 1.0;
  region.inlier_distance_m = 1.5;
  auto odom = Odom();
  odom.odom_from_base = Eigen::Isometry3d::Identity();
  auto map_from_odom = Eigen::Isometry3d::Identity();
  map_from_odom.translation() = Eigen::Vector3d(0.2, -0.1, 0.1);
  map_from_odom.linear() =
      Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  Scan2MapAlignment alignment(config, 0.5);
  auto metadata = Metadata();
  metadata.source_cloud_frame = config.base_frame;
  std::string error;
  ASSERT_TRUE(alignment.Configure(metadata, cloud, &error, &region)) << error;
  EXPECT_FALSE(alignment.PredictSmoothed(odom, 500000000));
  map::DiagnosticRegionResult search;
  DeskewedScan scan;
  for (int i = 0; i < 12; ++i) {
    odom.timestamp_ns = 1000000000 + i * 100000000;
    odom.odom_from_base.translation().x() = 0.02 * i;
    odom.odom_from_base.linear() =
        Eigen::AngleAxisd(0.01 * i, Eigen::Vector3d::UnitZ())
            .toRotationMatrix();
    scan = Scan(*cloud, map_from_odom * odom.odom_from_base);
    scan.cloud_frame = config.base_frame;
    scan.timestamp_ns = odom.timestamp_ns;
    scan.sequence = i + 1;
    search = alignment.Relocalize(odom, scan);
    if (i < 2) {
      EXPECT_FALSE(search.map_from_base);
    }
    if (search.map_from_base) break;
  }
  ASSERT_TRUE(search.map_from_base) << search.status << ": " << search.message;
  EXPECT_LT((search.map_from_base->translation() -
             (map_from_odom * odom.odom_from_base).translation())
                .norm(),
            0.05);
  ASSERT_TRUE(alignment.Initialize(odom, odom.timestamp_ns, odom.clock_domain,
                                   *search.map_from_base, &error))
      << error;
  EXPECT_FALSE(alignment.PredictSmoothed(odom, 500000000));
  const auto result = alignment.Match(odom, scan);
  ASSERT_TRUE(result.map_from_base) << result.reason << ": " << result.detail;
  EXPECT_TRUE(result.map_from_base->matrix().isApprox(
      (*result.map_from_odom * odom.odom_from_base).matrix(), 1e-9));
  uint64_t sequence = scan.sequence;
  for (int i = 0; i < 3; ++i) {
    odom.timestamp_ns += 100000000;
    odom.odom_from_base.translation().x() += 0.03;
    const auto expected = map_from_odom * odom.odom_from_base;
    scan = Scan(*cloud, expected);
    scan.cloud_frame = config.base_frame;
    scan.timestamp_ns = odom.timestamp_ns;
    scan.sequence = ++sequence;
    const auto next = alignment.Match(odom, scan);
    ASSERT_TRUE(next.map_from_base) << next.reason << ": " << next.detail;
    EXPECT_LT(
        (next.map_from_base->translation() - expected.translation()).norm(),
        0.05);
  }
}

TEST(Scan2MapAlignmentTest, GroundConstraintExpiresAfterMapMatchIsLost) {
  const auto config = Config();
  const auto cloud = Map();
  auto odom = Odom();
  const auto map_from_base = MapFromBase();
  GroundConstraintConfig ground;
  ground.base_height_m = 0.15;
  ground.roll_rad = 0.0;
  ground.pitch_rad = 0.0;
  ground.weight = 1.0;
  ground.maximum_height_error_m = 0.5;
  ground.maximum_tilt_error_rad = 0.5;
  ground.maximum_match_age_sec = 0.5;
  Scan2MapAlignment alignment(config, 0.0, {}, ground);
  std::string error;
  ASSERT_TRUE(alignment.Configure(Metadata(), cloud, &error)) << error;
  ASSERT_TRUE(alignment.Initialize(odom, odom.timestamp_ns, odom.clock_domain,
                                   map_from_base, &error))
      << error;
  auto scan = Scan(*cloud, map_from_base * config.base_from_cloud);
  const auto first = alignment.Match(odom, scan);
  ASSERT_TRUE(first.map_from_base) << first.reason;
  EXPECT_NEAR(first.registration.map_from_base.translation().z(), 0.1, 1e-3);
  EXPECT_NEAR(first.map_from_base->translation().z(), 0.15, 1e-6);

  map::PointCloud plane;
  for (const auto& point : *cloud) {
    if (point.z == 0.0f && std::abs(point.x) < 1.0f && std::abs(point.y) < 1.0f)
      plane.push_back(point);
  }
  ASSERT_GT(plane.size(), 20);
  scan = Scan(plane, map_from_base * config.base_from_cloud);
  odom.timestamp_ns += 100000000;
  scan.timestamp_ns = odom.timestamp_ns;
  scan.sequence = 2;
  const auto degraded = alignment.Match(odom, scan);
  EXPECT_EQ(degraded.reason, "ground_constrained_odometry");
  ASSERT_TRUE(degraded.map_from_base);
  EXPECT_NEAR(degraded.map_from_base->translation().z(), 0.15, 1e-6);

  odom.timestamp_ns += 500000000;
  scan.timestamp_ns = odom.timestamp_ns;
  scan.sequence = 3;
  const auto expired = alignment.Match(odom, scan);
  EXPECT_FALSE(expired.map_from_base);
  EXPECT_NE(expired.reason, "ground_constrained_odometry");
}

TEST(Scan2MapAlignmentTest, RejectsInvalidSeedTimestampAndEpochRollover) {
  const auto cloud = Map();
  auto odom = Odom();
  Scan2MapAlignment alignment(Config());
  std::string error;
  ASSERT_TRUE(alignment.Configure(Metadata(), cloud, &error)) << error;
  EXPECT_FALSE(alignment.Initialize(odom, odom.timestamp_ns + 1,
                                    odom.clock_domain, MapFromBase(), &error));
  EXPECT_EQ(alignment.Match(odom, {}).reason, "not_initialized");
  ASSERT_TRUE(alignment.Initialize(odom, odom.timestamp_ns, odom.clock_domain,
                                   MapFromBase(), &error));
  ++odom.generation;
  EXPECT_EQ(alignment.Match(odom, {}).reason, "odometry_epoch_or_pose_invalid");
  EXPECT_EQ(alignment.Match(odom, {}).reason, "not_initialized");
}

TEST(Scan2MapAlignmentTest, RejectsInvalidOrUnverifiedMap) {
  Scan2MapAlignment alignment(Config());
  auto metadata = Metadata();
  auto cloud = Map();
  std::string error;
  metadata.integrity_verified = false;
  EXPECT_FALSE(alignment.Configure(metadata, cloud, &error));
  metadata.integrity_verified = true;
  cloud->front().x = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(alignment.Configure(metadata, cloud, &error));
}

}  // namespace
}  // namespace apollo::localization::scan2map
