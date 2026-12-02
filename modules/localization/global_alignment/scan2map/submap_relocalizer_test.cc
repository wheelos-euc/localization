// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0.

#include "modules/localization/global_alignment/scan2map/submap_relocalizer.h"

#include <memory>
#include <string>

#include "gtest/gtest.h"

namespace apollo::localization::scan2map {
namespace {

map::PointCloud::Ptr Map(bool duplicate = false) {
  auto cloud = std::make_shared<map::PointCloud>();
  for (int a = 0; a <= 25; ++a) {
    for (int b = 0; b <= 20; ++b) {
      const float x = 0.2f * a - 2.5f;
      const float y = 0.2f * b - 2.0f;
      cloud->emplace_back(x, y, 0.0f);
      cloud->emplace_back(3.0f, x, y + 2.0f);
      cloud->emplace_back(x, 2.5f, y + 2.0f);
    }
  }
  if (duplicate) {
    const auto copy = *cloud;
    for (const auto& p : copy) cloud->emplace_back(p.x + 12.0f, p.y, p.z);
  }
  return cloud;
}

map::MapMetadata Metadata() {
  map::MapMetadata metadata;
  metadata.map_id = "fixture";
  metadata.version = "v1";
  metadata.content_id = "fixture";
  metadata.map_frame = "map";
  metadata.source_cloud_frame = "base";
  metadata.reference_state = map::MapReferenceState::kDiagnosticOnly;
  metadata.integrity_verified = true;
  return metadata;
}

map::ScanToMapConfig MatcherConfig() {
  map::ScanToMapConfig config;
  config.map_frame = "map";
  config.base_frame = "base";
  config.cloud_frame = "base";
  config.calibration_id = "fixture";
  config.algorithm = map::ScanMatchingAlgorithm::kPointToPlaneIcp;
  config.scan_voxel_size_m = 0.1;
  config.normal_neighbors = 8;
  config.icp_minimum_pairs = 20;
  config.minimum_points = 20;
  config.icp_minimum_source_overlap = 0.3;
  config.icp_minimum_target_overlap = 0.3;
  config.local_window_radius_m = 6;
  return config;
}

SubmapSearchConfig SearchConfig() {
  SubmapSearchConfig config;
  auto& r = config.region;
  r.calibration_id = "fixture";
  r.field_minimum = Eigen::Vector3d(-7, -7, -2);
  r.field_maximum = Eigen::Vector3d(20, 7, 5);
  r.observed_minimum = r.field_minimum;
  r.observed_maximum = r.field_maximum;
  r.search_minimum = Eigen::Vector3d(-0.05, -0.05, -0.05);
  r.search_maximum = Eigen::Vector3d(0.05, 0.05, 0.05);
  r.yaw_minimum = -0.05;
  r.yaw_maximum = 0.05;
  r.field_resolution_m = 0.3;
  r.inlier_distance_m = 0.5;
  config.translation_step_m = Eigen::Vector3d(1, 1, 1);
  config.yaw_step_rad = 0.2;
  config.maximum_grid_poses = 100;
  config.grid_poses_per_scan = 1;
  config.coarse_points = 1000;
  config.minimum_coarse_points = 20;
  config.maximum_coarse_range_m = 20;
  config.coarse_minimum_overlap = 0.4;
  config.minimum_observed_fraction = 0.8;
  config.maximum_candidates = 4;
  config.candidate_distance_m = 1;
  config.candidate_yaw_rad = 0.2;
  config.minimum_scans = 3;
  config.minimum_duration_sec = 0.2;
  config.maximum_duration_sec = 2;
  config.minimum_translation_m = 0.1;
  config.voxel_size_m = 0.1;
  config.maximum_scan_points = 2000;
  config.maximum_submap_points = 10000;
  config.high_overlap = 0.4;
  config.minimum_overlap_gap = 0.05;
  return config;
}

OdomPose Odom(int i) {
  OdomPose odom;
  odom.timestamp_ns = 1000000000LL + i * 100000000LL;
  odom.clock_domain = "sensor";
  odom.session = "fixture";
  odom.generation = 1;
  odom.odom_from_base.translation().x() = 0.1 * i;
  return odom;
}

DeskewedScan Scan(const map::PointCloud& cloud, const OdomPose& odom,
                  const Eigen::Isometry3d& map_from_odom, int i) {
  auto points = std::make_shared<map::PointCloud>();
  const auto base_from_map = (map_from_odom * odom.odom_from_base).inverse();
  for (const auto& p : cloud) {
    const Eigen::Vector3d point =
        base_from_map * Eigen::Vector3d(p.x, p.y, p.z);
    points->emplace_back(point.x(), point.y(), point.z());
  }
  return {odom.timestamp_ns,
          odom.clock_domain,
          odom.session,
          odom.generation,
          static_cast<uint64_t>(i + 1),
          "base",
          points};
}

TEST(SubmapRelocalizerTest, FindsAnchorAndPropagatesToMovingPose) {
  const auto cloud = Map();
  auto config = SearchConfig();
  config.maximum_coarse_range_m = 2.0;
  map::ScanToMapLocalizer matcher(MatcherConfig());
  std::string error;
  ASSERT_TRUE(matcher.Configure(Metadata(), cloud, &error)) << error;
  SubmapRelocalizer search(config, Metadata(), *cloud);
  Eigen::Isometry3d truth = Eigen::Isometry3d::Identity();
  truth.translation() = Eigen::Vector3d(-0.05, -0.05, -0.05);
  truth.linear() =
      Eigen::AngleAxisd(-0.05, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  for (int i = 0; i < 3; ++i) {
    const auto odom = Odom(i);
    const auto result =
        search.Observe(odom, Scan(*cloud, odom, truth, i), &matcher);
    if (i < 2) {
      EXPECT_EQ(result.status, "waiting_for_motion");
      EXPECT_FALSE(result.map_from_base);
    } else {
      ASSERT_TRUE(result.map_from_base)
          << result.status << ": " << result.detail;
      EXPECT_LT((result.map_from_base->translation() -
                 (truth * odom.odom_from_base).translation())
                    .norm(),
                0.05);
    }
  }
}

TEST(SubmapRelocalizerTest, RejectsSparseCoarseRangeAndCanRestart) {
  const auto cloud = Map();
  auto config = SearchConfig();
  config.maximum_coarse_range_m = 0.01;
  map::ScanToMapLocalizer matcher(MatcherConfig());
  std::string error;
  ASSERT_TRUE(matcher.Configure(Metadata(), cloud, &error)) << error;
  SubmapRelocalizer search(config, Metadata(), *cloud);
  for (int i = 0; i < 2; ++i) {
    const auto odom = Odom(i);
    const auto result = search.Observe(
        odom, Scan(*cloud, odom, Eigen::Isometry3d::Identity(), i), &matcher);
    EXPECT_EQ(result.status, "coarse_scan_too_small");
    EXPECT_FALSE(result.map_from_base);
  }
}

TEST(SubmapRelocalizerTest, CancelsStaleCandidateVerificationAndResets) {
  const auto cloud = Map();
  const auto map_cloud = Map(true);
  auto config = SearchConfig();
  config.region.search_maximum.x() = 12.05;
  config.translation_step_m.x() = 12;
  config.grid_poses_per_scan = 2;
  map::ScanToMapLocalizer matcher(MatcherConfig());
  std::string error;
  ASSERT_TRUE(matcher.Configure(Metadata(), map_cloud, &error)) << error;
  SubmapRelocalizer search(config, Metadata(), *map_cloud);
  int checks = 0;
  for (int i = 0; i < 3; ++i) {
    const auto odom = Odom(i);
    const auto result = search.Observe(
        odom, Scan(*cloud, odom, Eigen::Isometry3d::Identity(), i), &matcher,
        [&checks] { return ++checks < 2; });
    if (i == 2) {
      EXPECT_EQ(result.status, "verification_expired");
      EXPECT_EQ(checks, 2);
      EXPECT_FALSE(result.map_from_base);
    }
  }
  const auto odom = Odom(3);
  EXPECT_EQ(
      search
          .Observe(odom, Scan(*cloud, odom, Eigen::Isometry3d::Identity(), 3),
                   &matcher)
          .status,
      "waiting_for_motion");
  map::ScanToMapLocalizer second_matcher(MatcherConfig());
  ASSERT_TRUE(second_matcher.Configure(Metadata(), map_cloud, &error)) << error;
  for (int i = 4; i <= 5; ++i) {
    const auto next = Odom(i);
    const auto result = search.Observe(
        next, Scan(*cloud, next, Eigen::Isometry3d::Identity(), i), &matcher,
        [] { return false; }, {&second_matcher});
    if (i == 5) {
      EXPECT_EQ(result.status, "verification_expired");
      EXPECT_FALSE(result.map_from_base);
    }
  }
}

TEST(SubmapRelocalizerTest, RejectsExpiryDuringLastCandidate) {
  const auto cloud = Map();
  const auto config = SearchConfig();
  map::ScanToMapLocalizer matcher(MatcherConfig());
  std::string error;
  ASSERT_TRUE(matcher.Configure(Metadata(), cloud, &error)) << error;
  SubmapRelocalizer search(config, Metadata(), *cloud);
  int checks = 0;
  for (int i = 0; i < 3; ++i) {
    const auto odom = Odom(i);
    const auto result = search.Observe(
        odom, Scan(*cloud, odom, Eigen::Isometry3d::Identity(), i), &matcher,
        [&checks] { return ++checks == 1; });
    if (i == 2) {
      EXPECT_EQ(result.status, "verification_expired");
      EXPECT_FALSE(result.map_from_base);
      EXPECT_EQ(checks, 2);
    }
  }
}

TEST(SubmapRelocalizerTest, RejectsRestartAndGridBudget) {
  const auto cloud = Map();
  auto config = SearchConfig();
  map::ScanToMapLocalizer matcher(MatcherConfig());
  std::string error;
  ASSERT_TRUE(matcher.Configure(Metadata(), cloud, &error)) << error;
  SubmapRelocalizer search(config, Metadata(), *cloud);
  auto odom = Odom(0);
  auto scan = Scan(*cloud, odom, Eigen::Isometry3d::Identity(), 0);
  EXPECT_THROW(search.Observe(odom, scan, &matcher, {}, {&matcher}),
               std::invalid_argument);
  EXPECT_EQ(search.Observe(odom, scan, &matcher).status, "waiting_for_motion");
  auto restarted = Odom(1);
  ++restarted.generation;
  auto restarted_scan =
      Scan(*cloud, restarted, Eigen::Isometry3d::Identity(), 1);
  EXPECT_EQ(search.Observe(restarted, restarted_scan, &matcher).status,
            "epoch_or_order_invalid");
  odom = restarted;
  scan = restarted_scan;
  EXPECT_EQ(search.Observe(odom, scan, &matcher).status, "waiting_for_motion");
  config.translation_step_m.x() = 0.001;
  EXPECT_THROW(SubmapRelocalizer(config, Metadata(), *cloud),
               std::invalid_argument);
}

TEST(SubmapRelocalizerTest, StationaryObservationsExpireWithoutProposal) {
  const auto cloud = Map();
  const auto config = SearchConfig();
  map::ScanToMapLocalizer matcher(MatcherConfig());
  std::string error;
  ASSERT_TRUE(matcher.Configure(Metadata(), cloud, &error)) << error;
  SubmapRelocalizer search(config, Metadata(), *cloud);
  for (int i = 0; i < 4; ++i) {
    auto odom = Odom(i);
    odom.odom_from_base.translation().setZero();
    const auto result = search.Observe(
        odom, Scan(*cloud, odom, Eigen::Isometry3d::Identity(), i), &matcher);
    EXPECT_EQ(result.status, "waiting_for_motion");
    EXPECT_FALSE(result.map_from_base);
  }
  auto odom = Odom(21);
  odom.odom_from_base.translation().setZero();
  EXPECT_EQ(
      search
          .Observe(odom, Scan(*cloud, odom, Eigen::Isometry3d::Identity(), 21),
                   &matcher)
          .status,
      "submap_expired");
}

TEST(SubmapRelocalizerTest, RejectsEquivalentDistinctPlaces) {
  const auto local_cloud = Map();
  const auto map_cloud = Map(true);
  auto config = SearchConfig();
  config.region.search_maximum.x() = 12.05;
  config.translation_step_m.x() = 12.0;
  config.grid_poses_per_scan = 2;
  map::ScanToMapLocalizer matcher(MatcherConfig());
  map::ScanToMapLocalizer second_matcher(MatcherConfig());
  std::string error;
  ASSERT_TRUE(matcher.Configure(Metadata(), map_cloud, &error)) << error;
  ASSERT_TRUE(second_matcher.Configure(Metadata(), map_cloud, &error)) << error;
  SubmapRelocalizer search(config, Metadata(), *map_cloud);
  Eigen::Isometry3d truth = Eigen::Isometry3d::Identity();
  truth.translation() = Eigen::Vector3d(-0.05, -0.05, -0.05);
  truth.linear() =
      Eigen::AngleAxisd(-0.05, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  for (int i = 0; i < 3; ++i) {
    const auto odom = Odom(i);
    const auto result = search.Observe(odom, Scan(*local_cloud, odom, truth, i),
                                       &matcher, {}, {&second_matcher});
    if (i == 2) {
      EXPECT_EQ(result.status, "ambiguous") << result.detail;
      EXPECT_EQ(result.candidates, 2);
      EXPECT_FALSE(result.map_from_base);
    }
  }
}

TEST(SubmapRelocalizerTest, ParallelVerificationRetainsSerialWinner) {
  const auto local_cloud = Map();
  auto map_cloud = std::make_shared<map::PointCloud>(*local_cloud);
  for (const auto& p : *local_cloud) {
    if (p.x == 3.0f || p.y == 2.5f)
      map_cloud->emplace_back(p.x + 12.0f, p.y, p.z);
  }
  auto config = SearchConfig();
  config.region.search_maximum.x() = 12.05;
  config.translation_step_m.x() = 12;
  config.grid_poses_per_scan = 2;
  map::ScanToMapLocalizer serial_matcher(MatcherConfig());
  map::ScanToMapLocalizer parallel_matcher(MatcherConfig());
  map::ScanToMapLocalizer second_matcher(MatcherConfig());
  std::string error;
  ASSERT_TRUE(serial_matcher.Configure(Metadata(), map_cloud, &error)) << error;
  ASSERT_TRUE(parallel_matcher.Configure(Metadata(), map_cloud, &error))
      << error;
  ASSERT_TRUE(second_matcher.Configure(Metadata(), map_cloud, &error)) << error;
  SubmapRelocalizer serial(config, Metadata(), *map_cloud);
  SubmapRelocalizer parallel(config, Metadata(), *map_cloud);
  Eigen::Isometry3d truth = Eigen::Isometry3d::Identity();
  truth.translation() = Eigen::Vector3d(-0.05, -0.05, -0.05);
  truth.linear() =
      Eigen::AngleAxisd(-0.05, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  for (int i = 0; i < 3; ++i) {
    const auto odom = Odom(i);
    const auto scan = Scan(*local_cloud, odom, truth, i);
    const auto a = serial.Observe(odom, scan, &serial_matcher);
    const auto b =
        parallel.Observe(odom, scan, &parallel_matcher, {}, {&second_matcher});
    EXPECT_EQ(a.status, b.status);
    if (i == 2) {
      ASSERT_TRUE(a.map_from_base) << a.status;
      ASSERT_TRUE(b.map_from_base) << b.status;
      EXPECT_LT(
          (a.map_from_base->translation() - b.map_from_base->translation())
              .norm(),
          1e-6);
      EXPECT_LT((b.map_from_base->translation() -
                 (truth * odom.odom_from_base).translation())
                    .norm(),
                0.05);
    }
  }
}

TEST(SubmapRelocalizerTest, RejectsCandidateTruncation) {
  const auto local_cloud = Map();
  const auto map_cloud = Map(true);
  auto config = SearchConfig();
  config.region.search_maximum.x() = 12.05;
  config.translation_step_m.x() = 12.0;
  config.grid_poses_per_scan = 1;
  config.maximum_candidates = 1;
  map::ScanToMapLocalizer matcher(MatcherConfig());
  std::string error;
  ASSERT_TRUE(matcher.Configure(Metadata(), map_cloud, &error)) << error;
  SubmapRelocalizer search(config, Metadata(), *map_cloud);
  Eigen::Isometry3d truth = Eigen::Isometry3d::Identity();
  truth.translation() = Eigen::Vector3d(-0.05, -0.05, -0.05);
  truth.linear() =
      Eigen::AngleAxisd(-0.05, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  auto odom = Odom(0);
  auto result =
      search.Observe(odom, Scan(*local_cloud, odom, truth, 0), &matcher);
  EXPECT_EQ(result.status, "searching");
  EXPECT_EQ(result.grid_evaluated, 1);
  odom = Odom(1);
  result = search.Observe(odom, Scan(*local_cloud, odom, truth, 1), &matcher);
  EXPECT_EQ(result.status, "candidate_budget_exhausted");
  EXPECT_FALSE(result.map_from_base);
}

TEST(SubmapRelocalizerTest, RejectsUnobservedSearchCoverage) {
  const auto cloud = Map();
  auto config = SearchConfig();
  config.region.observed_maximum.x() = 0.1;
  map::ScanToMapLocalizer matcher(MatcherConfig());
  std::string error;
  ASSERT_TRUE(matcher.Configure(Metadata(), cloud, &error)) << error;
  SubmapRelocalizer search(config, Metadata(), *cloud);
  const auto odom = Odom(0);
  const auto result = search.Observe(
      odom, Scan(*cloud, odom, Eigen::Isometry3d::Identity(), 0), &matcher);
  EXPECT_EQ(result.status, "coverage_incomplete");
  EXPECT_EQ(result.insufficient_coverage, 1);
  EXPECT_FALSE(result.map_from_base);
}

TEST(SubmapRelocalizerTest, ExcludesUnknownWhenOverlapUpperBoundIsTooLow) {
  const auto cloud = Map();
  auto config = SearchConfig();
  config.region.observed_maximum.x() = 0.1;
  map::ScanToMapLocalizer matcher(MatcherConfig());
  std::string error;
  ASSERT_TRUE(matcher.Configure(Metadata(), cloud, &error)) << error;
  SubmapRelocalizer search(config, Metadata(), *cloud);
  const auto odom = Odom(0);
  auto scan = Scan(*cloud, odom, Eigen::Isometry3d::Identity(), 0);
  auto points = std::make_shared<map::PointCloud>();
  for (int i = 0; i < 80; ++i) {
    points->emplace_back(-6.0f, -2.0f + 0.2f * (i % 20),
                         1.0f + 0.2f * (i / 20));
  }
  for (int i = 0; i < 20; ++i) {
    points->emplace_back(2.0f, -2.0f + 0.2f * i, 1.0f);
  }
  scan.points = points;
  const auto result = search.Observe(odom, scan, &matcher);
  EXPECT_EQ(result.status, "no_candidates");
  EXPECT_EQ(result.insufficient_coverage, 0);
  EXPECT_FALSE(result.map_from_base);
}

}  // namespace
}  // namespace apollo::localization::scan2map
