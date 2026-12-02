// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#include "modules/localization/global_alignment/global_alignment_manager.h"

#include <chrono>
#include <cmath>
#include <filesystem>  // NOLINT(build/c++17)
#include <memory>
#include <string>

#include "gtest/gtest.h"

#include "pcl/io/pcd_io.h"

#include "modules/localization/global_alignment/rtk_alignment_source.h"
#include "modules/localization/global_alignment/scan2map/sha256.h"
#include "modules/localization/global_alignment/sdmap_alignment_source.h"

namespace apollo::localization::global_alignment {
namespace {

constexpr double kPi = 3.14159265358979323846;

void PopulateStraightOdom(local_odom::SlidingWindowOdomBuffer* buffer,
                          const std::string& session, int count, double speed_x,
                          double heading_global_offset = 0.0) {
  (void)heading_global_offset;
  for (int i = 0; i < count; ++i) {
    local_odom::OdomSample s;
    s.measurement_time_unix_ns = 1'000'000'000LL + i * 100'000'000LL;
    s.source_sequence = static_cast<uint64_t>(i + 1);
    s.producer_session = session;
    s.generation = 1;
    s.odom_2d.x = speed_x * (0.1 * i);
    s.odom_2d.y = 0.0;
    s.odom_2d.heading = 0.0;
    s.odom3d_from_base.translation() = Eigen::Vector3d(s.odom_2d.x, 0.0, 0.0);
    s.health = local_odom::ODOM_HEALTHY;
    std::string err;
    ASSERT_TRUE(buffer->AddSample(s, &err)) << err;
  }
}

TEST(GlobalAlignmentMathTest, InverseTransformAnd3dProjectionAreExact) {
  local_odom::Odom2dState o2d;
  o2d.x = 12.3;
  o2d.y = -4.7;
  o2d.heading = 0.42;

  Se2Transform odom2d_from_global;
  Se2Transform global_from_odom2d;
  ASSERT_TRUE(ComputeOdom2dGlobalPair(
      o2d, 105.0, -32.0, 1.15, &odom2d_from_global, &global_from_odom2d));
  const Eigen::Vector2d back_to_odom =
      ApplySe2(odom2d_from_global, {105.0, -32.0});
  EXPECT_NEAR(back_to_odom.x(), o2d.x, 1e-9);
  EXPECT_NEAR(back_to_odom.y(), o2d.y, 1e-9);
  const Eigen::Vector2d to_global =
      ApplySe2(global_from_odom2d, {o2d.x, o2d.y});
  EXPECT_NEAR(to_global.x(), 105.0, 1e-9);
  EXPECT_NEAR(to_global.y(), -32.0, 1e-9);

  // Also test 3D projection:
  Eigen::Isometry3d odom3d_from_base = Eigen::Isometry3d::Identity();
  odom3d_from_base.translation() = Eigen::Vector3d(10.0, 2.0, 1.5);
  odom3d_from_base.linear() =
      Eigen::AngleAxisd(0.42, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  Eigen::Isometry3d map_from_odom3d = Eigen::Isometry3d::Identity();
  map_from_odom3d.translation() = Eigen::Vector3d(50.0, -20.0, 3.0);
  map_from_odom3d.linear() =
      Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  Eigen::Isometry3d map_from_base;
  ASSERT_TRUE(ProjectGlobal3dToOdom2dPair(odom3d_from_base, o2d,
                                          map_from_odom3d, &odom2d_from_global,
                                          &global_from_odom2d, &map_from_base));
  const Eigen::Vector2d proj = ApplySe2(
      odom2d_from_global,
      {map_from_base.translation().x(), map_from_base.translation().y()});
  EXPECT_NEAR(proj.x(), o2d.x, 1e-9);
  EXPECT_NEAR(proj.y(), o2d.y, 1e-9);
}

TEST(RtkAlignmentSourceTest, AlignsTimeAndLeverArmWithDualHeading) {
  local_odom::SlidingWindowBufferOptions buf_opts;
  buf_opts.maximum_interpolation_gap_ns = 200'000'000ULL;
  local_odom::SlidingWindowOdomBuffer buffer(buf_opts);
  PopulateStraightOdom(&buffer, "sess-rtk", 20, 10.0);  // 10 m/s along +X

  local_odom::RtkAlignmentConfig cfg;
  cfg.set_enabled(true);
  cfg.set_utm_zone(50);
  cfg.set_northern_hemisphere(true);
  cfg.set_lever_x_m(1.5);
  cfg.set_lever_y_m(0.0);
  cfg.set_require_rtk_fixed(true);

  RtkAlignmentSource rtk;
  std::string err;
  ASSERT_TRUE(rtk.Init(cfg, "odom_2d", true, &err)) << err;

  // Compute exact UTM origin from reference point (39.9 N, 116.4 E).
  UtmProjector ref_proj;
  ASSERT_TRUE(ref_proj.Init(50, true, 0.0, 0.0, &err));
  double e0 = 0.0;
  double n0 = 0.0;
  ASSERT_TRUE(ref_proj.ProjectWgs84ToLocal(39.9, 116.4, &e0, &n0));
  cfg.set_origin_easting_m(e0);
  cfg.set_origin_northing_m(n0);
  ASSERT_TRUE(rtk.Init(cfg, "odom_2d", true, &err)) << err;

  // Heading: true north azimuth = 90 deg -> East (ENU yaw = 0 rad).
  apollo::drivers::gnss::Heading hd;
  hd.set_measurement_time(1.55);  // Exact mid-sample (between 1.5s and 1.6s)
  hd.set_solution_status(apollo::drivers::gnss::SOL_COMPUTED);
  hd.set_position_type(apollo::drivers::gnss::NARROW_INT);
  hd.set_heading(90.0F);
  hd.set_heading_std_dev(0.2F);
  EXPECT_TRUE(rtk.UpdateHeading(hd));

  // Vehicle base_link at t = 1.55s is at odom_2d.x = 5.5m; antenna at +1.5m.
  apollo::drivers::gnss::GnssBestPose gnss;
  gnss.set_measurement_time(1.55);
  gnss.set_sol_status(apollo::drivers::gnss::SOL_COMPUTED);
  gnss.set_sol_type(apollo::drivers::gnss::NARROW_INT);
  gnss.set_datum_id(apollo::drivers::gnss::WGS84);
  gnss.set_latitude(39.9);
  gnss.set_longitude(116.4);
  gnss.set_latitude_std_dev(0.02F);
  gnss.set_longitude_std_dev(0.02F);
  gnss.set_num_sats_in_solution(18);

  const auto est = rtk.UpdateGnss(gnss, buffer);
  ASSERT_TRUE(est.valid) << est.reason;
  EXPECT_TRUE(est.has_yaw_observation);
  EXPECT_FALSE(rtk.latest_health().has_odom_displacement_residual_e_m());
  // Since antenna is at UTM(0,0) and lever_x=1.5 along East, base_link global
  // X is -1.5 while odom_2d X at t=1.55s is +5.5 -> global(0) maps to
  // odom(7.0).
  const Eigen::Vector2d odom_pt = ApplySe2(est.odom2d_from_global, {0.0, 0.0});
  EXPECT_NEAR(odom_pt.x(), 7.0, 1e-3);
  EXPECT_NEAR(odom_pt.y(), 0.0, 1e-3);
  EXPECT_NEAR(est.odom2d_from_global.yaw, 0.0, 1e-3);
  gnss.set_measurement_time(1.65);
  const auto inconsistent = rtk.UpdateGnss(gnss, buffer);
  EXPECT_FALSE(inconsistent.valid);
  EXPECT_EQ(inconsistent.reason, "gnss_odom_consistency_failed");
  EXPECT_NEAR(rtk.latest_health().odom_displacement_residual_e_m(), -1.0, 1e-6);
  EXPECT_NEAR(rtk.latest_health().odom_displacement_residual_n_m(), 0.0, 1e-6);
  EXPECT_NEAR(rtk.latest_health().odom_displacement_residual_window_s(), 0.1,
              1e-9);
}

TEST(RtkAlignmentSourceTest, HeadingIsConsumedOnceAndInvalidationClearsIt) {
  local_odom::SlidingWindowBufferOptions options;
  local_odom::SlidingWindowOdomBuffer buffer(options);
  PopulateStraightOdom(&buffer, "sess-heading", 10, 0.0);
  local_odom::RtkAlignmentConfig cfg;
  cfg.set_enabled(true);
  cfg.set_expected_baseline_length_m(1.5);
  cfg.set_baseline_length_tolerance_m(0.1);
  cfg.set_diagnostic_vector_max_residual_m(0.1);
  cfg.set_diagnostic_vector_min_window_s(0.05);
  RtkAlignmentSource rtk;
  std::string err;
  ASSERT_TRUE(rtk.Init(cfg, "odom_2d", true, &err)) << err;
  apollo::drivers::gnss::Heading heading;
  heading.set_measurement_time(1.0);
  heading.set_solution_status(apollo::drivers::gnss::SOL_COMPUTED);
  heading.set_position_type(apollo::drivers::gnss::NARROW_INT);
  heading.set_heading(90.0F);
  heading.set_heading_std_dev(0.2F);
  heading.set_baseline_length(1.5F);
  ASSERT_TRUE(rtk.UpdateHeading(heading));
  apollo::drivers::gnss::GnssBestPose gnss;
  gnss.set_measurement_time(1.0);
  gnss.set_sol_status(apollo::drivers::gnss::SOL_COMPUTED);
  gnss.set_sol_type(apollo::drivers::gnss::NARROW_INT);
  gnss.set_latitude(39.9);
  gnss.set_longitude(116.4);
  gnss.set_latitude_std_dev(0.02F);
  gnss.set_longitude_std_dev(0.02F);
  gnss.set_num_sats_in_solution(18);
  auto est = rtk.UpdateGnss(gnss, buffer);
  ASSERT_TRUE(est.valid) << est.reason;
  EXPECT_TRUE(est.has_yaw_observation);
  EXPECT_EQ(rtk.latest_health().odom_vector_consistency(),
            apollo::drivers::gnss::GnssDiagnostics::UNKNOWN);
  gnss.set_measurement_time(1.1);
  gnss.set_latitude(39.9000027);
  est = rtk.UpdateGnss(gnss, buffer);
  ASSERT_TRUE(est.valid) << est.reason;
  EXPECT_FALSE(est.has_yaw_observation);
  EXPECT_EQ(rtk.latest_health().odom_vector_consistency(),
            apollo::drivers::gnss::GnssDiagnostics::FAIL);
  est = rtk.UpdateGnss(gnss, buffer);
  EXPECT_FALSE(est.valid);
  EXPECT_FALSE(rtk.latest_health().usable_position());
  EXPECT_EQ(rtk.latest_health().odom_vector_consistency(),
            apollo::drivers::gnss::GnssDiagnostics::UNKNOWN);
  heading.set_measurement_time(1.2);
  heading.clear_baseline_length();
  EXPECT_FALSE(rtk.UpdateHeading(heading));
  gnss.set_measurement_time(1.2);
  gnss.set_latitude(39.9);
  est = rtk.UpdateGnss(gnss, buffer);
  ASSERT_TRUE(est.valid) << est.reason;
  EXPECT_FALSE(est.has_yaw_observation);
  EXPECT_EQ(rtk.latest_health().odom_vector_consistency(),
            apollo::drivers::gnss::GnssDiagnostics::PASS);
  EXPECT_FALSE(rtk.latest_health().dual_antenna_heading_valid());
}

TEST(RtkAlignmentSourceTest, AntennaLeverIncludesPitch) {
  local_odom::SlidingWindowBufferOptions options;
  local_odom::SlidingWindowOdomBuffer buffer(options);
  local_odom::OdomSample sample;
  sample.measurement_time_unix_ns = 1'000'000'000LL;
  sample.source_sequence = 1;
  sample.producer_session = "tilt";
  sample.generation = 1;
  sample.odom3d_from_base.linear() =
      Eigen::AngleAxisd(kPi / 6.0, Eigen::Vector3d::UnitY()).toRotationMatrix();
  sample.health = local_odom::ODOM_HEALTHY;
  std::string err;
  ASSERT_TRUE(buffer.AddSample(sample, &err)) << err;
  local_odom::RtkAlignmentConfig cfg;
  cfg.set_enabled(true);
  cfg.set_lever_z_m(2.0);
  RtkAlignmentSource rtk;
  ASSERT_TRUE(rtk.Init(cfg, "odom_2d", true, &err)) << err;
  apollo::drivers::gnss::GnssBestPose gnss;
  gnss.set_measurement_time(1.0);
  gnss.set_sol_status(apollo::drivers::gnss::SOL_COMPUTED);
  gnss.set_sol_type(apollo::drivers::gnss::NARROW_INT);
  gnss.set_latitude(39.9);
  gnss.set_longitude(116.4);
  gnss.set_latitude_std_dev(0.02F);
  gnss.set_longitude_std_dev(0.02F);
  gnss.set_num_sats_in_solution(18);
  const auto est = rtk.UpdateGnss(gnss, buffer);
  ASSERT_TRUE(est.valid) << est.reason;
  EXPECT_NEAR(est.antenna_lever.x(), 1.0, 1e-12);
  EXPECT_NEAR(est.antenna_lever.y(), 0.0, 1e-12);
}

TEST(RtkAlignmentSourceTest, VectorCheckIsUnknownWhenOdomDegraded) {
  local_odom::SlidingWindowBufferOptions options;
  local_odom::SlidingWindowOdomBuffer buffer(options);
  std::string error;
  for (int i = 0; i < 2; ++i) {
    local_odom::OdomSample sample;
    sample.measurement_time_unix_ns = 1'000'000'000LL + i * 100'000'000LL;
    sample.source_sequence = i + 1;
    sample.producer_session = "degraded";
    sample.generation = 1;
    sample.health = i == 0 ? local_odom::ODOM_HEALTHY
                           : local_odom::ODOM_LIDAR_DEGRADED_WHEEL_NHC;
    ASSERT_TRUE(buffer.AddSample(sample, &error)) << error;
  }
  local_odom::RtkAlignmentConfig config;
  config.set_enabled(true);
  config.set_diagnostic_vector_max_residual_m(0.1);
  config.set_diagnostic_vector_min_window_s(0.05);
  RtkAlignmentSource rtk;
  ASSERT_TRUE(rtk.Init(config, "odom_2d", true, &error)) << error;
  apollo::drivers::gnss::Heading heading;
  heading.set_measurement_time(1.0);
  heading.set_solution_status(apollo::drivers::gnss::SOL_COMPUTED);
  heading.set_position_type(apollo::drivers::gnss::NARROW_INT);
  heading.set_heading(90.0);
  heading.set_heading_std_dev(0.2);
  ASSERT_TRUE(rtk.UpdateHeading(heading));
  apollo::drivers::gnss::GnssBestPose gnss;
  gnss.set_measurement_time(1.0);
  gnss.set_sol_status(apollo::drivers::gnss::SOL_COMPUTED);
  gnss.set_sol_type(apollo::drivers::gnss::NARROW_INT);
  gnss.set_latitude(39.9);
  gnss.set_longitude(116.4);
  gnss.set_latitude_std_dev(0.02);
  gnss.set_longitude_std_dev(0.02);
  gnss.set_num_sats_in_solution(18);
  ASSERT_TRUE(rtk.UpdateGnss(gnss, buffer).valid);
  gnss.set_measurement_time(1.1);
  gnss.set_latitude(39.9000027);
  ASSERT_TRUE(rtk.UpdateGnss(gnss, buffer).valid);
  EXPECT_EQ(rtk.latest_health().odom_vector_consistency(),
            apollo::drivers::gnss::GnssDiagnostics::UNKNOWN);
}

TEST(GlobalAlignmentKalmanFilterTest, HeadingInitializationConsumesItOnce) {
  local_odom::KalmanFusionConfig config;
  GlobalAlignmentKalmanFilter kf;
  std::string err;
  ASSERT_TRUE(kf.Init(config, &err)) << err;
  GlobalAlignmentEstimate obs;
  obs.valid = true;
  obs.odom_session = "sess-once";
  obs.odom_generation = 1;
  obs.global_frame = "enu";
  obs.measurement_time_unix_ns = 1'000'000'000LL;
  obs.observation_cov_xy = Eigen::Matrix2d::Identity();
  GlobalAlignmentEstimate fused;
  ASSERT_TRUE(kf.Update(obs, false, &fused));
  obs.measurement_time_unix_ns = 1'100'000'000LL;
  obs.has_yaw_observation = true;
  obs.global_base_yaw = 0.5;
  obs.observation_yaw_var_rad2 = 0.04;
  ASSERT_TRUE(kf.Update(obs, false, &fused));
  EXPECT_NEAR(kf.covariance()(2, 2), 1.0 / (1.0 / (kPi * kPi) + 1.0 / 0.04),
              1e-12);
}

TEST(GlobalAlignmentKalmanFilterTest, RejectsInvalidCovarianceAndYaw) {
  local_odom::KalmanFusionConfig config;
  GlobalAlignmentKalmanFilter kf;
  std::string err;
  ASSERT_TRUE(kf.Init(config, &err)) << err;
  GlobalAlignmentEstimate obs;
  obs.valid = true;
  obs.measurement_time_unix_ns = 1'000'000'000LL;
  obs.observation_cov_xy.setZero();
  GlobalAlignmentEstimate fused;
  EXPECT_FALSE(kf.Update(obs, false, &fused));
  EXPECT_FALSE(kf.initialized());
  obs.observation_cov_xy = Eigen::Matrix2d::Identity();
  obs.has_yaw_observation = true;
  obs.observation_yaw_var_rad2 = 0.0;
  EXPECT_FALSE(kf.Update(obs, false, &fused));
  EXPECT_FALSE(kf.initialized());
}

TEST(GlobalAlignmentKalmanFilterTest, AntennaInitializationPropagatesYawError) {
  local_odom::KalmanFusionConfig config;
  GlobalAlignmentKalmanFilter kf;
  std::string err;
  ASSERT_TRUE(kf.Init(config, &err)) << err;
  GlobalAlignmentEstimate obs;
  obs.valid = true;
  obs.odom_session = "sess-lever";
  obs.odom_generation = 1;
  obs.global_frame = "enu";
  obs.measurement_time_unix_ns = 1'000'000'000LL;
  obs.has_yaw_observation = true;
  obs.observation_yaw_var_rad2 = 0.04;
  obs.observation_cov_xy = Eigen::Matrix2d::Identity() * 0.01;
  obs.has_antenna_position = true;
  obs.global_antenna = Eigen::Vector2d(2.0, 0.0);
  obs.antenna_lever = Eigen::Vector2d(2.0, 0.0);
  GlobalAlignmentEstimate fused;
  ASSERT_TRUE(kf.Update(obs, false, &fused));
  EXPECT_NEAR(kf.pivot_state_xy_yaw()(0), 0.0, 1e-12);
  EXPECT_NEAR(kf.covariance()(1, 1), 0.17, 1e-12);
  EXPECT_NEAR(kf.covariance()(1, 2), -0.08, 1e-12);
  obs.measurement_time_unix_ns = 1'100'000'000LL;
  obs.has_yaw_observation = false;
  obs.global_antenna.y() = 0.1;
  ASSERT_TRUE(kf.Update(obs, false, &fused));
  EXPECT_FALSE(fused.outlier_rejected);
  EXPECT_NEAR(kf.pivot_state_xy_yaw()(0), 0.0, 1e-12);
  EXPECT_NEAR(kf.pivot_state_xy_yaw()(1), 0.05, 1e-12);
  EXPECT_NEAR(kf.pivot_state_xy_yaw()(2), 0.0, 1e-12);
  EXPECT_NEAR(kf.covariance()(1, 1), 0.165, 1e-12);
}

TEST(SdMapAlignmentSourceTest, SnapsGnssToRoadCorridorSegment) {
  local_odom::SlidingWindowBufferOptions buf_opts;
  buf_opts.maximum_interpolation_gap_ns = 200'000'000ULL;
  local_odom::SlidingWindowOdomBuffer buffer(buf_opts);
  PopulateStraightOdom(&buffer, "sess-sd", 20, 10.0);

  UtmProjector ref_proj;
  std::string err;
  ASSERT_TRUE(ref_proj.Init(50, true, 0.0, 0.0, &err));
  double e0 = 0.0;
  double n0 = 0.0;
  ASSERT_TRUE(ref_proj.ProjectWgs84ToLocal(39.9, 116.4, &e0, &n0));

  local_odom::SdMapMatchConfig cfg;
  cfg.set_enabled(true);
  cfg.set_utm_zone(50);
  cfg.set_northern_hemisphere(true);
  // Shift origin 4m south so GNSS at (39.9, 116.4) has y=+4m relative to
  // segment y=0 along East.
  cfg.set_origin_easting_m(e0);
  cfg.set_origin_northing_m(n0 - 4.0);
  auto* seg = cfg.add_road_segments();
  seg->set_id(101);
  seg->set_x1(-50.0);
  seg->set_y1(0.0);
  seg->set_x2(50.0);
  seg->set_y2(0.0);

  SdMapAlignmentSource sdmap;
  ASSERT_TRUE(sdmap.Init(cfg, "odom_2d", true, &err)) << err;

  apollo::drivers::gnss::GnssBestPose gnss;
  gnss.set_measurement_time(1.50);
  gnss.set_sol_status(apollo::drivers::gnss::SOL_COMPUTED);
  gnss.set_latitude(39.9);
  gnss.set_longitude(116.4);
  gnss.set_latitude_std_dev(1.5F);
  gnss.set_longitude_std_dev(1.5F);
  gnss.set_num_sats_in_solution(12);

  const auto est = sdmap.UpdateGnss(gnss, buffer);
  ASSERT_TRUE(est.valid) << est.reason;
  EXPECT_EQ(est.reason, "sdmap_road_snapped");
  EXPECT_FALSE(est.high_confidence_reanchor);
  // Weak 1D lateral corridor constraint: sigma_perp >= 4.5m, sigma_para >=
  // 100m.
  EXPECT_GE(est.observation_cov_xy(1, 1), 4.5 * 4.5 - 1e-6);
  EXPECT_GE(est.observation_cov_xy(0, 0), 100.0 * 100.0 - 1e-6);
  // Snapped to road y=0 at t=1.5s where odom_2d=(5.0, 0.0):
  const Eigen::Vector2d odom_of_road_origin =
      ApplySe2(est.odom2d_from_global, {0.0, 0.0});
  EXPECT_NEAR(odom_of_road_origin.x(), 5.0, 1e-3);
  EXPECT_NEAR(odom_of_road_origin.y(), 0.0, 1e-3);
}

TEST(GlobalAlignmentManagerTest, DriverDiagnosticsMatchEpochAndSourceOnly) {
  local_odom::SlidingWindowBufferOptions options;
  local_odom::SlidingWindowOdomBuffer buffer(options);
  PopulateStraightOdom(&buffer, "diag", 5, 0.0);
  local_odom::GlobalAlignmentConfig config;
  config.set_enabled(true);
  config.mutable_rtk()->set_enabled(true);
  GlobalAlignmentManager manager;
  std::string error;
  ASSERT_TRUE(manager.Init(config, "odom_2d", "base_link", true, &error))
      << error;
  apollo::drivers::gnss::GnssDiagnostics diagnostic;
  diagnostic.set_event(apollo::drivers::gnss::GnssDiagnostics::POSITION);
  diagnostic.set_measurement_time(1.0);
  diagnostic.set_position_source(apollo::drivers::gnss::Gnss::BEST_POSITION);
  diagnostic.set_fixed_cooldown(apollo::drivers::gnss::GnssDiagnostics::FAIL);
  EXPECT_FALSE(manager.UpdateGnssDiagnostics(diagnostic));
  diagnostic.set_position_source(
      apollo::drivers::gnss::Gnss::BEST_GNSS_POSITION);
  EXPECT_FALSE(manager.UpdateGnssDiagnostics(diagnostic));

  apollo::drivers::gnss::GnssBestPose gnss;
  gnss.set_measurement_time(1.0);
  gnss.set_sol_status(apollo::drivers::gnss::SOL_COMPUTED);
  gnss.set_sol_type(apollo::drivers::gnss::NARROW_INT);
  gnss.set_latitude(39.9);
  gnss.set_longitude(116.4);
  gnss.set_latitude_std_dev(0.02F);
  gnss.set_longitude_std_dev(0.02F);
  gnss.set_num_sats_in_solution(18);
  const auto estimate = manager.ProcessGnss(gnss, buffer);
  ASSERT_TRUE(estimate.valid) << estimate.reason;
  auto health = manager.GetGnssHealth();
  ASSERT_EQ(health.driver_diagnostics_size(), 1);
  EXPECT_EQ(health.driver_diagnostics(0).fixed_cooldown(),
            apollo::drivers::gnss::GnssDiagnostics::FAIL);
  EXPECT_TRUE(health.usable_position());

  diagnostic.set_event(apollo::drivers::gnss::GnssDiagnostics::HEADING);
  EXPECT_TRUE(manager.UpdateGnssDiagnostics(diagnostic));
  EXPECT_EQ(manager.GetGnssHealth().driver_diagnostics_size(), 2);
  gnss.set_measurement_time(1.1);
  ASSERT_TRUE(manager.ProcessGnss(gnss, buffer).valid);
  EXPECT_EQ(manager.GetGnssHealth().driver_diagnostics_size(), 0);
  EXPECT_FALSE(manager.UpdateGnssDiagnostics(diagnostic));
  manager.Reset();
  EXPECT_EQ(manager.GetGnssHealth().driver_diagnostics_size(), 0);
}

TEST(GlobalAlignmentManagerTest,
     InvalidHeadingEventInvalidatesOnlyOlderHeading) {
  local_odom::SlidingWindowBufferOptions options;
  local_odom::SlidingWindowOdomBuffer buffer(options);
  PopulateStraightOdom(&buffer, "diag-heading", 5, 0.0);
  local_odom::GlobalAlignmentConfig config;
  config.set_enabled(true);
  config.mutable_rtk()->set_enabled(true);
  config.mutable_kalman()->set_enable_kalman_fusion(false);
  GlobalAlignmentManager manager;
  std::string error;
  ASSERT_TRUE(manager.Init(config, "odom_2d", "base_link", true, &error))
      << error;
  apollo::drivers::gnss::Heading heading;
  heading.set_measurement_time(1.0);
  heading.set_solution_status(apollo::drivers::gnss::SOL_COMPUTED);
  heading.set_heading(90.0);
  heading.set_heading_std_dev(0.2);
  manager.UpdateHeading(heading);
  apollo::drivers::gnss::GnssDiagnostics invalid;
  invalid.set_event(apollo::drivers::gnss::GnssDiagnostics::HEADING);
  invalid.set_measurement_time(1.1);
  invalid.set_heading_solution(apollo::drivers::gnss::GnssDiagnostics::FAIL);
  manager.UpdateGnssDiagnostics(invalid);
  apollo::drivers::gnss::GnssBestPose gnss;
  gnss.set_measurement_time(1.1);
  gnss.set_sol_status(apollo::drivers::gnss::SOL_COMPUTED);
  gnss.set_sol_type(apollo::drivers::gnss::NARROW_INT);
  gnss.set_latitude(39.9);
  gnss.set_longitude(116.4);
  gnss.set_latitude_std_dev(0.02);
  gnss.set_longitude_std_dev(0.02);
  gnss.set_num_sats_in_solution(18);
  ASSERT_TRUE(manager.ProcessGnss(gnss, buffer).valid);
  EXPECT_FALSE(manager.GetGnssHealth().usable_heading());
  heading.set_measurement_time(1.2);
  manager.UpdateHeading(heading);
  manager.UpdateGnssDiagnostics(invalid);
  gnss.set_measurement_time(1.2);
  ASSERT_TRUE(manager.ProcessGnss(gnss, buffer).valid);
  EXPECT_TRUE(manager.GetGnssHealth().usable_heading());
}

TEST(GlobalAlignmentManagerTest, PriorDerivedSdMapDoesNotUpdateKalmanFilter) {
  local_odom::SlidingWindowBufferOptions options;
  local_odom::SlidingWindowOdomBuffer buffer(options);
  PopulateStraightOdom(&buffer, "correlation", 5, 0.0);
  std::string error;
  UtmProjector projector;
  ASSERT_TRUE(projector.Init(50, true, 0.0, 0.0, &error));
  double east, north;
  ASSERT_TRUE(projector.ProjectWgs84ToLocal(39.9, 116.4, &east, &north));
  local_odom::GlobalAlignmentConfig config;
  config.set_enabled(true);
  config.mutable_rtk()->set_enabled(true);
  config.mutable_rtk()->set_origin_easting_m(east);
  config.mutable_rtk()->set_origin_northing_m(north);
  config.mutable_sdmap()->set_enabled(true);
  config.mutable_sdmap()->set_origin_easting_m(east);
  config.mutable_sdmap()->set_origin_northing_m(north);
  config.mutable_sdmap()->set_suppress_when_rtk_fixed(false);
  auto* segment = config.mutable_sdmap()->add_road_segments();
  segment->set_id(1);
  segment->set_x1(-100.0);
  segment->set_x2(100.0);
  segment->set_y1(2.0);
  segment->set_y2(2.0);
  GlobalAlignmentManager with_sdmap;
  ASSERT_TRUE(with_sdmap.Init(config, "odom_2d", "base_link", true, &error))
      << error;
  config.mutable_sdmap()->set_enabled(false);
  GlobalAlignmentManager without_sdmap;
  ASSERT_TRUE(without_sdmap.Init(config, "odom_2d", "base_link", true, &error))
      << error;
  apollo::drivers::gnss::GnssBestPose gnss;
  gnss.set_measurement_time(1.0);
  gnss.set_sol_status(apollo::drivers::gnss::SOL_COMPUTED);
  gnss.set_sol_type(apollo::drivers::gnss::NARROW_INT);
  gnss.set_latitude(39.9);
  gnss.set_longitude(116.4);
  gnss.set_latitude_std_dev(0.1F);
  gnss.set_longitude_std_dev(0.1F);
  gnss.set_num_sats_in_solution(18);
  const auto with = with_sdmap.ProcessGnss(gnss, buffer);
  const auto without = without_sdmap.ProcessGnss(gnss, buffer);
  ASSERT_TRUE(with.valid) << with.reason;
  ASSERT_TRUE(without.valid) << without.reason;
  EXPECT_TRUE(with.posterior_cov.isApprox(without.posterior_cov, 1e-12));
  EXPECT_NEAR(with.global_from_odom2d.y, without.global_from_odom2d.y, 1e-12);
}

TEST(GlobalAlignmentManagerTest,
     ArbitratesScan2MapOverRtkAndSdMapAndFlagsJumps) {
  local_odom::SlidingWindowBufferOptions buf_opts;
  buf_opts.maximum_interpolation_gap_ns = 200'000'000ULL;
  local_odom::SlidingWindowOdomBuffer buffer(buf_opts);
  PopulateStraightOdom(&buffer, "sess-mgr", 50, 5.0);

  UtmProjector ref_proj;
  std::string err;
  ASSERT_TRUE(ref_proj.Init(50, true, 0.0, 0.0, &err));
  double e0 = 0.0;
  double n0 = 0.0;
  ASSERT_TRUE(ref_proj.ProjectWgs84ToLocal(39.9, 116.4, &e0, &n0));

  local_odom::GlobalAlignmentConfig cfg;
  cfg.set_enabled(true);
  cfg.add_source_priority(local_odom::GLOBAL_ALIGNMENT_SCAN2MAP);
  cfg.add_source_priority(local_odom::GLOBAL_ALIGNMENT_RTK);
  cfg.add_source_priority(local_odom::GLOBAL_ALIGNMENT_SDMAP_MATCH);
  cfg.set_source_holdover_s(1.0);
  cfg.set_jump_translation_threshold_m(2.0);
  cfg.set_jump_yaw_threshold_rad(0.2);

  cfg.mutable_rtk()->set_enabled(true);
  cfg.mutable_rtk()->set_origin_easting_m(e0);
  cfg.mutable_rtk()->set_origin_northing_m(n0);

  cfg.mutable_sdmap()->set_enabled(true);
  cfg.mutable_sdmap()->set_origin_easting_m(e0 - 20.0);
  cfg.mutable_sdmap()->set_origin_northing_m(n0);

  // Verify raw priority mode when Kalman fusion is disabled.
  cfg.mutable_kalman()->set_enable_kalman_fusion(false);

  GlobalAlignmentManager mgr;
  ASSERT_TRUE(mgr.Init(cfg, "odom_2d", "base_link", true, &err)) << err;

  apollo::drivers::gnss::GnssBestPose gnss;
  gnss.set_measurement_time(1.50);
  gnss.set_sol_status(apollo::drivers::gnss::SOL_COMPUTED);
  gnss.set_sol_type(apollo::drivers::gnss::NARROW_INT);
  gnss.set_datum_id(apollo::drivers::gnss::WGS84);
  gnss.set_latitude(39.9);
  gnss.set_longitude(116.4);
  gnss.set_latitude_std_dev(0.05F);
  gnss.set_longitude_std_dev(0.05F);
  gnss.set_num_sats_in_solution(14);

  const auto first = mgr.ProcessGnss(gnss, buffer);
  ASSERT_TRUE(first.valid);
  EXPECT_EQ(first.source_type, local_odom::GLOBAL_ALIGNMENT_RTK);
  EXPECT_FALSE(first.jumped);

  // Instantaneous 0.2s +8.5m multipath spike fails ODOM-GNSS consistency.
  gnss.set_measurement_time(1.70);
  gnss.set_longitude(116.4 + 0.0001);  // ~8.5 m East jump
  (void)mgr.ProcessGnss(gnss, buffer);
  EXPECT_FALSE(mgr.GetGnssHealth().usable_position());

  // After > 2.0s outage window, a returning +8.5m post-outage fix triggers
  // jumped=true without mutating ODOM.
  gnss.set_measurement_time(4.00);
  gnss.set_longitude(116.4 + 0.0001);
  const auto jumped = mgr.ProcessGnss(gnss, buffer);
  ASSERT_TRUE(jumped.valid);
  EXPECT_TRUE(jumped.jumped);

  // Confirm ODOM history remained untouched.
  local_odom::OdomSample latest;
  ASSERT_TRUE(buffer.Latest(&latest));
  EXPECT_NEAR(latest.odom_2d.x, 5.0 * 4.9, 1e-9);
}

TEST(GlobalAlignmentKalmanFilterTest,
     RejectsSingleOutlierSpikeAndReanchorsAfterConsensus) {
  local_odom::KalmanFusionConfig kf_cfg;
  kf_cfg.set_enable_kalman_fusion(true);
  kf_cfg.set_reanchor_min_duration_s(2.0);
  kf_cfg.set_reanchor_min_distance_m(5.0);
  kf_cfg.set_reanchor_odom_consistency_m(0.3);

  GlobalAlignmentKalmanFilter kf;
  std::string err;
  ASSERT_TRUE(kf.Init(kf_cfg, &err)) << err;

  GlobalAlignmentEstimate obs;
  obs.valid = true;
  obs.odom_session = "sess-kf";
  obs.odom_generation = 1;
  obs.global_frame = "enu";
  obs.source_type = local_odom::GLOBAL_ALIGNMENT_RTK;
  obs.high_confidence_reanchor = true;
  obs.has_yaw_observation = true;
  obs.observation_cov_xy = Eigen::Matrix2d::Identity() * (0.05 * 0.05);
  obs.observation_yaw_var_rad2 = 0.02 * 0.02;

  GlobalAlignmentEstimate fused;
  obs.measurement_time_unix_ns = 1'000'000'000LL;
  obs.odom_2d_anchor.x = 0.0;
  obs.odom_2d_anchor.y = 0.0;
  obs.odom_2d_anchor.heading = 0.0;
  obs.global_base_x = 100.0;
  obs.global_base_y = 200.0;
  obs.global_base_yaw = 0.25;
  ASSERT_TRUE(kf.Update(obs, false, &fused));
  EXPECT_FALSE(fused.jumped);
  EXPECT_FALSE(fused.outlier_rejected);
  EXPECT_NEAR(fused.global_from_odom2d.x, 100.0, 1e-9);
  EXPECT_NEAR(fused.global_from_odom2d.y, 200.0, 1e-9);
  EXPECT_NEAR(fused.global_from_odom2d.yaw, 0.25, 1e-9);

  // Inject single 10m multipath spike -> must be rejected while holding state.
  obs.measurement_time_unix_ns = 1'100'000'000LL;
  obs.odom_2d_anchor.x = 1.0;
  obs.global_base_x = 100.0 + std::cos(0.25) + 10.0;
  obs.global_base_y = 200.0 + std::sin(0.25);
  ASSERT_TRUE(kf.Update(obs, false, &fused));
  EXPECT_TRUE(fused.outlier_rejected);
  EXPECT_FALSE(fused.jumped);
  EXPECT_NEAR(fused.global_from_odom2d.x, 100.0, 1e-6);

  // Inject consistent post-outage fixes shifted +5m across >= 2.0s AND >= 5.0m.
  for (int i = 0; i <= 5; ++i) {
    obs.measurement_time_unix_ns = 1'200'000'000LL + i * 500'000'000LL;
    obs.odom_2d_anchor.x = 2.0 + 1.0 * i;
    obs.global_base_x = 105.0 + obs.odom_2d_anchor.x * std::cos(0.25);
    obs.global_base_y = 200.0 + obs.odom_2d_anchor.x * std::sin(0.25);
    ASSERT_TRUE(kf.Update(obs, false, &fused));
    if (i < 5) {
      EXPECT_TRUE(fused.outlier_rejected);
      EXPECT_FALSE(fused.jumped);
    } else {
      EXPECT_FALSE(fused.outlier_rejected);
      EXPECT_TRUE(fused.jumped);
      EXPECT_EQ(fused.reason, "kalman_reanchored");
      EXPECT_NEAR(fused.global_from_odom2d.x, 105.0, 1e-6);
      EXPECT_EQ(fused.jump_count, 1U);
    }
  }
}

TEST(GlobalAlignmentKalmanFilterTest,
     FusesThreeSameFrameSourcesAndConvergesPositionOnlyHeading) {
  local_odom::SlidingWindowBufferOptions buf_opts;
  buf_opts.maximum_interpolation_gap_ns = 200'000'000ULL;
  local_odom::SlidingWindowOdomBuffer buffer(buf_opts);
  PopulateStraightOdom(&buffer, "sess-fuse", 30, 5.0);

  UtmProjector ref_proj;
  std::string err;
  ASSERT_TRUE(ref_proj.Init(50, true, 0.0, 0.0, &err));
  double e0 = 0.0;
  double n0 = 0.0;
  ASSERT_TRUE(ref_proj.ProjectWgs84ToLocal(39.9, 116.4, &e0, &n0));

  // All 3 sources operate in unified "enu" frame -> fused into single 3-DOF KF.
  local_odom::GlobalAlignmentConfig cfg;
  cfg.set_enabled(true);
  cfg.add_source_priority(local_odom::GLOBAL_ALIGNMENT_SCAN2MAP);
  cfg.add_source_priority(local_odom::GLOBAL_ALIGNMENT_RTK);
  cfg.add_source_priority(local_odom::GLOBAL_ALIGNMENT_SDMAP_MATCH);
  cfg.mutable_kalman()->set_enable_kalman_fusion(true);
  cfg.mutable_rtk()->set_enabled(true);
  cfg.mutable_rtk()->set_global_frame("enu");
  cfg.mutable_rtk()->set_origin_easting_m(e0);
  cfg.mutable_rtk()->set_origin_northing_m(n0);

  cfg.mutable_sdmap()->set_enabled(true);
  cfg.mutable_sdmap()->set_global_frame("enu");
  cfg.mutable_sdmap()->set_origin_easting_m(e0);
  cfg.mutable_sdmap()->set_origin_northing_m(n0);
  auto* seg = cfg.mutable_sdmap()->add_road_segments();
  seg->set_id(1);
  seg->set_x1(-100.0);
  seg->set_y1(0.0);
  seg->set_x2(200.0);
  seg->set_y2(0.0);

  GlobalAlignmentManager mgr;
  ASSERT_TRUE(mgr.Init(cfg, "odom_2d", "base_link", true, &err)) << err;

  // Feed 5 position-only GNSS observations moving East while vehicle drives
  // along odom_2d +X; single-antenna heading converges and SDMap tightens
  // lateral covariance.
  GlobalAlignmentEstimate last_est;
  for (int i = 0; i < 6; ++i) {
    apollo::drivers::gnss::GnssBestPose gnss;
    const double t_sec = 1.2 + 0.2 * i;
    gnss.set_measurement_time(t_sec);
    gnss.set_sol_status(apollo::drivers::gnss::SOL_COMPUTED);
    gnss.set_sol_type(apollo::drivers::gnss::NARROW_INT);
    gnss.set_datum_id(apollo::drivers::gnss::WGS84);
    gnss.set_latitude(39.9);
    // Vehicle moves ~1 m/step East along road y=0.
    gnss.set_longitude(116.4 +
                       (i * 1.0) / (111320.0 * std::cos(39.9 * kPi / 180.0)));
    gnss.set_latitude_std_dev(0.05F);
    gnss.set_longitude_std_dev(0.05F);
    gnss.set_num_sats_in_solution(16);
    last_est = mgr.ProcessGnss(gnss, buffer);
    ASSERT_TRUE(last_est.valid) << last_est.reason;
  }
  EXPECT_TRUE(last_est.has_posterior_cov);
  EXPECT_LT(last_est.posterior_cov(0, 0), 0.05);
  EXPECT_LT(last_est.posterior_cov(1, 1), 0.05);
  EXPECT_NEAR(last_est.global_from_odom2d.yaw, 0.0, 0.15);
}

TEST(GlobalAlignmentKalmanFilterTest,
     PositionOnlyGnssConvergesNonzeroYawFromDrivingMotion) {
  for (const double true_yaw : {0.6, 2.4}) {
    local_odom::KalmanFusionConfig kf_cfg;
    kf_cfg.set_enable_kalman_fusion(true);
    GlobalAlignmentKalmanFilter kf;
    std::string err;
    ASSERT_TRUE(kf.Init(kf_cfg, &err)) << err;

    const double true_tx = 50.0;
    const double true_ty = -30.0;
    const double c = std::cos(true_yaw);
    const double s = std::sin(true_yaw);

    GlobalAlignmentEstimate obs;
    obs.valid = true;
    obs.odom_session = "sess-pos";
    obs.odom_generation = 1;
    obs.global_frame = "enu";
    obs.source_type = local_odom::GLOBAL_ALIGNMENT_RTK;
    obs.has_yaw_observation = false;
    obs.observation_cov_xy = Eigen::Matrix2d::Identity() * (0.05 * 0.05);

    GlobalAlignmentEstimate fused;
    for (int i = 0; i < 15; ++i) {
      const double ox = 5.0 + 1.0 * i;
      obs.measurement_time_unix_ns = 1'000'000'000LL + i * 200'000'000LL;
      obs.odom_2d_anchor.x = ox;
      obs.odom_2d_anchor.y = 0.0;
      obs.odom_2d_anchor.heading = 0.0;
      obs.global_base_x = true_tx + c * ox;
      obs.global_base_y = true_ty + s * ox;
      ASSERT_TRUE(kf.Update(obs, false, &fused));
    }
    EXPECT_NEAR(fused.global_from_odom2d.yaw, true_yaw, 1e-3);
    EXPECT_NEAR(fused.global_from_odom2d.x, true_tx, 1e-2);
    EXPECT_NEAR(fused.global_from_odom2d.y, true_ty, 1e-2);
  }
}

TEST(GlobalAlignmentManagerTest, Scan2MapEndToEndPrioritizesOverRtk) {
  namespace fs = std::filesystem;
  const auto tmp_dir =
      fs::temp_directory_path() /
      ("scan2map_mgr_test_" +
       std::to_string(
           std::chrono::steady_clock::now().time_since_epoch().count()));
  ASSERT_TRUE(fs::create_directory(tmp_dir));

  auto map_cloud = std::make_shared<scan2map::map::PointCloud>();
  for (int a = 0; a <= 25; ++a) {
    for (int b = 0; b <= 20; ++b) {
      const float x = 0.2F * a - 2.5F;
      const float y = 0.2F * b - 2.0F;
      map_cloud->emplace_back(x, y, 0.0F);
      map_cloud->emplace_back(3.0F, x, y + 2.0F);
      map_cloud->emplace_back(x, 2.5F, y + 2.0F);
    }
  }
  const auto map_path = tmp_dir / "prior.pcd";
  ASSERT_EQ(pcl::io::savePCDFileBinary(map_path.string(), *map_cloud), 0);
  const std::string sha = scan2map::Sha256File(map_path.string());

  local_odom::SlidingWindowBufferOptions buf_opts;
  buf_opts.maximum_interpolation_gap_ns = 200'000'000ULL;
  local_odom::SlidingWindowOdomBuffer buffer(buf_opts);
  PopulateStraightOdom(&buffer, "sess-s2m", 20, 1.0);

  local_odom::OdomSample sample_at_15;
  {
    const auto q = buffer.QueryOdom3dPose(2'500'000'000LL, "sess-s2m", 1);
    ASSERT_EQ(q.status, local_odom::RELATIVE_POSE_OK);
    sample_at_15.measurement_time_unix_ns = 2'500'000'000LL;
    sample_at_15.source_sequence = 16;
    sample_at_15.producer_session = "sess-s2m";
    sample_at_15.generation = 1;
    sample_at_15.odom3d_from_base = q.odom3d_from_base;
    sample_at_15.odom_2d = q.odom_2d;
  }

  Eigen::Isometry3d true_map_from_odom3d = Eigen::Isometry3d::Identity();
  true_map_from_odom3d.translation() = Eigen::Vector3d(10.0, -5.0, 0.0);
  true_map_from_odom3d.linear() =
      Eigen::AngleAxisd(0.25, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Isometry3d seed_map_from_base =
      true_map_from_odom3d * sample_at_15.odom3d_from_base;
  const Eigen::Quaterniond seed_q(seed_map_from_base.linear());

  local_odom::GlobalAlignmentConfig cfg;
  cfg.set_enabled(true);
  cfg.add_source_priority(local_odom::GLOBAL_ALIGNMENT_SCAN2MAP);
  cfg.add_source_priority(local_odom::GLOBAL_ALIGNMENT_RTK);
  cfg.set_source_holdover_s(2.0);
  cfg.set_jump_translation_threshold_m(2.0);
  cfg.set_jump_yaw_threshold_rad(0.2);

  auto* s2m = cfg.mutable_scan2map();
  s2m->set_enabled(true);
  s2m->set_map_pcd(map_path.string());
  s2m->set_map_sha256(sha);
  s2m->set_map_id("test-garage");
  s2m->set_map_version("v1");
  s2m->set_global_frame("indoor_map");
  s2m->set_scan_voxel_size_m(0.1);
  s2m->set_normal_neighbors(8);
  s2m->set_minimum_correspondences(20);
  s2m->set_minimum_overlap(0.3);
  s2m->set_maximum_rmse_m(0.2);
  s2m->set_enable_small_gicp(false);
  s2m->set_seed_timestamp_ns(sample_at_15.measurement_time_unix_ns);
  s2m->set_seed_x(seed_map_from_base.translation().x());
  s2m->set_seed_y(seed_map_from_base.translation().y());
  s2m->set_seed_z(seed_map_from_base.translation().z());
  s2m->set_seed_qx(seed_q.x());
  s2m->set_seed_qy(seed_q.y());
  s2m->set_seed_qz(seed_q.z());
  s2m->set_seed_qw(seed_q.w());

  GlobalAlignmentManager mgr;
  std::string err;
  ASSERT_TRUE(mgr.Init(cfg, "odom_2d", "base_link", true, &err)) << err;

  auto scan = std::make_shared<scan2map::map::PointCloud>();
  const Eigen::Isometry3d base_from_map = seed_map_from_base.inverse();
  for (const auto& p : *map_cloud) {
    const Eigen::Vector3d pb = base_from_map * Eigen::Vector3d(p.x, p.y, p.z);
    scan->emplace_back(static_cast<float>(pb.x()), static_cast<float>(pb.y()),
                       static_cast<float>(pb.z()));
  }

  local_odom::Scan2MapDiagnostic diag;
  const auto est =
      mgr.ProcessScan(sample_at_15, scan, 1, "unix", buffer, &diag);
  std::error_code ec;
  fs::remove_all(tmp_dir, ec);

  ASSERT_TRUE(est.valid) << est.reason << " diag=" << diag.status();
  EXPECT_EQ(est.source_type, local_odom::GLOBAL_ALIGNMENT_SCAN2MAP);
  ASSERT_TRUE(est.global_from_odom3d.has_value());
  EXPECT_TRUE(diag.has_map_from_odom());

  // Latest ODOM sample is at i=19 -> x=1.9, y=0, heading=0.
  local_odom::OdomSample latest;
  ASSERT_TRUE(buffer.Latest(&latest));
  const Eigen::Vector3d expected_global =
      true_map_from_odom3d * latest.odom3d_from_base.translation();
  const Eigen::Vector2d back_to_odom = ApplySe2(
      est.odom2d_from_global, {expected_global.x(), expected_global.y()});
  EXPECT_NEAR(back_to_odom.x(), latest.odom_2d.x, 0.05);
  EXPECT_NEAR(back_to_odom.y(), latest.odom_2d.y, 0.05);
}

TEST(GlobalAlignmentKalmanFilterTest,
     LocalPivotNoRotationalJumpAtLargeOdomRadius) {
  local_odom::KalmanFusionConfig kf_cfg;
  kf_cfg.set_enable_kalman_fusion(true);

  GlobalAlignmentKalmanFilter kf;
  std::string err;
  ASSERT_TRUE(kf.Init(kf_cfg, &err)) << err;

  const double true_tx = 10.0;
  const double true_ty = -20.0;
  const double true_psi = 0.40;
  const double c = std::cos(true_psi);
  const double s = std::sin(true_psi);

  GlobalAlignmentEstimate obs;
  obs.valid = true;
  obs.odom_session = "sess-20km";
  obs.odom_generation = 1;
  obs.global_frame = "enu";
  obs.source_type = local_odom::GLOBAL_ALIGNMENT_RTK;
  obs.has_yaw_observation = true;
  obs.observation_cov_xy = Eigen::Matrix2d::Identity() * (0.05 * 0.05);
  obs.observation_yaw_var_rad2 = 0.01 * 0.01;

  GlobalAlignmentEstimate fused;
  // Drive around ||p_o|| = 20,000 m with small 0.5 m steps and yaw updates.
  for (int i = 0; i < 10; ++i) {
    const double ox = 20000.0 + 0.5 * i;
    const double oy = 1500.0 + 0.1 * i;
    const double oheading = 0.02 * i;
    obs.measurement_time_unix_ns = 10'000'000'000LL + i * 100'000'000LL;
    obs.odom_2d_anchor.x = ox;
    obs.odom_2d_anchor.y = oy;
    obs.odom_2d_anchor.heading = oheading;
    obs.global_base_x = true_tx + c * ox - s * oy;
    obs.global_base_y = true_ty + s * ox + c * oy;
    obs.global_base_yaw = NormalizeYaw(true_psi + oheading);
    ASSERT_TRUE(kf.Update(obs, false, &fused));
    EXPECT_FALSE(fused.jumped);
    EXPECT_FALSE(fused.outlier_rejected);
    EXPECT_NEAR(kf.pivot_state_xy_yaw()(0), obs.global_base_x, 1e-3);
    EXPECT_NEAR(kf.pivot_state_xy_yaw()(1), obs.global_base_y, 1e-3);
    EXPECT_LT(kf.covariance()(0, 0), 0.01);
    EXPECT_LT(kf.covariance()(1, 1), 0.01);
  }
}

TEST(GlobalAlignmentKalmanFilterTest,
     DelayedObservationRewindsPivotWithoutCorruptingLatestState) {
  local_odom::KalmanFusionConfig kf_cfg;
  kf_cfg.set_enable_kalman_fusion(true);

  GlobalAlignmentKalmanFilter kf;
  std::string err;
  ASSERT_TRUE(kf.Init(kf_cfg, &err)) << err;

  GlobalAlignmentEstimate obs;
  obs.valid = true;
  obs.odom_session = "sess-delay";
  obs.odom_generation = 1;
  obs.global_frame = "enu";
  obs.source_type = local_odom::GLOBAL_ALIGNMENT_RTK;
  obs.has_yaw_observation = true;
  obs.observation_cov_xy = Eigen::Matrix2d::Identity() * (0.2 * 0.2);
  obs.observation_yaw_var_rad2 = 0.05 * 0.05;

  GlobalAlignmentEstimate fused;
  // Initialize at t=9.0s (ox=0), advance to t=10.0s (ox=5).
  obs.measurement_time_unix_ns = 9'000'000'000LL;
  obs.odom_2d_anchor = {0.0, 0.0, 0.0};
  obs.global_base_x = 100.0;
  obs.global_base_y = 50.0;
  obs.global_base_yaw = 0.0;
  ASSERT_TRUE(kf.Update(obs, false, &fused));

  obs.measurement_time_unix_ns = 10'000'000'000LL;
  obs.odom_2d_anchor = {5.0, 0.0, 0.0};
  obs.global_base_x = 105.0;
  obs.global_base_y = 50.0;
  ASSERT_TRUE(kf.Update(obs, false, &fused));
  const double dist_before = kf.dist_since_last_accept_m();

  // Delayed higher-precision Scan2Map observation at t=9.8s (ox=4.0).
  obs.source_type = local_odom::GLOBAL_ALIGNMENT_SCAN2MAP;
  obs.measurement_time_unix_ns = 9'800'000'000LL;
  obs.odom_2d_anchor = {4.0, 0.0, 0.0};
  obs.global_base_x = 104.05;
  obs.global_base_y = 50.02;
  obs.observation_cov_xy = Eigen::Matrix2d::Identity() * (0.03 * 0.03);
  obs.observation_yaw_var_rad2 = 0.005 * 0.005;
  ASSERT_TRUE(kf.Update(obs, false, &fused));
  EXPECT_FALSE(fused.outlier_rejected);
  // Latest pivot at t=10.0s (ox=5.0) must be preserved after rewind+restore!
  EXPECT_NEAR(kf.pivot_state_xy_yaw()(0), 105.05, 0.02);
  EXPECT_EQ(kf.dist_since_last_accept_m(), dist_before);
}

TEST(GlobalAlignmentKalmanFilterTest, CoastingAndStationaryGuardTransitions) {
  local_odom::KalmanFusionConfig kf_cfg;
  kf_cfg.set_enable_kalman_fusion(true);
  kf_cfg.set_max_coasting_distance_m(100.0);

  GlobalAlignmentKalmanFilter kf;
  std::string err;
  ASSERT_TRUE(kf.Init(kf_cfg, &err)) << err;

  GlobalAlignmentEstimate obs;
  obs.valid = true;
  obs.odom_session = "sess-coast";
  obs.odom_generation = 1;
  obs.global_frame = "enu";
  obs.source_type = local_odom::GLOBAL_ALIGNMENT_RTK;
  obs.has_yaw_observation = true;
  obs.observation_cov_xy = Eigen::Matrix2d::Identity() * (0.1 * 0.1);
  obs.observation_yaw_var_rad2 = 0.01 * 0.01;
  obs.measurement_time_unix_ns = 1'000'000'000LL;
  obs.odom_2d_anchor = {0.0, 0.0, 0.0};
  obs.global_base_x = 10.0;
  obs.global_base_y = 20.0;
  obs.global_base_yaw = 0.0;

  GlobalAlignmentEstimate fused;
  ASSERT_TRUE(kf.Update(obs, false, &fused));
  EXPECT_EQ(kf.health_state(), GlobalAlignmentHealth::TRACKING);

  // Stationary position-only GNSS while TRACKING should hold covariance.
  const double cov_before = kf.covariance()(0, 0);
  obs.has_yaw_observation = false;
  obs.stationary = true;
  obs.measurement_time_unix_ns = 1'200'000'000LL;
  ASSERT_TRUE(kf.Update(obs, false, &fused));
  EXPECT_EQ(fused.reason, "kalman_stationary_held");
  EXPECT_DOUBLE_EQ(kf.covariance()(0, 0), cov_before);

  // Coasting across 50 m -> COASTING; across 150 m -> LOST.
  local_odom::OdomSample sample;
  sample.producer_session = "sess-coast";
  sample.generation = 1;
  sample.measurement_time_unix_ns = 3'000'000'000LL;
  sample.odom_2d = {50.0, 0.0, 0.0};
  ASSERT_TRUE(kf.PredictEstimate(sample, &fused));
  EXPECT_EQ(kf.health_state(), GlobalAlignmentHealth::COASTING);

  sample.measurement_time_unix_ns = 6'000'000'000LL;
  sample.odom_2d = {150.0, 0.0, 0.0};
  ASSERT_TRUE(kf.PredictEstimate(sample, &fused));
  EXPECT_EQ(kf.health_state(), GlobalAlignmentHealth::LOST);
}

TEST(RtkAlignmentSourceTest,
     UmeyamaSvdConvergesLargeNonzeroYawAndValidatesBaseline) {
  local_odom::SlidingWindowBufferOptions buf_opts;
  buf_opts.maximum_interpolation_gap_ns = 200'000'000ULL;
  local_odom::SlidingWindowOdomBuffer buffer(buf_opts);
  PopulateStraightOdom(&buffer, "sess-svd", 60, 2.0);

  UtmProjector ref_proj;
  std::string err;
  ASSERT_TRUE(ref_proj.Init(50, true, 0.0, 0.0, &err));
  double e0 = 0.0;
  double n0 = 0.0;
  ASSERT_TRUE(ref_proj.ProjectWgs84ToLocal(39.9, 116.4, &e0, &n0));

  for (const double true_yaw : {0.6, 2.4, 3.0}) {
    local_odom::RtkAlignmentConfig cfg;
    cfg.set_enabled(true);
    cfg.set_utm_zone(50);
    cfg.set_northern_hemisphere(true);
    cfg.set_origin_easting_m(e0);
    cfg.set_origin_northing_m(n0);
    cfg.set_use_dual_antenna_heading(false);
    cfg.set_expected_baseline_length_m(1.5);
    cfg.set_baseline_length_tolerance_m(0.2);

    RtkAlignmentSource rtk;
    ASSERT_TRUE(rtk.Init(cfg, "odom_2d", true, &err)) << err;

    const double c = std::cos(true_yaw);
    const double s = std::sin(true_yaw);
    const double m_per_deg_lat = 111132.0;
    const double m_per_deg_lon = 111320.0 * std::cos(39.9 * kPi / 180.0);

    GlobalAlignmentEstimate last_est;
    for (int i = 0; i < 20; ++i) {
      const double t = 1.0 + 0.1 * i;
      const double ox = 2.0 * (0.1 * i);
      const double gx = c * ox;
      const double gy = s * ox;
      apollo::drivers::gnss::GnssBestPose gnss;
      gnss.set_measurement_time(t);
      gnss.set_sol_status(apollo::drivers::gnss::SOL_COMPUTED);
      gnss.set_sol_type(apollo::drivers::gnss::NARROW_INT);
      gnss.set_datum_id(apollo::drivers::gnss::WGS84);
      gnss.set_latitude(39.9 + gy / m_per_deg_lat);
      gnss.set_longitude(116.4 + gx / m_per_deg_lon);
      gnss.set_latitude_std_dev(0.03F);
      gnss.set_longitude_std_dev(0.03F);
      gnss.set_num_sats_in_solution(16);
      last_est = rtk.UpdateGnss(gnss, buffer);
      ASSERT_TRUE(last_est.valid) << last_est.reason;
      if (ox < 2.5) {
        EXPECT_FALSE(last_est.has_yaw_observation);
      }
    }
    EXPECT_FALSE(last_est.has_yaw_observation);
    EXPECT_EQ(last_est.reason, "rtk_cached_alignment");
    EXPECT_NEAR(NormalizeYaw(last_est.global_from_odom2d.yaw - true_yaw), 0.0,
                0.05);
  }

  // Dual-antenna baseline length out of tolerance must be rejected.
  local_odom::RtkAlignmentConfig bcfg;
  bcfg.set_enabled(true);
  bcfg.set_expected_baseline_length_m(1.5);
  bcfg.set_baseline_length_tolerance_m(0.1);
  RtkAlignmentSource rtk_bl;
  ASSERT_TRUE(rtk_bl.Init(bcfg, "odom_2d", true, &err)) << err;
  apollo::drivers::gnss::Heading bad_hd;
  bad_hd.set_measurement_time(1.5);
  bad_hd.set_solution_status(apollo::drivers::gnss::SOL_COMPUTED);
  bad_hd.set_position_type(apollo::drivers::gnss::NARROW_INT);
  bad_hd.set_heading(90.0F);
  bad_hd.set_heading_std_dev(0.2F);
  EXPECT_FALSE(rtk_bl.UpdateHeading(bad_hd));
  EXPECT_FALSE(rtk_bl.latest_health().usable_heading());
  bad_hd.set_measurement_time(1.6);
  bad_hd.set_baseline_length(2.4F);  // 0.9 m error > 0.1 m tolerance
  EXPECT_FALSE(rtk_bl.UpdateHeading(bad_hd));
  EXPECT_FALSE(rtk_bl.latest_health().usable_heading());
  bad_hd.set_measurement_time(1.7);
  bad_hd.set_baseline_length(1.5F);
  EXPECT_TRUE(rtk_bl.UpdateHeading(bad_hd));
  bad_hd.set_measurement_time(1.8);
  bad_hd.clear_baseline_length();
  EXPECT_FALSE(rtk_bl.UpdateHeading(bad_hd));
  EXPECT_FALSE(rtk_bl.latest_health().usable_heading());
}

TEST(SdMapAlignmentSourceTest,
     TrajectoryShapeMatchingResolvesIntersectionAndRejectsFork) {
  local_odom::SlidingWindowBufferOptions buf_opts;
  buf_opts.history_duration_ns = 20'000'000'000LL;
  buf_opts.maximum_interpolation_gap_ns = 200'000'000ULL;
  local_odom::SlidingWindowOdomBuffer buffer(buf_opts);
  // Drive 45 m straight North (+Y in odom_2d, heading = pi/2).
  for (int i = 0; i < 46; ++i) {
    local_odom::OdomSample s;
    s.measurement_time_unix_ns = 1'000'000'000LL + i * 200'000'000LL;
    s.source_sequence = static_cast<uint64_t>(i + 1);
    s.producer_session = "sess-shape";
    s.generation = 1;
    s.odom_2d.x = 0.0;
    s.odom_2d.y = static_cast<double>(i);
    s.odom_2d.heading = kPi / 2.0;
    s.odom3d_from_base.translation() = Eigen::Vector3d(0.0, s.odom_2d.y, 0.0);
    s.health = local_odom::ODOM_HEALTHY;
    std::string err;
    ASSERT_TRUE(buffer.AddSample(s, &err)) << err;
  }

  local_odom::SdMapMatchConfig cfg;
  cfg.set_enabled(true);
  cfg.set_trajectory_window_m(40.0);
  cfg.set_search_radius_m(100.0);
  cfg.set_ambiguity_margin_m(3.0);
  cfg.set_max_corridor_offset_m(25.0);
  // Road 1: North-South matching trajectory (x=2m, y=-10..60m).
  auto* ns_road = cfg.add_road_segments();
  ns_road->set_id(1);
  ns_road->set_x1(2.0);
  ns_road->set_y1(-10.0);
  ns_road->set_x2(2.0);
  ns_road->set_y2(60.0);
  // Road 2: Intersecting East-West cross-street passing right through (0,45).
  auto* ew_road = cfg.add_road_segments();
  ew_road->set_id(2);
  ew_road->set_x1(-50.0);
  ew_road->set_y1(45.0);
  ew_road->set_x2(50.0);
  ew_road->set_y2(45.0);

  SdMapAlignmentSource sdmap;
  std::string err;
  ASSERT_TRUE(sdmap.Init(cfg, "odom_2d", true, &err)) << err;

  GlobalAlignmentEstimate kf_prior;
  kf_prior.valid = true;
  kf_prior.yaw_initialized = true;
  kf_prior.odom_session = "sess-shape";
  kf_prior.odom_generation = 1;
  kf_prior.global_from_odom2d = {0.0, 0.0, 0.0};

  bool corridor_ok = false;
  const auto est =
      sdmap.Update(10'000'000'000LL, buffer, &kf_prior, nullptr, &corridor_ok);
  ASSERT_TRUE(est.valid) << est.reason;
  EXPECT_TRUE(corridor_ok);
  EXPECT_EQ(est.source_detail, "segment_id=1");

  // Add an ambiguous parallel/fork branch within ambiguity_margin_m ->
  // rejected.
  sdmap.SetRoadSegments(
      {{1, 2.0, -10.0, 2.0, 60.0, true}, {3, -2.5, -10.0, -2.5, 60.0, true}});
  const auto ambig =
      sdmap.Update(10'000'000'000LL, buffer, &kf_prior, nullptr, &corridor_ok);
  EXPECT_FALSE(ambig.valid);
  EXPECT_EQ(ambig.reason, "sdmap_ambiguous_fork");
  EXPECT_TRUE(corridor_ok);

  // Far off-corridor -> flags corridor_consistent = false.
  kf_prior.global_from_odom2d = {60.0, 0.0, 0.0};
  const auto off =
      sdmap.Update(10'000'000'000LL, buffer, &kf_prior, nullptr, &corridor_ok);
  EXPECT_FALSE(off.valid);
  EXPECT_FALSE(corridor_ok);
}

TEST(GlobalAlignmentManagerTest,
     SdMapSuppressedDuringRtkFixedOnlyMonitorsCorridor) {
  local_odom::SlidingWindowBufferOptions buf_opts;
  buf_opts.maximum_interpolation_gap_ns = 200'000'000ULL;
  local_odom::SlidingWindowOdomBuffer buffer(buf_opts);
  PopulateStraightOdom(&buffer, "sess-sup", 30, 5.0);

  UtmProjector ref_proj;
  std::string err;
  ASSERT_TRUE(ref_proj.Init(50, true, 0.0, 0.0, &err));
  double e0 = 0.0;
  double n0 = 0.0;
  ASSERT_TRUE(ref_proj.ProjectWgs84ToLocal(39.9, 116.4, &e0, &n0));

  local_odom::GlobalAlignmentConfig cfg;
  cfg.set_enabled(true);
  cfg.add_source_priority(local_odom::GLOBAL_ALIGNMENT_RTK);
  cfg.add_source_priority(local_odom::GLOBAL_ALIGNMENT_SDMAP_MATCH);
  cfg.mutable_kalman()->set_enable_kalman_fusion(true);
  cfg.mutable_rtk()->set_enabled(true);
  cfg.mutable_rtk()->set_global_frame("enu");
  cfg.mutable_rtk()->set_origin_easting_m(e0);
  cfg.mutable_rtk()->set_origin_northing_m(n0);
  cfg.mutable_sdmap()->set_enabled(true);
  cfg.mutable_sdmap()->set_global_frame("enu");
  cfg.mutable_sdmap()->set_origin_easting_m(e0);
  cfg.mutable_sdmap()->set_origin_northing_m(n0);
  cfg.mutable_sdmap()->set_suppress_when_rtk_fixed(true);
  // Road centerline intentionally offset +6m north of RTK path.
  auto* seg = cfg.mutable_sdmap()->add_road_segments();
  seg->set_id(7);
  seg->set_x1(-50.0);
  seg->set_y1(6.0);
  seg->set_x2(200.0);
  seg->set_y2(6.0);

  GlobalAlignmentManager mgr;
  ASSERT_TRUE(mgr.Init(cfg, "odom_2d", "base_link", true, &err)) << err;

  GlobalAlignmentEstimate last;
  for (int i = 0; i < 8; ++i) {
    apollo::drivers::gnss::GnssBestPose gnss;
    gnss.set_measurement_time(1.0 + 0.2 * i);
    gnss.set_sol_status(apollo::drivers::gnss::SOL_COMPUTED);
    gnss.set_sol_type(apollo::drivers::gnss::NARROW_INT);
    gnss.set_datum_id(apollo::drivers::gnss::WGS84);
    gnss.set_latitude(39.9);
    gnss.set_longitude(116.4 +
                       (i * 1.0) / (111320.0 * std::cos(39.9 * kPi / 180.0)));
    gnss.set_latitude_std_dev(0.03F);
    gnss.set_longitude_std_dev(0.03F);
    gnss.set_num_sats_in_solution(18);
    last = mgr.ProcessGnss(gnss, buffer);
    ASSERT_TRUE(last.valid) << last.reason;
  }
  // RTK FIXED must hold y=0 without being pulled toward SDMap y=6m.
  EXPECT_NEAR(last.global_from_odom2d.y, 0.0, 0.05);
  EXPECT_TRUE(mgr.GetHealth(2'500'000'000LL).sdmap_corridor_consistent());
  EXPECT_EQ(mgr.GetGnssHealth().fix_type(), GnssHealth::FIXED);
  EXPECT_TRUE(mgr.GetGnssHealth().usable_position());
}

}  // namespace
}  // namespace apollo::localization::global_alignment
