// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#include "modules/localization/odom/fast_lio2/fast_lio2_wheel_estimator.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include "gtest/gtest.h"

#include "modules/localization/odom/fast_lio2/chassis_wheel_adapter.h"

namespace apollo::localization::fast_lio2 {
namespace {

FastLio2EstimatorConfig TestConfig() {
  FastLio2EstimatorConfig cfg;
  cfg.imu_init_samples = 10;
  cfg.filter_size_surf_m = 0.2;
  cfg.filter_size_map_m = 0.2;
  cfg.det_range_m = 30.0;
  cfg.zupt_required_samples = 10;
  cfg.zupt_dwell_s = 0.08;
  cfg.imu_from_base.translation() = Eigen::Vector3d(-1.5, 0.0, -0.5);
  cfg.lidar_degeneracy_min_features = 10;
  cfg.lidar_degeneracy_eigenvalue_threshold = 5.0;
  return cfg;
}

FastLioPointCloudFrame RoomScan(int64_t start_ns, uint64_t seq) {
  auto cloud = std::make_shared<PointCloudXYZI>();
  for (int u = -6; u <= 6; ++u) {
    for (int v = -5; v <= 5; ++v) {
      for (int plane = 0; plane < 3; ++plane) {
        PointType pt{};
        pt.x = plane == 0 ? 4.0F : u * 0.4F;
        pt.y = plane == 1 ? 3.5F : (plane == 0 ? u : v) * 0.4F;
        pt.z = plane == 2 ? -1.0F : v * 0.3F;
        pt.intensity = 1.0F;
        cloud->push_back(pt);
      }
    }
  }
  const int64_t span_ns = 90'000'000;
  for (std::size_t i = 0; i < cloud->size(); ++i) {
    cloud->points[i].curvature = static_cast<float>(
        90.0 * static_cast<double>(i) / static_cast<double>(cloud->size() - 1));
  }
  FastLioPointCloudFrame frame;
  frame.scan_start_unix_ns = start_ns;
  frame.scan_end_unix_ns = start_ns + span_ns;
  frame.sequence = seq;
  frame.points = cloud;
  return frame;
}

TEST(ChassisWheelAdapterTest, DecodesSignedSpeedSlipAndStandstill) {
  WheelAdapterConfig cfg;
  apollo::canbus::Chassis chassis;
  chassis.mutable_header()->set_timestamp_sec(100.0);
  chassis.set_gear_location(apollo::canbus::Chassis::GEAR_REVERSE);
  auto* ws = chassis.mutable_wheel_speed();
  ws->set_is_wheel_spd_rl_valid(true);
  ws->set_wheel_spd_rl(2.0);
  ws->set_wheel_direction_rl(apollo::canbus::WheelSpeed::BACKWARD);
  ws->set_is_wheel_spd_rr_valid(true);
  ws->set_wheel_spd_rr(2.2);
  ws->set_wheel_direction_rr(apollo::canbus::WheelSpeed::BACKWARD);

  WheelSample sample;
  std::string error;
  ASSERT_TRUE(DecodeChassisWheelSample(chassis, cfg, 0, 1, &sample, &error))
      << error;
  EXPECT_NEAR(sample.speed_mps, -2.1, 1e-9);
  EXPECT_FALSE(sample.all_four_wheels_zero);

  // Slip mismatch > 0.4 m/s must be rejected.
  ws->set_wheel_spd_rr(3.5);
  EXPECT_FALSE(DecodeChassisWheelSample(chassis, cfg, 0, 2, &sample, &error));

  // Standstill + brake triggers ZUPT-eligible wheel flags.
  ws->set_wheel_spd_rl(0.0);
  ws->set_wheel_spd_rr(0.0);
  ws->set_wheel_direction_rl(apollo::canbus::WheelSpeed::STANDSTILL);
  ws->set_wheel_direction_rr(apollo::canbus::WheelSpeed::STANDSTILL);
  chassis.set_parking_brake(true);
  ASSERT_TRUE(DecodeChassisWheelSample(chassis, cfg, 0, 3, &sample, &error))
      << error;
  EXPECT_TRUE(sample.all_four_wheels_zero);
  EXPECT_TRUE(sample.brake_engaged);
}

TEST(FastLio2WheelEstimatorTest, ForwardPropagatesAtImuRateAndLocksZupt) {
  FastLio2WheelEstimator est;
  std::string error;
  ASSERT_TRUE(est.Init(TestConfig(), &error)) << error;

  const int64_t t0 = 1'000'000'000'000LL;
  const Eigen::Vector3d gyro_bias(0.01, -0.005, 0.003);
  L1OdomEstimate out;
  for (int i = 1; i <= 30; ++i) {
    const int64_t t_ns = t0 + i * 10'000'000LL;
    WheelSample w;
    w.measurement_time_unix_ns = t_ns;
    w.sequence = static_cast<uint64_t>(i);
    w.speed_mps = 0.0;
    w.variance = 0.01;
    w.all_four_wheels_zero = true;
    w.brake_engaged = true;
    w.valid = true;
    ASSERT_TRUE(est.AddWheel(w, &error)) << error;

    FastLioImuSample imu;
    imu.measurement_time_unix_ns = t_ns;
    imu.sequence = static_cast<uint64_t>(i);
    imu.angular_velocity = gyro_bias;
    imu.linear_acceleration = Eigen::Vector3d(0.0, 0.0, 9.81);
    ASSERT_TRUE(est.AddImu(imu, &out, &error)) << error;
  }

  ASSERT_TRUE(est.initialized());
  EXPECT_TRUE(out.initialized);
  EXPECT_TRUE(out.is_imu_predicted);
  EXPECT_TRUE(out.zupt_locked);
  EXPECT_LT(out.velocity_odom3d_imu.norm(), 0.02);
  EXPECT_LT(out.odom3d_from_imu.translation().norm(), 0.02);
}

TEST(FastLio2WheelEstimatorTest, WheelFusionAndDegeneracyNhcFallbackWork) {
  FastLio2WheelEstimator est;
  std::string error;
  ASSERT_TRUE(est.Init(TestConfig(), &error)) << error;

  const int64_t t0 = 2'000'000'000'000LL;
  L1OdomEstimate out;
  // Initialize stationary for 200ms.
  for (int i = 1; i <= 20; ++i) {
    const int64_t t_ns = t0 + i * 10'000'000LL;
    FastLioImuSample imu;
    imu.measurement_time_unix_ns = t_ns;
    imu.sequence = static_cast<uint64_t>(i);
    imu.linear_acceleration = Eigen::Vector3d(0.0, 0.0, 9.81);
    ASSERT_TRUE(est.AddImu(imu, &out, &error)) << error;
  }
  ASSERT_TRUE(est.initialized());

  // Seed initial map scan.
  ASSERT_TRUE(est.AddPointCloud(RoomScan(t0 + 100'000'000LL, 1), &error));
  ASSERT_TRUE(est.ProcessPendingScan(&out, &error));
  ASSERT_NE(out.deskewed_scan_base, nullptr);
  EXPECT_GT(out.deskewed_scan_base->size(), 20U);
  EXPECT_EQ(out.scan_sequence, 1U);

  // Accelerate smoothly to 5 m/s over 2.0 s (a = 2.5 m/s^2) while IMU carries
  // a +0.5 m/s^2 unmodeled bias, then cruise at 5 m/s with zero LiDAR scans.
  for (int i = 21; i <= 250; ++i) {
    const int64_t t_ns = t0 + i * 10'000'000LL;
    const double t_move = static_cast<double>(i - 20) * 0.01;
    const double true_a = t_move <= 2.0 ? 2.5 : 0.0;
    const double true_v = std::min(5.0, 2.5 * t_move);

    WheelSample w;
    w.measurement_time_unix_ns = t_ns;
    w.sequence = static_cast<uint64_t>(i);
    w.speed_mps = true_v;
    w.variance = 0.01;
    w.all_four_wheels_zero = false;
    w.brake_engaged = false;
    w.valid = true;
    ASSERT_TRUE(est.AddWheel(w, &error)) << error;

    FastLioImuSample imu;
    imu.measurement_time_unix_ns = t_ns;
    imu.sequence = static_cast<uint64_t>(i);
    imu.linear_acceleration = Eigen::Vector3d(true_a + 0.5, 0.0, 9.81);
    ASSERT_TRUE(est.AddImu(imu, &out, &error)) << error;
  }

  // Feed an unmatched scan -> triggers degeneracy & activates NHC fallback.
  auto bad_scan = RoomScan(t0 + 2'400'000'000LL, 2);
  for (auto& pt : bad_scan.points->points) {
    pt.x += 500.0F;
  }
  ASSERT_TRUE(est.AddPointCloud(bad_scan, &error));
  L1OdomEstimate refreshed;
  EXPECT_TRUE(est.ProcessPendingScan(&refreshed, &error));
  EXPECT_TRUE(est.lidar_degraded());
  EXPECT_TRUE(refreshed.nhc_active);
  // Wheel + NHC holds longitudinal velocity near 5.0 m/s despite 0.5 m/s^2
  // bias.
  EXPECT_NEAR(refreshed.velocity_odom3d_imu.x(), 5.0, 0.35);
  EXPECT_NEAR(refreshed.velocity_odom3d_imu.y(), 0.0, 0.2);

  // Inject a sudden 50 m/s wheel spike during normal mode -> must be gated out.
  WheelSample spike;
  spike.measurement_time_unix_ns = t0 + 2'510'000'000LL;
  spike.sequence = 999;
  spike.speed_mps = 50.0;
  spike.variance = 0.01;
  spike.valid = true;
  ASSERT_TRUE(est.AddWheel(spike, &error));
  FastLioImuSample next_imu;
  next_imu.measurement_time_unix_ns = t0 + 2'510'000'000LL;
  next_imu.sequence = 251;
  next_imu.linear_acceleration = Eigen::Vector3d(0.5, 0.0, 9.81);
  ASSERT_TRUE(est.AddImu(next_imu, &out, &error));
  EXPECT_LT(out.velocity_odom3d_imu.x(), 10.0);
}

TEST(ChassisWheelAdapterTest, CompensatesCanDelayAndFlagsAmbiguousDirection) {
  WheelAdapterConfig cfg;
  cfg.can_delay_s = 0.030;
  apollo::canbus::Chassis chassis;
  chassis.mutable_header()->set_timestamp_sec(100.0);
  chassis.set_speed_mps(3.5F);  // GEAR_NONE + scalar speed_mps

  WheelSample sample;
  std::string error;
  ASSERT_TRUE(DecodeChassisWheelSample(chassis, cfg, 0, 1, &sample, &error))
      << error;
  EXPECT_EQ(sample.measurement_time_unix_ns, 99'970'000'000LL);
  EXPECT_TRUE(sample.direction_ambiguous);
  EXPECT_DOUBLE_EQ(sample.speed_mps, 3.5);
}

TEST(FastLio2WheelEstimatorTest,
     ZuptFreezesIkdTreeThroughMovingTrafficAndUnlocksInstantly) {
  FastLio2WheelEstimator est;
  std::string error;
  ASSERT_TRUE(est.Init(TestConfig(), &error)) << error;

  const int64_t t0 = 3'000'000'000'000LL;
  L1OdomEstimate out;
  // Stationary init + enter ZUPT.
  for (int i = 1; i <= 25; ++i) {
    const int64_t t_ns = t0 + i * 10'000'000LL;
    WheelSample w;
    w.measurement_time_unix_ns = t_ns;
    w.sequence = static_cast<uint64_t>(i);
    w.speed_mps = 0.0;
    w.all_four_wheels_zero = true;
    w.brake_engaged = true;
    w.valid = true;
    ASSERT_TRUE(est.AddWheel(w, &error));

    FastLioImuSample imu;
    imu.measurement_time_unix_ns = t_ns;
    imu.sequence = static_cast<uint64_t>(i);
    imu.linear_acceleration = Eigen::Vector3d(0.0, 0.0, 9.81);
    ASSERT_TRUE(est.AddImu(imu, &out, &error));
  }
  ASSERT_TRUE(est.zupt_locked());

  // Seed initial static room scan, then feed a moving wall scan while stopped.
  ASSERT_TRUE(est.AddPointCloud(RoomScan(t0 + 50'000'000LL, 1), &error));
  ASSERT_TRUE(est.ProcessPendingScan(&out, &error));
  const std::size_t initial_map_pts = est.map_point_count();

  auto passing_truck = RoomScan(t0 + 150'000'000LL, 2);
  for (auto& pt : passing_truck.points->points) {
    pt.x += 12.0F;
    pt.y += 2.0F;
  }
  ASSERT_TRUE(est.AddPointCloud(passing_truck, &error));
  ASSERT_TRUE(est.ProcessPendingScan(&out, &error));
  EXPECT_TRUE(out.ikdtree_frozen);
  EXPECT_EQ(out.motion_state, OdomHealth::ZUPT_LOCKED);
  EXPECT_EQ(est.map_point_count(), initial_map_pts);
  EXPECT_LT(out.odom3d_from_imu.translation().norm(), 0.01);

  // Instant unlock on the very first wheel sample moving forward.
  WheelSample move;
  move.measurement_time_unix_ns = t0 + 260'000'000LL;
  move.sequence = 26;
  move.speed_mps = 0.4;
  move.all_four_wheels_zero = false;
  move.brake_engaged = false;
  move.valid = true;
  ASSERT_TRUE(est.AddWheel(move, &error));

  FastLioImuSample move_imu;
  move_imu.measurement_time_unix_ns = t0 + 260'000'000LL;
  move_imu.sequence = 26;
  move_imu.linear_acceleration = Eigen::Vector3d(0.5, 0.0, 9.81);
  ASSERT_TRUE(est.AddImu(move_imu, &out, &error));
  EXPECT_FALSE(est.zupt_locked());
  EXPECT_FALSE(out.zupt_locked);
}

TEST(FastLio2WheelEstimatorTest, ShadowDrTracksMotionAndDetectsScanTimeout) {
  auto cfg = TestConfig();
  cfg.scan_process_timeout_ms = 0.001;  // Force timeout fallback in test.
  FastLio2WheelEstimator est;
  std::string error;
  ASSERT_TRUE(est.Init(cfg, &error)) << error;

  const int64_t t0 = 4'000'000'000'000LL;
  L1OdomEstimate out;
  for (int i = 1; i <= 15; ++i) {
    const int64_t t_ns = t0 + i * 10'000'000LL;
    FastLioImuSample imu;
    imu.measurement_time_unix_ns = t_ns;
    imu.sequence = static_cast<uint64_t>(i);
    imu.linear_acceleration = Eigen::Vector3d(0.0, 0.0, 9.81);
    ASSERT_TRUE(est.AddImu(imu, &out, &error));
  }
  ASSERT_TRUE(est.AddPointCloud(RoomScan(t0 + 50'000'000LL, 1), &error));
  ASSERT_TRUE(est.ProcessPendingScan(&out, &error));

  for (int i = 16; i <= 90; ++i) {
    const int64_t t_ns = t0 + i * 10'000'000LL;
    WheelSample w;
    w.measurement_time_unix_ns = t_ns;
    w.sequence = static_cast<uint64_t>(i);
    w.speed_mps = 3.0;
    w.valid = true;
    ASSERT_TRUE(est.AddWheel(w, &error));

    FastLioImuSample imu;
    imu.measurement_time_unix_ns = t_ns;
    imu.sequence = static_cast<uint64_t>(i);
    imu.linear_acceleration = Eigen::Vector3d(0.0, 0.0, 9.81);
    ASSERT_TRUE(est.AddImu(imu, &out, &error));
  }

  // Feed a scan that exceeds the 0.001ms budget -> Shadow DR fallback
  // activates.
  ASSERT_TRUE(est.AddPointCloud(RoomScan(t0 + 800'000'000LL, 2), &error));
  ASSERT_TRUE(est.ProcessPendingScan(&out, &error));
  EXPECT_TRUE(est.shadow_dr_active());
  EXPECT_EQ(out.health_level, OdomHealth::DEGRADED);
  EXPECT_NE(out.health_reason_mask & OdomHealth::SHADOW_DR_FALLBACK, 0U);
  EXPECT_NEAR(out.odom3d_from_imu.translation().x(), 2.25, 0.35);
}

}  // namespace
}  // namespace apollo::localization::fast_lio2
