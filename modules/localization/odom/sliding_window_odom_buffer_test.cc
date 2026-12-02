// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#include "modules/localization/odom/sliding_window_odom_buffer.h"

#include <cmath>
#include <string>

#include "gtest/gtest.h"

#include "modules/common/configs/config_gflags.h"
#include "modules/common/vehicle_state/vehicle_state_provider.h"
#include "modules/localization/odom/local_map_planning_adapter.h"
#include "modules/localization/odom/odom_client.h"

namespace apollo::localization::local_odom {
namespace {

constexpr double kPi = 3.14159265358979323846;

struct MockSceneSource {
  std::string frame_id;
  std::string clock_id;
  std::string session;
  uint64_t generation = 0;
  uint64_t sequence = 0;
  double measurement_time = 0.0;
  double publication_time = 0.0;
  double valid_until = 0.0;
  enum class Health { UNKNOWN, HEALTHY, INVALID } health = Health::UNKNOWN;
};

struct MockRelativePose {
  double time = 0.0;
  double x = 0.0;
  double y = 0.0;
  double heading = 0.0;
  double position_error = 0.0;
};

struct MockSourceStamp {
  std::string frame_id;
  std::string clock_id;
  struct Epoch {
    std::string producer_session;
    uint64_t generation = 0;
  } epoch;
  uint64_t sequence = 0;
  double measurement_time = 0.0;
  double publication_time = 0.0;
  double valid_until = 0.0;
  enum class Health {
    UNKNOWN,
    HEALTHY,
    DEGRADED,
    INVALID
  } health = Health::UNKNOWN;
};

struct MockOdometryInput {
  MockSourceStamp stamp;
  double x = 0.0;
  double y = 0.0;
  double heading = 0.0;
  double speed_mps = 0.0;
};

fast_lio2::L1OdomEstimate MakeL1(int64_t time_ns, uint64_t seq,
                                 const Eigen::Vector3d& pos,
                                 const Eigen::Quaterniond& rot,
                                 const Eigen::Vector3d& vel,
                                 const Eigen::Vector3d& omega) {
  fast_lio2::L1OdomEstimate l1;
  l1.measurement_time_unix_ns = time_ns;
  l1.source_sequence = seq;
  l1.odom3d_from_imu.translation() = pos;
  l1.odom3d_from_imu.linear() = rot.toRotationMatrix();
  l1.velocity_odom3d_imu = vel;
  l1.angular_velocity_imu = omega;
  l1.gravity_odom3d = Eigen::Vector3d(0.0, 0.0, -9.81);
  l1.initialized = true;
  return l1;
}

TEST(SlidingWindowOdomBufferTest, AppliesLeverArmToPoseAndVelocity) {
  SlidingWindowBufferOptions opts;
  SlidingWindowOdomBuffer buffer(opts);

  // Base is 2m behind IMU; IMU rotated 90 deg around Z.
  Eigen::Isometry3d imu_from_base = Eigen::Isometry3d::Identity();
  imu_from_base.translation() = Eigen::Vector3d(-2.0, 0.0, 0.0);

  const auto l1 =
      MakeL1(1'000'000'000LL, 1, Eigen::Vector3d(10.0, 0.0, 0.0),
             Eigen::Quaterniond(
                 Eigen::AngleAxisd(kPi / 2.0, Eigen::Vector3d::UnitZ())),
             Eigen::Vector3d(1.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, 1.0));

  OdomSample sample;
  std::string error;
  ASSERT_TRUE(buffer.AddL1Estimate(l1, imu_from_base, "sess-a", 1, true,
                                   &sample, &error))
      << error;
  EXPECT_NEAR(sample.odom3d_from_base.translation().x(), 10.0, 1e-12);
  EXPECT_NEAR(sample.odom3d_from_base.translation().y(), -2.0, 1e-12);
  EXPECT_NEAR(sample.velocity_odom3d_base.x(), 3.0, 1e-12);
  EXPECT_NEAR(sample.velocity_odom3d_base.y(), 0.0, 1e-12);
}

TEST(SlidingWindowOdomBufferTest,
     ManifoldFlatteningPreservesRampArcLengthAnd3DPitch) {
  SlidingWindowBufferOptions opts;
  SlidingWindowOdomBuffer buffer(opts);
  const Eigen::Isometry3d imu_from_base = Eigen::Isometry3d::Identity();

  // Vehicle drives 10 m along a 10-degree uphill ramp (nose up).
  const double pitch_rad = 10.0 * kPi / 180.0;
  // In FLU, nose-up is negative rotation around Y (+Y is Left).
  const Eigen::Quaterniond q_uphill(
      Eigen::AngleAxisd(-pitch_rad, Eigen::Vector3d::UnitY()));

  OdomSample s0, s1;
  ASSERT_TRUE(buffer.AddL1Estimate(
      MakeL1(1'000'000'000LL, 1, Eigen::Vector3d::Zero(), q_uphill,
             q_uphill * Eigen::Vector3d(5.0, 0.0, 0.0),
             Eigen::Vector3d::Zero()),
      imu_from_base, "sess-ramp", 1, true, &s0, nullptr));

  const Eigen::Vector3d p1 = q_uphill * Eigen::Vector3d(10.0, 0.0, 0.0);
  ASSERT_TRUE(
      buffer.AddL1Estimate(MakeL1(3'000'000'000LL, 2, p1, q_uphill,
                                  q_uphill * Eigen::Vector3d(5.0, 0.0, 0.0),
                                  Eigen::Vector3d::Zero()),
                           imu_from_base, "sess-ramp", 1, true, &s1, nullptr));

  // Flattened odom_2d distance must match true 10.0 m road arc length, not
  // 10 * cos(10 deg) = 9.848 m!
  EXPECT_NEAR(s1.odom_2d.x, 10.0, 1e-9);
  EXPECT_NEAR(s1.odom_2d.y, 0.0, 1e-9);
  EXPECT_NEAR(s1.odom_2d.z, 10.0 * std::sin(pitch_rad), 1e-9);
  EXPECT_NEAR(s1.odom_2d.heading, 0.0, 1e-9);
  EXPECT_NEAR(s1.odom_2d.pitch, pitch_rad, 1e-9);

  // Verify VehicleStateProvider consumes EncodeLocalizationEstimate cleanly and
  // recovers true pitch for longitudinal gravity compensation.
  FLAGS_enable_map_reference_unify = true;
  FLAGS_vehicle_state_reference_point = common::REAR_AXLE_CENTER;
  FLAGS_vehicle_state_localization_reference_point = common::REAR_AXLE_CENTER;
  const auto est = EncodeLocalizationEstimate(s1, "odom_2d", 1, 3.001);
  canbus::Chassis chassis;
  chassis.set_speed_mps(5.0);
  chassis.set_gear_location(canbus::Chassis::GEAR_DRIVE);
  common::VehicleStateProvider vsp;
  ASSERT_TRUE(vsp.Update(est, chassis).ok());
  EXPECT_NEAR(vsp.state().x(), 10.0, 1e-6);
  EXPECT_NEAR(vsp.state().heading(), 0.0, 1e-6);
  EXPECT_NEAR(vsp.state().pitch(), pitch_rad, 1e-6);
}

TEST(SlidingWindowOdomBufferTest, ZuptHardLocksOutputAndUnlatchesWithoutJump) {
  SlidingWindowBufferOptions opts;
  SlidingWindowOdomBuffer buffer(opts);
  const Eigen::Isometry3d imu_from_base = Eigen::Isometry3d::Identity();

  auto l1_0 = MakeL1(1'000'000'000LL, 1, Eigen::Vector3d(0.0, 0.0, 0.0),
                     Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero(),
                     Eigen::Vector3d::Zero());
  OdomSample s0;
  ASSERT_TRUE(buffer.AddL1Estimate(l1_0, imu_from_base, "sess-z", 1, true, &s0,
                                   nullptr));

  // Drift during standstill while ZUPT is locked -> odom_2d must stay frozen.
  auto l1_1 = MakeL1(
      2'000'000'000LL, 2, Eigen::Vector3d(0.05, 0.02, 0.0),
      Eigen::Quaterniond(Eigen::AngleAxisd(0.03, Eigen::Vector3d::UnitZ())),
      Eigen::Vector3d(0.01, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, 0.01));
  l1_1.zupt_locked = true;
  OdomSample s1;
  ASSERT_TRUE(buffer.AddL1Estimate(l1_1, imu_from_base, "sess-z", 1, true, &s1,
                                   nullptr));
  EXPECT_DOUBLE_EQ(s1.odom_2d.x, 0.0);
  EXPECT_DOUBLE_EQ(s1.odom_2d.y, 0.0);
  EXPECT_DOUBLE_EQ(s1.odom_2d.heading, 0.0);
  EXPECT_DOUBLE_EQ(s1.odom_2d.vx_flu, 0.0);
  EXPECT_EQ(s1.health, ODOM_ZUPT_LOCKED);

  // Release ZUPT and move +1.0 m along locked orientation -> must advance +1.0
  // m from 0 without jumping by the locked 0.05 m drift!
  const Eigen::Quaterniond q1 =
      Eigen::Quaterniond(Eigen::AngleAxisd(0.03, Eigen::Vector3d::UnitZ()));
  const Eigen::Vector3d p2 =
      Eigen::Vector3d(0.05, 0.02, 0.0) + q1 * Eigen::Vector3d(1.0, 0.0, 0.0);
  auto l1_2 = MakeL1(2'100'000'000LL, 3, p2, q1,
                     q1 * Eigen::Vector3d(2.0, 0, 0), Eigen::Vector3d::Zero());
  OdomSample s2;
  ASSERT_TRUE(buffer.AddL1Estimate(l1_2, imu_from_base, "sess-z", 1, true, &s2,
                                   nullptr));
  EXPECT_NEAR(s2.odom_2d.x, 1.0, 1e-9);
  EXPECT_NEAR(s2.odom_2d.y, 0.0, 1e-9);
}

TEST(SlidingWindowOdomBufferTest,
     FlagsCalibrationYawBiasAndServesQueriesAndAdapters) {
  SlidingWindowBufferOptions opts;
  opts.calibration_yaw_warn_threshold_rad = 0.3 * kPi / 180.0;
  SlidingWindowOdomBuffer buffer(opts);
  const Eigen::Isometry3d imu_from_base = Eigen::Isometry3d::Identity();

  // 1 degree crab angle while driving straight at 5 m/s -> warning must
  // trigger.
  const double crab = 1.0 * kPi / 180.0;
  const Eigen::Vector3d vel(5.0 * std::cos(crab), 5.0 * std::sin(crab), 0.0);
  OdomSample latest;
  for (int i = 1; i <= 5; ++i) {
    ASSERT_TRUE(buffer.AddL1Estimate(
        MakeL1(i * 50'000'000LL, static_cast<uint64_t>(i),
               Eigen::Vector3d(i * 0.25, 0.0, 0.0),
               Eigen::Quaterniond::Identity(), vel, Eigen::Vector3d::Zero()),
        imu_from_base, "sess-cal", 1, true, &latest, nullptr));
  }
  EXPECT_TRUE(latest.calibration_yaw_warning);
  EXPECT_NEAR(latest.calibration_yaw_bias_rad, crab, 1e-4);

  const auto q = buffer.QueryOdom2dPose(125'000'000LL, "sess-cal", 1);
  ASSERT_EQ(q.status, RELATIVE_POSE_OK);
  EXPECT_NEAR(q.odom_2d.x, 0.375, 1e-9);

  const auto q3d = buffer.QueryOdom3dPoseLatestEpoch(125'000'000LL);
  ASSERT_EQ(q3d.status, RELATIVE_POSE_OK);
  EXPECT_EQ(q3d.producer_session, "sess-cal");
  EXPECT_EQ(q3d.generation, 1U);
  EXPECT_NEAR(q3d.odom3d_from_base.translation().x(), 0.625, 1e-9);
  EXPECT_NEAR(q3d.odom_2d.x, 0.375, 1e-9);

  const auto rel =
      buffer.GetRelativePose(50'000'000LL, 250'000'000LL, "sess-cal", 1);
  ASSERT_EQ(rel.status, RELATIVE_POSE_OK);
  EXPECT_NEAR(rel.dx_2d, 1.0, 1e-9);

  // Verify OdomClient mirror & world_model / local_planning adapters.
  OdomClient client(10'000'000'000LL, 100'000'000LL);
  const auto proto_state =
      EncodeLocalOdometryState(latest, "odom_2d", "base_link", "unix",
                               250'000'000LL, 251'000'000LL, 100'000'000LL);
  client.IngestState(proto_state);
  LocalOdometryState back;
  ASSERT_TRUE(client.LatestState(&back));

  OdomAdapterPolicy warn_policy;
  warn_policy.admit_calibration_warning = true;
  MockSceneSource wm_src;
  MockRelativePose wm_pose;
  ASSERT_FALSE(
      (ToWorldModelSceneSource<MockSceneSource, MockSceneSource::Health>(
          back, &wm_src)));
  ASSERT_TRUE(
      (ToWorldModelSceneSource<MockSceneSource, MockSceneSource::Health>(
          back, &wm_src, warn_policy)));
  ASSERT_TRUE(ToWorldModelRelativePose(back, &wm_pose));
  EXPECT_EQ(wm_src.frame_id, "odom_2d");
  EXPECT_EQ(wm_src.session, "sess-cal");
  EXPECT_NEAR(wm_pose.x, latest.odom_2d.x, 1e-9);

  MockOdometryInput plan_in;
  ASSERT_TRUE(
      (ToPlanningOdometryInput<MockOdometryInput, MockSourceStamp::Health>(
          back, &plan_in)));
  EXPECT_EQ(plan_in.stamp.health, MockSourceStamp::Health::DEGRADED);
  EXPECT_NEAR(plan_in.speed_mps, vel.x(), 1e-9);

  // Verify Stage 4 OdomHealth and GlobalAlignmentHealth summary adapters.
  latest.health_level = OdomHealth::OK;
  latest.motion_state = OdomHealth::MOVING;
  latest.effective_features = 120;
  latest.longitudinal_eigenvalue = 45.0;
  const auto odom_health = EncodeOdomHealth(latest, 251'000'000LL);
  EXPECT_TRUE(IsOdomHealthAcceptable(odom_health));
  EXPECT_EQ(odom_health.effective_points(), 120);

  GlobalAlignmentHealth ga_health;
  ga_health.set_state(GlobalAlignmentHealth::COASTING);
  ga_health.set_jumped(true);
  ga_health.set_dist_since_last_accept_m(42.5);
  ga_health.set_sdmap_corridor_consistent(true);
  const auto ga_summary = SummarizeGlobalAlignmentHealth(ga_health);
  EXPECT_TRUE(ga_summary.valid);
  EXPECT_TRUE(ga_summary.jumped);
  EXPECT_TRUE(ga_summary.coasting);
  EXPECT_FALSE(ga_summary.lost);
  EXPECT_DOUBLE_EQ(ga_summary.dist_since_last_accept_m, 42.5);
  EXPECT_TRUE(ga_summary.sdmap_corridor_consistent);
}

}  // namespace
}  // namespace apollo::localization::local_odom
