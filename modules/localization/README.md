# Localization (`modules/localization`)

`LocalizationComponent` is the single in-process localization service organized
into two strictly isolated layers:

1. **ODOM Layer (`odom/`, dedicated real-time worker thread)**:
   - **In-process FAST-LIO2 + Wheel IEKF (`odom/fast_lio2/`)**:
     Consumes raw IMU (`100–200 Hz`), raw timed LiDAR `PointCloud` (`10–20 Hz`),
     and `Chassis` rear-axle wheel speed / brake / gear (`100 Hz`), with
     IMU-rate tail forward propagation (`<5 ms`), multi-criterion ZUPT,
     directional Hessian (`H_p^T H_p`) + velocity-mismatch degeneracy fallback
     with conditional NHC, interpolated scan-end wheel lookup, and zero-copy
     deskewed `base_link` scan emission for bypass `scan2map`.
   - **10-Second `SlidingWindowOdomBuffer` (`odom/sliding_window_odom_buffer.{h,cc}`)**:
     Transforms L1 estimates to rear-axle FLU `base_link`, enforces ZUPT output
     freeze with jump-free unlatch re-anchoring, integrates 3D relative deltas
     onto the continuous road-tangent manifold (`odom_2d`) while preserving 3D
     gravity-referenced `pitch`/`roll`, checks `<0.3 deg` straight-line yaw
     alignment, and serves bounded `QueryOdom2dPose`, `QueryOdom3dPose`, and
     `GetRelativePose` queries.
2. **Global Alignment Bypass Layer (`global_alignment/`, dedicated bypass thread)**:
   - Strictly read-only: queries `SlidingWindowOdomBuffer` at each global
     observation's measurement time and never modifies, resets, or contaminates
     FAST-LIO2 or `SlidingWindowOdomBuffer`.
   - **Unified `GlobalAlignmentManager` + 3-DOF SE(2) Kalman Filter
     (`global_alignment_manager.{h,cc}`, `global_alignment_kalman_filter.{h,cc}`)**:
     Fuses same-frame `SCAN2MAP`, `RTK`, and `SDMAP_MATCH` observations with
     ODOM distance-driven process noise, anisotropic road/sensor noise,
     Mahalanobis chi-square outlier gating, M-of-N post-outage re-anchoring,
     cross-frame isolation, and jump detection, publishing unified
     `GlobalAlignment` (`odom2d_from_global`, `global_from_odom2d`, optional
     6-DoF `global_from_odom3d`, and 3x3 posterior covariance) on
     `/apollo/localization/global_alignment`.
   - **`RtkAlignmentSource`**: GNSS + optional dual-antenna `Heading` + PROJ UTM +
     antenna lever-arm removal + exact `QueryOdom3dPose` time alignment.
     Position updates use the antenna lever directly; only a fresh dual-antenna
     heading is an independent yaw observation. GNSS/ODOM vector residuals are
     diagnostic, not a calibrated integrity decision.
   - **`Scan2MapAlignmentSource` (`global_alignment/scan2map/`)**: Self-contained
     prior-map registration and likelihood-field relocalization (`core/` +
     `SubmapRelocalizer` + `SmallGicpFactory` + `TiledMap`); consumes in-process
     `odom3d_from_base` and `deskewed_scan_base` directly and projects
     `map_from_odom3d` at the latest ODOM anchor into tangent-plane
     `T_odom2d_from_global`. ODOM-only ground predictions and rank-deficient
     registration are not fused as independent map observations.
   - **`SdMapAlignmentSource`**: Time-aligned UTM GNSS + antenna lever-arm
     removal + SDMap polyline road-corridor snapping with anisotropic lateral/
     longitudinal noise and segment-continuity hysteresis. Its current output
     depends on the GNSS or filter search prior and is diagnostic-only when
     Kalman fusion is enabled; it is not an independent filter measurement.

## Downstream Integration (`local_map`, `local_planning`, `Control`)

- **World Model (`world_model/local_map`) & Planning (`local_planning`)**:
  Subscribe to `/apollo/localization/odom` (`LocalOdometryState`) via
  `odom/odom_client.{h,cc}` and map directly via `odom/local_map_planning_adapter.h`.
- **Control & VehicleStateProvider**:
  `/apollo/localization/pose` (`LocalizationEstimate`) carries `odom_2d`
  coordinates, Apollo-convention **RFU** orientation (preserving true 3D pitch
  and roll alongside `heading_2d`), and RFU `angular_velocity_vrf` /
  `linear_acceleration_vrf` required by `VehicleStateProvider::Update()`.
- **TF**: Publishes `odom_2d -> base_link` (FLU) when `publish_tf: true`.

## Configuration, Build & Test

[`conf/localization.pb.txt`](conf/localization.pb.txt) is intentionally
non-runnable (`deployment_configured: false`) until vehicle sensor IDs,
static TF calibration, topics, and `maximum_interpolation_gap_ns` are configured.
All sensors must share a synchronized hardware measurement clock (PTP/gPTP/PPS)
without NTP steps, and `T_imu_base` / `T_imu_lidar` yaw error should be `<0.3 deg`.

Build and test inside the managed dev container:

```bash
bazelisk build --config=dev -c opt \
  @wheelos_localization//modules/localization:liblocalization_component.so \
  @wheelos_localization//modules/localization:scan2map_tile \
  @wheelos_localization//modules/localization:scan2map_replay
bazelisk test --config=dev -c opt \
  @wheelos_localization//modules/localization:fast_lio2_wheel_estimator_test \
  @wheelos_localization//modules/localization:sliding_window_odom_buffer_test \
  @wheelos_localization//modules/localization:global_alignment_manager_test \
  @wheelos_localization//modules/localization:scan2map_alignment_test \
  @wheelos_localization//modules/localization:submap_relocalizer_test \
  @wheelos_localization//modules/localization:tiled_map_test \
  @wheelos_localization//modules/localization:localization_component_test \
  --test_env=CYBER_PATH=/apollo/pkgs/core/cyber \
  --test_env=WHEELOS_RUNTIME_ROOT=/apollo/pkgs/core/cyber \
  --test_output=errors
```

## Qualification Boundary

Unit and synthetic tests verify frame math, lever-arm compensation, ZUPT lock/
unlatch, degeneracy NHC fallback, interpolation bounds, `VehicleStateProvider`
compatibility, and multi-source global alignment arbitration. Output remains
marked `diagnostic_only: true` until validated against target-vehicle sensor
recordings, clock-sync audits, and closed-loop control/planning runs.
Driver diagnostics are attached to GNSS health only for exactly matching
measurement epochs; they do not authorize or reject fusion. Receiver quality,
independently calibrated thresholds and clock offset, and correlations between
global sources remain deployment concerns.
