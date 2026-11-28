# Indoor Localization

Indoor prior-map matching package within the registered `wheelos_localization`
Bzlmod checkout. The first implementation reuses the public OpenLoc
scan-to-map library, keeps a separate ODOM input and diagnostic `map -> odom`
alignment, and does not depend on GNSS or UTM.

The package provides a C++ alignment library, an offline single-scan runner,
and a Cyber node that consumes FAST-LIO2 localization estimates and registered
clouds. The Cyber adapter requires exact pose/cloud measurement-time matches,
checks frame and timestamp consistency, verifies the prior-map SHA-256, and
uses either an exactly paired map-frame seed or bounded regional search. It
inverse-transforms the registered cloud with its paired ODOM pose to reconstruct
the deskewed IMU-frame scan.

The adapter publishes only `IndoorLocalizationDiagnostic` on its own output
channel. Optional standard pose and map-to-odom messages are restricted to
dedicated diagnostic channels; it does not write/reset ODOM or publish to the
production localization or TF channels.
The map match and `map -> odom` correction remain diagnostic-only; covariance,
map construction accuracy, and independent reference accuracy are not
qualified. `config/recorded_diagnostic.pb.txt` is a same-run recording example,
not a live deployment profile.

## Architecture and first-stage status

The indoor node does not link FAST-LIO2. It consumes pose and registered-cloud
Cyber topics from a separately deployed producer or a recording. The tested
`whl-FAST-LIO2` checkout incorporates the official FAST-LIO IKFoM and ikd-Tree
sources and adapts its IMU and mapping paths to a Cyber component; the indoor
node does not load that component as a library. The producer must supply
deskewed clouds and poses with the expected frames and measurement times.

The selected first-stage path is:

```text
FAST-LIO2 ODOM and registered cloud
  -> bounded coarse proposals -> ODOM-anchored moving submap
  -> multi-candidate scan-to-map verification -> tracking
  -> smoothed map-to-odom diagnostic output
```

`submap_relocalizer` owns bounded grid search, submap construction and
candidate verification. `indoor_alignment` owns scan-to-map alignment,
smoothing and bounded ODOM prediction; it also exposes the older particle
search. `small_gicp_backend` adapts the pinned third-party GICP implementation
to the existing OpenLoc matcher and quality gates. `indoor_cyber_node`
handles configuration, message pairing, scheduling, tracking state and output.
The optional `tiled_map` is not compatible with submap mode and is not part
of the selected first-stage path.

The boundaries are identifiable but not yet minimal: the Cyber node combines
several orchestration and state responsibilities, and particle and submap
search paths coexist. Freeze and validate the submap path before considering
small, behavior-preserving responsibility changes; do not remove the older
path without evidence that its consumers and behavior are covered.

Synthetic tests cover matching, smoothing, state and freshness boundaries.
One same-run submap replay produced 192 diagnostic matches and dropped 13
input pairs, with first acquisition at about 11.49 seconds of replay wall
time. It predates the final epoch guard, and replay wall time differs from
sensor time. The map and queries come from the same recording, so this is not
an accuracy or live real-time result.

The main observed bottleneck is coarse ambiguity: one 4 m first scan generated
133 candidates after deduplication, making candidate verification expensive.
Upstream 3D-BBS near/far-point experiments support improving spatial
distinctiveness, but do not establish an end-to-end speedup or a universally
valid range. Compare sampling in the current node under a fixed budget without
silently truncating candidates or relaxing gates. Independent data, live
deadlines, restart recovery, first/relocalization handover behavior and the
shared PCL/Eigen allocator ABI remain unqualified. Map tiling, ESKF, stride
fusion and descriptor indexing are deferred from this first-stage path.

## Build and test

Run inside the Apollo development container, from the Apollo workspace:

```bash
bazelisk test --config=dev -c opt @wheelos_localization//modules/indoor_localization:indoor_alignment_test @wheelos_localization//modules/indoor_localization:submap_relocalizer_test @wheelos_localization//modules/indoor_localization:indoor_cyber_node_test @wheelos_localization//modules/indoor_localization:tiled_map_test --test_output=errors
bazelisk build --config=dev -c opt @wheelos_localization//modules/indoor_localization:indoor_map_replay
bazelisk build --config=dev -c opt @wheelos_localization//modules/indoor_localization:indoor_cyber_node
```

`--config=dev` uses the `wheelos.repos` source checkout at
`/apollo/pkgs/localization`. No separate Bzlmod module, registry publication,
or product-root dependency is needed.

See [design and delivery plan](design-plan.md) for the architecture boundary,
verified evidence, and remaining qualification gates.

## Cyber adapter

The example config subscribes to
`/apollo/localization/fast_lio2/pose` and
`/apollo/localization/fast_lio2/cloud_registered`, and emits diagnostic
messages on `/apollo/localization/indoor_localization/diagnostic`. It uses
exact nanosecond timestamp pairing and configured ODOM session, generation,
and clock-domain identifiers. Live profiles must set `recorded_input: false`;
the node then rejects samples older than `maximum_measurement_age_ms`. The
recorded profile bypasses wall-clock freshness and labels all output as
recorded input.

Run inside the managed container from the Apollo workspace:

```bash
bazelisk run --config=dev -c opt @wheelos_localization//modules/indoor_localization:indoor_cyber_node -- /apollo/pkgs/localization/modules/indoor_localization/config/recorded_diagnostic.pb.txt
```

Provide `recorded_diagnostic.pb.txt` together with the recorded FAST-LIO2
channels to `cyber_recorder play` to exercise the online adapter. The
configured seed sample must be present in the input record; later scans are
not initialized from a stale seed. The map and input record used by this
profile come from the same FAST-LIO2 mapping run, so successful output only
checks wiring and same-run consistency.

For an operator-supplied seed, set `initial_pose_topic` to a separate Cyber
channel. Send `apollo.localization.LocalizationEstimate` with the initial
`T_map_imu` pose, `header.frame_id` equal to `map_frame`, and header and
measurement timestamps equal to the exact FAST-LIO2 pose/cloud measurement
time. Both seed and odometry poses must explicitly include a finite height.
Seed and pair may arrive in either order; unmatched input is bounded by
`maximum_pending_pairs`. Static seed fields are optional in topic and regional
modes, but all are required for static seed mode. Live inputs must pass the
configured freshness limit. An initialized node rejects additional seeds;
restart it to reinitialize. This is a timestamped Cyber interface, not an RViz
bridge, an automatic search, or an authorization to publish TF.

For a future 2D Pose Estimate UI, a separate bridge can publish this existing
seed topic. It must turn the clicked map-frame x/y/yaw into `T_map_imu`,
provide independently configured height and roll/pitch, and associate the
pose with the exact pose/cloud measurement time to which the click applies.
It must not relabel a stale click as a current pose when the robot has moved.
The bridge is not implemented; restarting the node is currently required for
another manual initialization.

### Automatic regional startup and recovery

Set `regional_search` instead of `initial_pose_topic` and supply explicit
field, search, and observed-coverage bounds in map metres, a yaw interval,
fixed tilt quaternion, field resolution, and distance/inlier scales. The
implementation reuses OpenLoc's bounded particle search, refines distinct modes
with the configured registration backend and point-to-plane quality gates, and
requires a single consistent multi-frame track.
Incomplete coverage, multiple hypotheses and exhausted budgets do not produce
a pose. After `relocalization_failure_limit` consecutive rejected matches
(default 5), it returns to search. Stalled verification is restarted with a
new deterministic candidate seed after `relocalization_retry_interval_frames`
(default 50); after the bounded attempt budget is exhausted, a new cycle with
different deterministic seeds begins after the same interval.

Search is **regional**, not proof of unconstrained whole-building or
multi-floor localization. Coverage and gravity/tilt are operator-declared,
not inferred from PCD bounds. Broad regions, repeated geometry, an incorrect
tilt or an unobserved part of the map may prevent acquisition or produce
ambiguous candidates.

The search uses successive deskewed scans and the corresponding ODOM motion;
it does not command the robot or require it to move. Movement may improve
observability but does not guarantee acquisition in a fixed number of seconds.
Before acquisition the node does not publish a map-frame pose.
Particles cover the declared XYZ/yaw domain with fixed initial tilt; the
likelihood field uses 3D points rather than a 2D occupancy map. This reuses
the ODOM-prediction/scan-weight/resampling pattern of AMCL, but is not ROS
AMCL. It does not construct an accumulated local submap or use Scan Context
or BBS3D. A candidate must pass the configured match gates and multi-frame
uniqueness checks; a high inlier ratio alone cannot prove a unique pose.

An alternative, opt-in `submap_search` uses the declared regional bounds and
an explicit bounded xyz/yaw grid on the first scan. It scores a configured
number of grid poses per paired scan, selects distinct candidates only after
the entire grid has been evaluated, and rejects candidate-budget truncation.
Coarse scoring uses only points inside `maximum_coarse_range_m` and rejects
scans with fewer than `minimum_coarse_points`; the accumulated submap still
uses the full filtered scan. Range limits can improve field coverage but can
also remove distinctive geometry and increase ambiguity.
Subsequent scans are accumulated in the first base frame using same-epoch ODOM.
After the configured duration, scan count and movement, each candidate is
matched against the same submap. A high source-overlap threshold and a
configured gap to competing distinct matches are required before handover.
`verification_workers` optionally evaluates candidates with independent map
matchers in parallel (default 1, maximum 4); it increases CPU and map-cache
memory use, and should be sized against the target resource budget. All
candidates must finish before a proposal can be accepted.
An insufficiently observed grid pose is discarded only if even treating all
unknown points as inliers cannot meet the coarse threshold; otherwise search
reports incomplete coverage. During tracking the lower source-overlap threshold
and existing registration
gates apply; consecutive failures trigger a new search. Missing motion,
expiry, invalid epochs and unresolved ambiguity do not produce a pose.
Submap mode currently requires the full static map and cannot be combined
with tile loading; Scan Context and BBS3D are not implemented.

`config/recorded_fixed_extrinsic_submap.pb.txt` is an experimental same-run
profile, not calibrated for deployment. In one replay, its 256-candidate
budget admitted 133 candidates and produced diagnostic matches, but with two
verification workers acquisition took about 11.7 s of replay wall time and
the input queue overflowed. Finite grid spacing, bounded candidate count and
first-scan visibility cannot prove exhaustive coverage or match correctness.
Search and registration run on one
bounded processing worker; ODOM prediction uses a synchronized snapshot
instead of waiting for registration. When the input queue is full, an old
matched pose/cloud pair and its pending work are discarded together and
reported once; this does not prevent overload. Live candidate verification
stops between matches when its input expires; a single in-flight match is not
preempted. A completed match is committed to the prediction snapshot only
while its input remains fresh and the ODOM epoch guard is clear.
End-to-end latency and deadline behavior still need target measurement. Current
session/generation are configured
rather than obtained dynamically from FAST-LIO2.
An ODOM header sequence regression at a later timestamp latches an epoch fault
and suppresses all pose outputs until the node is restarted. Candidate
verification also stops between matches after this fault; an in-flight match
cannot be preempted. Missing sequence numbers, timestamp rollback and
estimator resets without a sequence regression are not automatically
detected; this guard is not a dynamic epoch contract.

The current Bazel PCL configuration also needs an allocator ABI audit before
deployment. Its generated `pcl_config.h` sets
`PCL_USES_EIGEN_HANDMADE_ALIGNED_MALLOC` based on Eigen macros visible when
that header is included, rather than a fixed library-build property. In the
current container, including Eigen first sets it to 1 even though Eigen uses
already-aligned system allocation; including the PCL config first sets it to
0. The warning alone therefore does not establish a runtime mismatch, but
neither does a successful replay establish ABI safety. Resolve and validate
this in the shared PCL build and all affected consumers; do not suppress the
warning or change alignment flags in this module alone.

`config/recorded_fixed_extrinsic_auto.pb.txt` is a runnable diagnostic profile
for the locally retained fixed-extrinsic map and recording. It exercises
automatic startup, GICP, smoothing and tiled loading without a seed topic.
Its map-specific bounds and recorded-input setting must not be reused as a
live or different-map profile.

The standalone process can be started independently of other localization
nodes (FAST-LIO2 must still supply the configured input topics):

```bash
bazelisk run --config=dev -c opt @wheelos_localization//modules/indoor_localization:indoor_cyber_node -- /apollo/pkgs/localization/modules/indoor_localization/config/recorded_fixed_extrinsic_auto.pb.txt
```

This example requires the locally retained map assets named in the file and
recorded input. A live deployment needs its own verified map identity, bounds,
clock/session configuration and `recorded_input: false`.

### Optional multithreaded registration

The default remains point-to-plane ICP. Set `enable_small_gicp: true` to
use the pinned small_gicp GICP optimizer for diagnostic map tracking;
`small_gicp_threads` defaults to 4 and must be between 1 and 8. Each cached
map window owns its target tree and covariances. Its result must still pass
the existing point-to-plane residual, bidirectional overlap, correction and
Hessian observability gates; the GICP Hessian is not used as a substitute.
Failed or unobservable results are rejected, without fallback to a stale pose.
Regional candidate search uses the selected backend for candidate refinement.
The optional backend is uncalibrated and is not qualified for production.

On the fixed-extrinsic same-run recording, the optional four-thread backend
acquired within the declared full-map XY/full-yaw search region (height ±0.5 m,
identity tilt) and produced 300 matches from 413 input pairs. A first replay
exposed four rejected first-iteration convergences; after correcting the
upstream zero-based iteration count, the repeated replay had none. These are
integration results, not independent accuracy or an equivalent performance
comparison.

### Map tiling

Create a new directory from a frozen map:

```bash
bazelisk run --config=dev -c opt @wheelos_localization//modules/indoor_localization:indoor_map_tile -- MAP.pcd NEW_DIRECTORY 50 0.3
```

The final arguments are tile size and overview voxel size in metres.
`manifest.txt` pins the source, overview and each tile by SHA-256. Set
`map_pcd`/`map_sha256` to `overview.pcd` and its hash, and set `tile_map`
with the manifest path/hash and a `maximum_snapshot_points` up to 2,000,000.
The loader uses mathematical floor for negative coordinates, loads the
surrounding 3×3 cells on a background thread, and switches only to the
requested immutable, verified snapshot. Missing/corrupt/oversized tiles and
empty coverage emit status instead of using stale tiles. The overview remains
resident for regional search. To cover the matcher's entire local window,
`local_window_radius_m + (sqrt(2)/2 + 0.5) * window_cell_size_m` must not
exceed the tile size. The input map is loaded in full during offline tiling.

### Smoothing, quality, and ground

After acquisition, the latest accepted raw map alignment and current ODOM
provide the next scan-to-map initial guess. FAST-LIO2 owns deskewing and the
continuous ODOM; this module does not deskew raw LiDAR points or feed global
corrections back into ODOM. Consecutive rejected matches in regional mode
trigger a reset and new search. The configured overlap/RMSE gates apply to
both acquisition and tracking; independently calibrated high/low thresholds
have not been established.

`smoothing_time_constant_sec` enables SE(3) exponential output smoothing;
zero disables time-based smoothing, though optional quality weighting can
still limit correction. The first accepted observation
initializes the output. `quality_full_weight_rmse_m`, when supplied below
`maximum_rmse_m`, linearly reduces subsequent correction weight as point-to-
plane RMSE approaches the rejection threshold. Non-convergence, ambiguous or
rank-deficient geometry remains rejected; neither weight nor Hessian is a
calibrated probability. Diagnostics carry the raw registration separately from
the smoothed output and expose available Hessian statistics.

For a nonzero time constant, quality weight scales the exponential decay
rate: `alpha = 1 - exp(-weight * dt / time_constant)`. This makes a constant
target's response independent of the update rate. With smoothing disabled,
the weight is applied directly as before. Smoothing is not a bound on the
first correction or on a correction after a long measurement gap.

An optional `quality_full_weight_condition_ratio` similarly tapers the output
correction according to the normalized Hessian's minimum-to-maximum eigenvalue
ratio, between the existing ICP degeneracy rejection threshold and the
configured full-weight ratio. If both quality controls are enabled, the lower
weight is used. It is not a covariance model; the first accepted observation
still initializes the smoother, and rank-deficient matches remain rejected.

An optional `ground_constraint` requires an explicit map-up declaration,
IMU-origin height and roll/pitch assumptions, weight, innovation bounds, and
maximum age since the last accepted map match. It modifies only the diagnostic
global output, not ODOM. On match loss it can emit bounded
`ground_constrained_odometry` until that age expires; this is not a map match
or a calibrated ground/stride sensor. It is unsuitable without verifying the
floor plane, IMU height and machine-dog gait assumptions. `stride_topic` is
reserved and a nonempty value is rejected: stride fusion is not implemented.

Optional `diagnostic_pose_topic` and `diagnostic_tf_topic` must be distinct
channels under `/apollo/localization/indoor_localization/diagnostic/`. They
publish `LocalizationEstimate` and `TransformStampeds` respectively, only for
available fresh diagnostic output. Pose covariance is omitted; the transform
is `map_frame -> odometry_frame`, not a production TF broadcast.

Set `diagnostic_continuous_topic` to a separate channel under the same prefix
and explicitly set `maximum_prediction_age_ms` to enable ODOM-rate
`IndoorLocalizationDiagnostic` poses. A successful map match initializes this
stream; subsequent ODOM samples use the last smoothed `map -> odom`, with
status `odom_prediction` and the match age in `detail`. Predictions stop once
the configured age expires or tracking is reset. A match arriving after a
prediction at the same timestamp updates the next output; it does not publish
a duplicate timestamp. This bounded, uncalibrated diagnostic stream is not a
production localization or TF channel and may still have gaps if ODOM stops
or processing cannot keep up. Choose its age limit from the deployment's
validated drift and safety requirements; the recorded profile's 500 ms is
for replay only.

### Recorded replay result

The recorded Cyber adapter was replayed against all three segments from the
same FAST-LIO2 mapping run: 413 paired pose/cloud samples. The configured seed
uses sample 60 with an added 0.15 m x offset. The 354 outputs from the seed
onward included 353 `diagnostic_match` results and one explicit
`match_failed` (`point-to-plane ICP iteration limit`); the next scan matched.
The map SHA-256 is
`94628b22f6119fe8df97e42ef901bb708b1163c79aa56403578abdc09dfed2a8`. The
record segment SHA-256 values are:

- `mapping.record.00000`: `dab076335de6a730fdcc6094f7c01e6c7f738126514db3118d4cb36149a46203`
- `mapping.record.00001`: `6d9f33c7c789c9afa03632b72f3088a033f0569962f7663faa40a1d61dbca3f0`
- `mapping.record.00002`: `fc914de30854d406d025c9a1b26e8980c47f66d964459cdd27b0f5d3181e2dea`

This validates the adapter, seed handling, explicit rejection, and same-run
recovery path only; it does not establish independent accuracy, generalization,
or production readiness.

The dynamic seed interface was also replayed with a newly constructed map
using fixed LiDAR-to-IMU rotation `I` and translation
`(-0.0172, 0.0213, 0.0362) m`. The seed uses sample 60 with a 0.15 m x
offset. All 354 samples from the seed onward produced `diagnostic_match`;
112 bounded-queue overflows occurred before the seed and none afterward.
The map and input are from the same run, so this is not an accuracy test.
The local, ignored `data/fixed-extrinsic/` directory retains the map, input
and output records, configuration, summaries and SHA-256 manifest; it is
not distributed in the source checkout.

On the same fixed-extrinsic recording, 50 m tiles, a 0.3 m overview and
0.5 s smoothing produced 347 diagnostic matches after seven
`map_tile_loading` outputs. The 112 queue overflows were all before the seed;
none occurred afterward. The largest raw-versus-smoothed translation
difference was 0.0147 m. All correction weights remained 1.0 in this replay,
so it did not exercise quality downweighting. This is same-run functional
evidence, not independent accuracy or a target-device performance benchmark.

A separate replay enabled regional search without subscribing to the seed
topic. With a deliberately narrow declared startup region (±0.5 m in x/y
and ±0.5 rad yaw), it produced three verification statuses, seven tile-loading
statuses, and 403 matches from 413 pairs. The startup region was selected
using this same run, so this demonstrates integration only, not whole-map
global acquisition or independent relocalization accuracy.

With the same recording, a separate search covering the map's measured
53.1 m × 39.9 m XY extent and full yaw, but assuming height in ±0.5 m and
identity tilt, remained unverified for all 413 pairs before stalled-search
retries were added. With retries it acquired on attempt 3 and produced 302
matches after six tile-loading outputs. This is one same-run, fixed-tilt
case, not evidence of arbitrary-pose, multi-floor or independent accuracy.

An instrumented manual-seed replay of the same input reported 347 matches,
17.83 ms median and 120.78 ms maximum matching time. The seven cached map
windows took 88.18–102.69 ms each to build, including 75.50–89.38 ms for
target normal estimation; per-match nearest-neighbor search had a 2.22 ms
median. Window build timings are repeated in diagnostics when the window is
reused and are not per-frame costs. These shared-host, instrumented measurements
do not establish target-device latency or a 2–10 ms performance guarantee.
Set `enable_icp_profiling: true` to emit these optional timing fields.

An isolated four-thread small_gicp GICP experiment on five scans from the same
recording converged in all 15 trials. Its cached-target source preprocessing
and alignment median was 3.20 ms; target preprocessing took 31.00 ms once.
The baseline's cold single-frame median was 35.19 ms. These timings are not
an equivalent benchmark: the candidate used the full 86,183-point map while
the baseline used bounded windows and a 12,000-point limit, and the candidate
does not implement the baseline's quality and observability gates. Both use a
same-run map, not independent truth. The pinned source, inputs, code and
results are retained under the ignored `data/fixed-extrinsic/small-gicp-experiment/`.
This experiment predates the optional node integration described above.

An integrated, non-instrumented comparison used the same five scans, seeds,
local windows, 50,000-point target limit and acceptance gates. On a shared
i7-12700KF host, all 40 cold/warm matches were accepted. Median cold Match
time was 103.18 ms for ICP and 124.55 ms for four-thread GICP; median warm
Match time was 18.89 ms and 18.45 ms respectively. The warm samples repeat
the same five frames, and the backend order alternated per frame. These
results do not demonstrate a reliable speedup, a 2–10 ms deadline, independent
accuracy, or target-device performance. Raw samples, inputs, source and
conditions are in the ignored `small-gicp-experiment/` directory.

## Offline replay inputs

```text
indoor_map_replay MAP.pcd DESKEWED_SCAN.pcd POSE.csv
```

`POSE.csv` contains exactly one row with this header:

```text
timestamp_ns,sequence,session,generation,clock_domain,odom_x,odom_y,odom_z,odom_qx,odom_qy,odom_qz,odom_qw,seed_x,seed_y,seed_z,seed_qx,seed_qy,seed_qz,seed_qw,base_lidar_x,base_lidar_y,base_lidar_z,base_lidar_qx,base_lidar_qy,base_lidar_qz,base_lidar_qw
```

The two poses are `T_odom_base` and the initial `T_map_base`; transforms map
child coordinates into parent coordinates, lengths are metres, and quaternions
are XYZW. The stamp and clock domain must be the exact scan/ODOM measurement
time. `base_lidar_*` describes `T_base_lidar`. Input points must already be
deskewed; the runner does not infer a clock, deskew, calibration, or transform.

It exits nonzero on invalid inputs or rejected matching, and emits one JSON
diagnostic result on successful registration. A same-record map/trajectory
replay is a functional consistency check only, not independent accuracy or
production evidence. Raw sensor records and generated PCDs belong in ignored
`data/` and `artifacts/`, never source control.
