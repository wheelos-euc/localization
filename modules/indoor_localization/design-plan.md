# Indoor Localization: Design and Delivery Plan

The selected design and test procedure are maintained in the Apollo workspace:
`/apollo/ad_agents/context/modules/localization/knowledge/indoor-lidar-localization-design-plan.md`.
That document is authoritative for the indoor-only module; this file records
the checkout-specific implementation boundary and current status.

## Selected path

Use the existing static 3D map and distance-field infrastructure to propose
bounded, distinct Top-K poses from the first scan. Build a bounded local
submap from subsequent deskewed scans and same-epoch ODOM, then match the same
submap at each candidate. Require motion, a sufficiently good match and
disambiguation before handing the result to Scan2Map tracking. Use high/low
overlap thresholds and consecutive failures to manage initialization,
tracking and loss. Keep FAST-LIO2 as the sole local ODOM and deskew owner,
and smooth only the output `map -> odom`.

BBS3D is a conditional acceleration candidate, not an integrated dependency;
its Top-K and coverage contracts require evaluation. The existing map is a
merged PCD, not an established Scan Context keyframe index. Map tiling, ESKF,
stride fusion and a 2D initial-pose UI bridge are not prerequisites for this
iteration.

## Implementation status

The current working tree implements diagnostic Scan2Map, SE(3) smoothing,
bounded regional particle search, and opt-in bounded first-frame grid
proposals followed by ODOM-anchored submap matching. Submap mode has explicit
high/low overlap thresholds, multi-candidate ambiguity and incomplete-coverage
rejection, and loss-triggered search. A bounded worker runs matching separately
from ODOM-rate diagnostic prediction. These are diagnostic capabilities, not
evidence of independent accuracy or production qualification.

The package consumes paired FAST-LIO2 pose and registered cloud; it does not
write ODOM or publish to production localization/TF topics. A standalone
Cyber process still requires its upstream FAST-LIO2 streams and map assets.
See `README.md` for current executable targets, diagnostic configuration and
replay instructions.

## Delivery order

1. Retain the synthetic acquisition, ambiguity, coverage, epoch, loss and
   slow-registration regressions and a frozen same-source recording.
2. Resolve remaining coverage and target-runtime issues without silently
   treating unknown map space as a failed match. Check input backlog, deadlines,
   automatic ODOM epoch detection and bounded shutdown on the target.
3. Evaluate on an independently captured holdout and reference when available.
   Record recall, false acceptance, failure states, timing and resource costs
   without treating same-source consistency as accuracy.

PCL/Eigen builds still emit an aligned-allocation ABI warning. Determine a
consistent supported configuration across PCL, OpenLoc and consumers before
deployment; do not silence it or change flags on a single target. The map and
recording examples are local assets rather than distributed dependencies.
Keep outputs diagnostic until calibration, independent accuracy, failure and
target-runtime qualifications are satisfied.
