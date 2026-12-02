# WheelOS Localization

Independent `wheelos_localization` Bzlmod package. It owns the unified
in-process ODOM + multi-source global-alignment service under
`modules/localization` and the legacy NDT/RTK components under
`modules/ndt_localization` and `modules/rtk_localization`. Legacy `openloc/`,
`openloc_host/`, and standalone `indoor_localization/` have been retired and
consolidated into `modules/localization`.

`modules/localization` is organized into two strictly separated layers:

1. **`odom/`**: In-process FAST-LIO2 + rear-axle wheel IEKF (`odom/fast_lio2/`),
   10-second `SlidingWindowOdomBuffer` (`odom/sliding_window_odom_buffer.{h,cc}`),
   and consumer client/adapters (`odom/odom_client.{h,cc}`,
   `odom/local_map_planning_adapter.h`).
2. **`global_alignment/`**: Strictly read-only bypass multi-source alignment
   (`GlobalAlignmentManager` + 3-DOF SE(2) `GlobalAlignmentKalmanFilter`)
   fusing RTK (`RtkAlignmentSource`), Scan2Map (`global_alignment/scan2map/`
   including its extracted registration & likelihood-field core), and SDMap
   corridor matching (`SdMapAlignmentSource`) into a single `GlobalAlignment`
   output (`odom2d_from_global` / `global_from_odom2d`) without ever correcting
   or resetting ODOM.

From the Apollo workspace, in the managed development container:

```bash
bazelisk build --config=dev -c opt @wheelos_localization//modules/localization:liblocalization_component.so
bazelisk test --config=dev -c opt @wheelos_localization//modules/localization/...
bazelisk run --config=dev -c opt @wheelos_localization//:install_dir -- --destdir /path/to/sdk
```

See [component configuration and contracts](modules/localization/README.md).
The configuration template is deliberately non-runnable until configured.

Like `transform`, this checkout is ignored by the product repository.
Its Git source is registered in `wheelos.repos`; no Bzlmod registry release
has been published. Do not deliver only the product's source deletions.
Local overrides do not establish registry/release acceptance.
