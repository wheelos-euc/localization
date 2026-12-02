load("@com_google_protobuf//bazel:cc_proto_library.bzl", "cc_proto_library")
load("@com_google_protobuf//bazel:proto_library.bzl", "proto_library")
load("@rules_cc//cc:defs.bzl", "cc_binary", "cc_library", "cc_test")
load("@rules_pkg//pkg:install.bzl", "pkg_install")
load("@rules_pkg//pkg:mappings.bzl", "pkg_attributes", "pkg_filegroup", "pkg_files", "strip_prefix")

package(default_visibility = ["//visibility:public"])

# ---------------------------------------------------------------------------
# Proto Contracts (Layer 1 ODOM + Layer 2 Unified GlobalAlignment)
# ---------------------------------------------------------------------------

proto_library(
    name = "local_odometry_proto",
    srcs = ["proto/local_odometry.proto"],
    deps = ["@wheelos_msgs//wheelos_msgs/basic_msgs:geometry_proto"],
)

cc_proto_library(
    name = "local_odometry_cc_proto",
    deps = [":local_odometry_proto"],
)

proto_library(
    name = "localization_config_proto",
    srcs = ["proto/localization_config.proto"],
    deps = [":local_odometry_proto"],
)

cc_proto_library(
    name = "localization_config_cc_proto",
    deps = [":localization_config_proto"],
)

proto_library(
    name = "vanjee_imu_wire_proto",
    srcs = ["proto/vanjee_imu_wire.proto"],
    deps = [
        "@wheelos_msgs//wheelos_msgs/basic_msgs:geometry_proto",
        "@wheelos_msgs//wheelos_msgs/basic_msgs:header_proto",
    ],
)

cc_proto_library(
    name = "vanjee_imu_wire_cc_proto",
    deps = [":vanjee_imu_wire_proto"],
)

proto_library(
    name = "localization_health_proto",
    srcs = ["proto/localization_health.proto"],
    deps = ["@wheelos_msgs//wheelos_msgs/sensor_msgs:gnss_proto"],
)

cc_proto_library(
    name = "localization_health_cc_proto",
    deps = [":localization_health_proto"],
)

# ---------------------------------------------------------------------------
# Layer 1: Continuous Mapless ODOM Core (zero global-map contamination)
# ---------------------------------------------------------------------------

cc_library(
    name = "chassis_wheel_adapter",
    srcs = ["odom/fast_lio2/chassis_wheel_adapter.cc"],
    hdrs = ["odom/fast_lio2/chassis_wheel_adapter.h"],
    deps = [
        "@wheelos_msgs//wheelos_msgs/chassis_msgs:chassis_cc_proto",
    ],
)

cc_library(
    name = "wheel_imu_shadow_dr",
    srcs = ["odom/fast_lio2/wheel_imu_shadow_dr.cc"],
    hdrs = ["odom/fast_lio2/wheel_imu_shadow_dr.h"],
    deps = [
        "@eigen",
    ],
)

cc_library(
    name = "fast_lio2_wheel_estimator",
    srcs = [
        "odom/fast_lio2/fast_lio2_wheel_estimator.cc",
        "odom/fast_lio2/include/ikd-Tree/ikd_Tree.cpp",
    ],
    hdrs = [
        "odom/fast_lio2/fast_lio2_wheel_estimator.h",
        "odom/fast_lio2/imu_processing.h",
        "odom/fast_lio2/include/common_lib.h",
        "odom/fast_lio2/include/ikd-Tree/ikd_Tree.h",
        "odom/fast_lio2/include/so3_math.h",
        "odom/fast_lio2/include/use-ikfom.hpp",
        "odom/fast_lio2/ros_compat.h",
    ] + glob(["odom/fast_lio2/include/IKFoM_toolkit/**/*.hpp"]),
    copts = ["-fopenmp"],
    includes = ["odom/fast_lio2/include"],
    linkopts = ["-lgomp"],
    deps = [
        ":chassis_wheel_adapter",
        ":localization_health_cc_proto",
        ":wheel_imu_shadow_dr",
        "@boost.mpl",
        "@core//cyber",
        "@eigen",
        "@local_config_pcl//:common",
        "@local_config_pcl//:filters",
    ],
)

cc_library(
    name = "sliding_window_odom_buffer",
    srcs = ["odom/sliding_window_odom_buffer.cc"],
    hdrs = ["odom/sliding_window_odom_buffer.h"],
    deps = [
        ":fast_lio2_wheel_estimator",
        ":local_odometry_cc_proto",
        ":localization_health_cc_proto",
        "@eigen",
        "@wheelos_common//modules/common/math",
        "@wheelos_msgs//wheelos_msgs/localization_msgs:localization_cc_proto",
    ],
)

cc_library(
    name = "odom_client",
    srcs = ["odom/odom_client.cc"],
    hdrs = [
        "odom/local_map_planning_adapter.h",
        "odom/odom_client.h",
    ],
    deps = [
        ":local_odometry_cc_proto",
        ":localization_health_cc_proto",
        ":sliding_window_odom_buffer",
        "@core//cyber",
        "@eigen",
        "@wheelos_common//modules/common/math",
    ],
)

# ---------------------------------------------------------------------------
# Layer 2: Unified Bypass Global Alignment (RTK / Scan2Map / SDMapMatch)
# ---------------------------------------------------------------------------

cc_library(
    name = "utm_projector",
    srcs = ["global_alignment/utm_projector.cc"],
    hdrs = ["global_alignment/utm_projector.h"],
    deps = ["@proj"],
)

cc_library(
    name = "global_alignment_types",
    srcs = ["global_alignment/global_alignment_types.cc"],
    hdrs = ["global_alignment/global_alignment_types.h"],
    deps = [
        ":local_odometry_cc_proto",
        ":localization_health_cc_proto",
        ":sliding_window_odom_buffer",
        "@eigen",
        "@wheelos_common//modules/common/math",
    ],
)

cc_library(
    name = "rtk_alignment_source",
    srcs = ["global_alignment/rtk_alignment_source.cc"],
    hdrs = ["global_alignment/rtk_alignment_source.h"],
    deps = [
        ":global_alignment_types",
        ":localization_config_cc_proto",
        ":localization_health_cc_proto",
        ":sliding_window_odom_buffer",
        ":utm_projector",
        "@eigen",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:gnss_best_pose_cc_proto",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:heading_cc_proto",
    ],
)

cc_library(
    name = "sdmap_alignment_source",
    srcs = ["global_alignment/sdmap_alignment_source.cc"],
    hdrs = ["global_alignment/sdmap_alignment_source.h"],
    deps = [
        ":global_alignment_types",
        ":localization_config_cc_proto",
        ":sliding_window_odom_buffer",
        ":utm_projector",
        "@eigen",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:gnss_best_pose_cc_proto",
    ],
)

cc_library(
    name = "scan2map_registration_core",
    srcs = [
        "global_alignment/scan2map/core/diagnostic_regional_search.cc",
        "global_alignment/scan2map/core/likelihood_field.cc",
        "global_alignment/scan2map/core/local_motion.cc",
        "global_alignment/scan2map/core/map_matcher.cc",
        "global_alignment/scan2map/core/map_registration_error.cc",
        "global_alignment/scan2map/core/observed_subspace.cc",
        "global_alignment/scan2map/core/particle_hypothesis_tracker.cc",
        "global_alignment/scan2map/core/particle_relocalizer.cc",
        "global_alignment/scan2map/core/scan_to_map.cc",
        "global_alignment/scan2map/core/types.cc",
    ],
    hdrs = [
        "global_alignment/scan2map/core/diagnostic_regional_search.h",
        "global_alignment/scan2map/core/exact_map_search.h",
        "global_alignment/scan2map/core/likelihood_field.h",
        "global_alignment/scan2map/core/local_motion.h",
        "global_alignment/scan2map/core/map_matcher.h",
        "global_alignment/scan2map/core/map_registration_error.h",
        "global_alignment/scan2map/core/motion_initialization_types.h",
        "global_alignment/scan2map/core/native_types.h",
        "global_alignment/scan2map/core/observed_subspace.h",
        "global_alignment/scan2map/core/particle_hypothesis_tracker.h",
        "global_alignment/scan2map/core/particle_relocalizer.h",
        "global_alignment/scan2map/core/scan_to_map.h",
        "global_alignment/scan2map/core/types.h",
    ],
    deps = [
        "@eigen",
        "@local_config_pcl//:common",
        "@local_config_pcl//:filters",
        "@local_config_pcl//:io",
        "@local_config_pcl//:kdtree",
        "@local_config_pcl//:registration",
    ],
)

cc_library(
    name = "scan2map_sha256",
    srcs = ["global_alignment/scan2map/sha256.cc"],
    hdrs = ["global_alignment/scan2map/sha256.h"],
)

cc_library(
    name = "scan2map_tiled_map",
    srcs = ["global_alignment/scan2map/tiled_map.cc"],
    hdrs = ["global_alignment/scan2map/tiled_map.h"],
    deps = [
        ":scan2map_registration_core",
        ":scan2map_sha256",
        "@local_config_pcl//:filters",
        "@local_config_pcl//:io",
    ],
)

cc_library(
    name = "scan2map_small_gicp_backend",
    srcs = ["global_alignment/scan2map/small_gicp_backend.cc"],
    hdrs = ["global_alignment/scan2map/small_gicp_backend.h"],
    copts = ["-fopenmp"],
    linkopts = ["-fopenmp"],
    deps = [
        ":scan2map_registration_core",
        "@small_gicp",
    ],
)

cc_library(
    name = "scan2map_alignment_core",
    srcs = ["global_alignment/scan2map/scan2map_alignment.cc"],
    hdrs = ["global_alignment/scan2map/scan2map_alignment.h"],
    deps = [
        ":scan2map_registration_core",
        "@eigen",
        "@local_config_pcl//:common",
    ],
)

cc_library(
    name = "scan2map_submap_relocalizer",
    srcs = ["global_alignment/scan2map/submap_relocalizer.cc"],
    hdrs = ["global_alignment/scan2map/submap_relocalizer.h"],
    deps = [
        ":scan2map_alignment_core",
        ":scan2map_registration_core",
        "@local_config_pcl//:filters",
    ],
)

cc_library(
    name = "scan2map_alignment_source",
    srcs = ["global_alignment/scan2map/scan2map_alignment_source.cc"],
    hdrs = ["global_alignment/scan2map/scan2map_alignment_source.h"],
    deps = [
        ":global_alignment_types",
        ":local_odometry_cc_proto",
        ":localization_config_cc_proto",
        ":scan2map_alignment_core",
        ":scan2map_sha256",
        ":scan2map_small_gicp_backend",
        ":scan2map_submap_relocalizer",
        ":scan2map_tiled_map",
        ":sliding_window_odom_buffer",
        "@eigen",
        "@local_config_pcl//:io",
    ],
)

cc_library(
    name = "global_alignment_kalman_filter",
    srcs = ["global_alignment/global_alignment_kalman_filter.cc"],
    hdrs = ["global_alignment/global_alignment_kalman_filter.h"],
    deps = [
        ":global_alignment_types",
        ":localization_config_cc_proto",
        ":localization_health_cc_proto",
        "@eigen",
    ],
)

cc_library(
    name = "global_alignment_manager",
    srcs = ["global_alignment/global_alignment_manager.cc"],
    hdrs = ["global_alignment/global_alignment_manager.h"],
    deps = [
        ":global_alignment_kalman_filter",
        ":global_alignment_types",
        ":local_odometry_cc_proto",
        ":localization_config_cc_proto",
        ":localization_health_cc_proto",
        ":rtk_alignment_source",
        ":scan2map_alignment_source",
        ":sdmap_alignment_source",
        ":sliding_window_odom_buffer",
        "@eigen",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:gnss_best_pose_cc_proto",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:gnss_cc_proto",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:heading_cc_proto",
    ],
)

# ---------------------------------------------------------------------------
# Unified Single-Process Cyber Component & Tools
# ---------------------------------------------------------------------------

cc_library(
    name = "localization_component_lib",
    srcs = ["localization_component.cc"],
    hdrs = ["localization_component.h"],
    deps = [
        ":chassis_wheel_adapter",
        ":fast_lio2_wheel_estimator",
        ":global_alignment_manager",
        ":local_odometry_cc_proto",
        ":localization_config_cc_proto",
        ":localization_health_cc_proto",
        ":sliding_window_odom_buffer",
        ":vanjee_imu_wire_cc_proto",
        "@core//cyber",
        "@eigen",
        "@wheelos_common//modules/common/vehicle_calibration:registry",
        "@wheelos_msgs//wheelos_msgs/chassis_msgs:chassis_cc_proto",
        "@wheelos_msgs//wheelos_msgs/localization_msgs:imu_cc_proto",
        "@wheelos_msgs//wheelos_msgs/localization_msgs:localization_cc_proto",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:gnss_best_pose_cc_proto",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:gnss_cc_proto",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:heading_cc_proto",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:imu_cc_proto",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:pointcloud_cc_proto",
        "@wheelos_msgs//wheelos_msgs/transform_msgs:transform_cc_proto",
        "@wheelos_transform//modules/transform:buffer",
        "@wheelos_transform//modules/transform:transform_broadcaster",
        "@wheelos_transform//modules/transform:transform_query",
    ],
    alwayslink = True,
)

cc_binary(
    name = "liblocalization_component.so",
    linkshared = True,
    linkstatic = False,
    deps = [":localization_component_lib"],
)

cc_binary(
    name = "scan2map_tile",
    srcs = ["global_alignment/scan2map/tools/scan2map_tile_main.cc"],
    deps = [":scan2map_tiled_map"],
)

cc_binary(
    name = "scan2map_replay",
    srcs = ["global_alignment/scan2map/tools/scan2map_replay_main.cc"],
    deps = [
        ":scan2map_alignment_core",
        ":scan2map_sha256",
        "@local_config_pcl//:io",
    ],
)

cc_binary(
    name = "odom_record_replay",
    srcs = ["tools/odom_record_replay_main.cc"],
    deps = [
        ":chassis_wheel_adapter",
        ":fast_lio2_wheel_estimator",
        ":sliding_window_odom_buffer",
        ":vanjee_imu_wire_cc_proto",
        "@core//cyber",
        "@core//cyber/record",
        "@eigen",
        "@wheelos_common//modules/common/configs:config_gflags",
        "@wheelos_common//modules/common/vehicle_state:vehicle_state_provider",
        "@wheelos_msgs//wheelos_msgs/chassis_msgs:chassis_cc_proto",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:imu_cc_proto",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:pointcloud_cc_proto",
    ],
)

# ---------------------------------------------------------------------------
# Unit & Contract Tests
# ---------------------------------------------------------------------------

cc_test(
    name = "fast_lio2_wheel_estimator_test",
    size = "small",
    srcs = ["odom/fast_lio2/fast_lio2_wheel_estimator_test.cc"],
    deps = [
        ":chassis_wheel_adapter",
        ":fast_lio2_wheel_estimator",
        "@com_google_googletest//:gtest_main",
    ],
)

cc_test(
    name = "sliding_window_odom_buffer_test",
    size = "small",
    srcs = ["odom/sliding_window_odom_buffer_test.cc"],
    deps = [
        ":odom_client",
        ":sliding_window_odom_buffer",
        "@com_google_googletest//:gtest_main",
        "@wheelos_common//modules/common/vehicle_state:vehicle_state_provider",
    ],
)

cc_test(
    name = "global_alignment_manager_test",
    size = "small",
    srcs = ["global_alignment/global_alignment_manager_test.cc"],
    deps = [
        ":global_alignment_manager",
        ":scan2map_sha256",
        "@com_google_googletest//:gtest_main",
        "@local_config_pcl//:io",
    ],
)

cc_test(
    name = "scan2map_alignment_test",
    size = "small",
    srcs = ["global_alignment/scan2map/scan2map_alignment_test.cc"],
    deps = [
        ":scan2map_alignment_core",
        ":scan2map_small_gicp_backend",
        "@com_google_googletest//:gtest_main",
    ],
)

cc_test(
    name = "submap_relocalizer_test",
    size = "small",
    srcs = ["global_alignment/scan2map/submap_relocalizer_test.cc"],
    deps = [
        ":scan2map_submap_relocalizer",
        "@com_google_googletest//:gtest_main",
    ],
)

cc_test(
    name = "tiled_map_test",
    size = "small",
    srcs = ["global_alignment/scan2map/tiled_map_test.cc"],
    deps = [
        ":scan2map_sha256",
        ":scan2map_tiled_map",
        "@com_google_googletest//:gtest_main",
        "@local_config_pcl//:io",
    ],
)

cc_test(
    name = "localization_component_test",
    size = "small",
    srcs = ["localization_component_test.cc"],
    data = [
        "conf/localization.pb.txt",
        "@core//cyber:cyber_conf",
    ],
    deps = [
        ":localization_component_lib",
        "@bazel_tools//tools/cpp/runfiles",
        "@com_google_googletest//:gtest_main",
    ],
)

filegroup(
    name = "runtime_data",
    srcs = [
        "conf/localization.pb.txt",
        "dag/localization.dag",
        "launch/localization.launch",
    ],
)

pkg_files(
    name = "package_files_data",
    srcs = [":runtime_data"],
    attributes = pkg_attributes(mode = "0644"),
    prefix = "localization",
    strip_prefix = strip_prefix.from_root("modules/localization"),
)

pkg_files(
    name = "package_files_libraries",
    srcs = [":liblocalization_component.so"],
    attributes = pkg_attributes(mode = "0755"),
    prefix = "localization/lib",
    strip_prefix = strip_prefix.from_root("modules/localization"),
)

pkg_filegroup(
    name = "package_files",
    srcs = [
        ":package_files_data",
        ":package_files_libraries",
    ],
)

pkg_install(
    name = "install_dir",
    srcs = [":package_files"],
    tags = ["manual"],
)
