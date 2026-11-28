load("@com_google_protobuf//bazel:cc_proto_library.bzl", "cc_proto_library")
load("@com_google_protobuf//bazel:proto_library.bzl", "proto_library")
load("@rules_cc//cc:defs.bzl", "cc_binary", "cc_library", "cc_test")

proto_library(
    name = "indoor_host_config_proto",
    srcs = ["proto/indoor_host_config.proto"],
    strip_import_prefix = "",
)

cc_proto_library(
    name = "indoor_host_config_cc_proto",
    deps = [":indoor_host_config_proto"],
)

proto_library(
    name = "indoor_localization_diagnostic_proto",
    srcs = ["proto/indoor_localization_diagnostic.proto"],
    strip_import_prefix = "",
)

cc_proto_library(
    name = "indoor_localization_diagnostic_cc_proto",
    deps = [":indoor_localization_diagnostic_proto"],
)

cc_library(
    name = "indoor_sha256",
    srcs = ["src/sha256.cc"],
    hdrs = ["include/indoor_localization/sha256.h"],
    includes = ["include"],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "tiled_map",
    srcs = ["src/tiled_map.cc"],
    hdrs = ["include/indoor_localization/tiled_map.h"],
    includes = ["include"],
    deps = [
        ":indoor_sha256",
        "//modules/localization/openloc:scan_to_map",
        "@local_config_pcl//:filters",
        "@local_config_pcl//:io",
    ],
)

cc_binary(
    name = "indoor_map_tile",
    srcs = ["tools/indoor_map_tile.cc"],
    deps = [":tiled_map"],
)

cc_test(
    name = "tiled_map_test",
    srcs = ["tests/tiled_map_test.cc"],
    deps = [
        ":indoor_sha256",
        ":tiled_map",
        "@com_google_googletest//:gtest_main",
        "@local_config_pcl//:io",
    ],
)

cc_library(
    name = "small_gicp_backend",
    srcs = ["src/small_gicp_backend.cc"],
    hdrs = ["include/indoor_localization/small_gicp_backend.h"],
    copts = ["-fopenmp"],
    includes = ["include"],
    linkopts = ["-fopenmp"],
    deps = [
        "//modules/localization/openloc:scan_to_map",
        "@small_gicp",
    ],
)

cc_library(
    name = "indoor_alignment",
    srcs = ["src/indoor_alignment.cc"],
    hdrs = ["include/indoor_localization/indoor_alignment.h"],
    includes = ["include"],
    visibility = ["//visibility:public"],
    deps = [
        "//modules/localization/openloc:diagnostic_regional_search",
        "//modules/localization/openloc:scan_to_map",
        "@eigen",
        "@local_config_pcl//:common",
    ],
)

cc_library(
    name = "submap_relocalizer",
    srcs = ["src/submap_relocalizer.cc"],
    hdrs = ["include/indoor_localization/submap_relocalizer.h"],
    includes = ["include"],
    deps = [
        ":indoor_alignment",
        "//modules/localization/openloc:likelihood_field",
        "//modules/localization/openloc:scan_to_map",
        "@local_config_pcl//:filters",
    ],
)

cc_test(
    name = "submap_relocalizer_test",
    srcs = ["tests/submap_relocalizer_test.cc"],
    deps = [
        ":submap_relocalizer",
        "@com_google_googletest//:gtest_main",
    ],
)

cc_test(
    name = "indoor_alignment_test",
    srcs = ["tests/indoor_alignment_test.cc"],
    deps = [
        ":indoor_alignment",
        ":small_gicp_backend",
        "@com_google_googletest//:gtest_main",
    ],
)

cc_test(
    name = "indoor_cyber_node_test",
    srcs = ["tests/indoor_cyber_node_test.cc"],
    deps = [
        ":indoor_cyber_adapter",
        ":tiled_map",
        "@com_google_googletest//:gtest_main",
        "@core//cyber",
        "@local_config_pcl//:io",
    ],
)

cc_binary(
    name = "indoor_map_replay",
    srcs = ["tools/indoor_map_replay.cc"],
    deps = [
        ":indoor_alignment",
        ":indoor_sha256",
        "@local_config_pcl//:io",
    ],
)

cc_library(
    name = "indoor_cyber_adapter",
    srcs = ["src/indoor_cyber_node.cc"],
    hdrs = ["include/indoor_localization/indoor_cyber_node.h"],
    includes = ["include"],
    deps = [
        ":indoor_alignment",
        ":indoor_host_config_cc_proto",
        ":indoor_localization_diagnostic_cc_proto",
        ":indoor_sha256",
        ":small_gicp_backend",
        ":submap_relocalizer",
        ":tiled_map",
        "@core//cyber",
        "@local_config_pcl//:io",
        "@wheelos_msgs//wheelos_msgs/localization_msgs:localization_cc_proto",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:pointcloud_cc_proto",
        "@wheelos_msgs//wheelos_msgs/transform_msgs:transform_cc_proto",
    ],
)

cc_binary(
    name = "indoor_cyber_node",
    srcs = ["tools/indoor_cyber_node_main.cc"],
    deps = [
        ":indoor_cyber_adapter",
        "@com_google_protobuf//:protobuf",
        "@core//cyber",
    ],
)
