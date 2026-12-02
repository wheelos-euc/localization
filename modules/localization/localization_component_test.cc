// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#include "modules/localization/localization_component.h"

#include <memory>
#include <string>

#include "gtest/gtest.h"

#include "tools/cpp/runfiles/runfiles.h"

#include "cyber/common/file.h"
#include "cyber/cyber.h"

namespace apollo::localization::local_odom {
namespace {

TEST(LocalizationComponent, TemplateConfigParsesAndFailsDeploymentGate) {
  std::string error;
  std::unique_ptr<bazel::tools::cpp::runfiles::Runfiles> runfiles(
      bazel::tools::cpp::runfiles::Runfiles::CreateForTest(
          BAZEL_CURRENT_REPOSITORY, &error));
  ASSERT_NE(runfiles, nullptr) << error;
  const std::string cfg_path = runfiles->Rlocation(
      "wheelos_localization/modules/localization/conf/localization.pb.txt");

  LocalizationConfig parsed;
  ASSERT_TRUE(cyber::common::GetProtoFromFile(cfg_path, &parsed));
  EXPECT_FALSE(parsed.deployment_configured());
  EXPECT_FALSE(parsed.global_alignment().enabled());
  EXPECT_EQ(parsed.global_alignment().source_priority_size(), 3);

  ASSERT_TRUE(cyber::Init("localization_component_template_test"));
  {
    auto component = std::make_shared<LocalizationComponent>();
    cyber::proto::ComponentConfig config;
    config.set_name("localization");
    config.set_config_file_path(cfg_path);
    EXPECT_FALSE(component->Initialize(config));
  }
  cyber::Clear();
}

}  // namespace
}  // namespace apollo::localization::local_odom
