// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0.

#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>

#include "google/protobuf/text_format.h"
#include "indoor_localization/indoor_cyber_node.h"

#include "proto/indoor_host_config.pb.h"

#include "cyber/cyber.h"

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "Usage: indoor_cyber_node CONFIG.pb.txt\n";
    return 2;
  }
  std::ifstream input(argv[1]);
  wheelos::indoor_localization::IndoorHostConfig config;
  if (!input || !google::protobuf::TextFormat::ParseFromString(
                    std::string(std::istreambuf_iterator<char>(input),
                                std::istreambuf_iterator<char>()),
                    &config)) {
    std::cerr << "Cannot parse indoor localization config: " << argv[1] << '\n';
    return 2;
  }
  if (!apollo::cyber::Init(argv[0])) {
    std::cerr << "Cyber initialization failed\n";
    return 1;
  }
  try {
    auto node = apollo::cyber::CreateNode("indoor_localization");
    indoor_localization::IndoorCyberNode matcher(node.get(), config);
    apollo::cyber::WaitForShutdown();
  } catch (const std::exception& exception) {
    AERROR << "Indoor localization startup failed: " << exception.what();
    apollo::cyber::AsyncShutdown();
    return 1;
  }
  return 0;
}
