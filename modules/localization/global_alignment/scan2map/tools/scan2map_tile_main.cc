// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0.

#include <iostream>
#include <stdexcept>
#include <string>

#include "modules/localization/global_alignment/scan2map/tiled_map.h"

int main(int argc, char** argv) {
  if (argc != 5) {
    std::cerr << "Usage: scan2map_tile INPUT.pcd OUTPUT_DIRECTORY "
                 "CELL_SIZE_M OVERVIEW_VOXEL_M\n";
    return 2;
  }
  try {
    size_t consumed = 0;
    const double cell_size = std::stod(argv[3], &consumed);
    if (consumed != std::string(argv[3]).size())
      throw std::invalid_argument("invalid cell size");
    const double overview_voxel_size = std::stod(argv[4], &consumed);
    if (consumed != std::string(argv[4]).size())
      throw std::invalid_argument("invalid overview voxel size");
    std::string error;
    if (!apollo::localization::scan2map::BuildTiledMap(
            argv[1], argv[2], cell_size, overview_voxel_size, &error))
      throw std::runtime_error(error);
    std::cout << "Wrote " << argv[2] << "/manifest.txt\n";
    return 0;
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
