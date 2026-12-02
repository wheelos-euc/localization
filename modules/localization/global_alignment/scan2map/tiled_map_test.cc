// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0.

#include "modules/localization/global_alignment/scan2map/tiled_map.h"

#include <chrono>
#include <filesystem>  // NOLINT(build/c++17)
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "gtest/gtest.h"

#include "pcl/io/pcd_io.h"

#include "modules/localization/global_alignment/scan2map/sha256.h"

namespace apollo::localization::scan2map {
namespace {

namespace fs = std::filesystem;

class TileMapTest : public ::testing::Test {
 protected:
  void SetUp() override {
    directory_ =
        fs::temp_directory_path() /
        ("indoor_tiles_" +
         std::to_string(
             std::chrono::steady_clock::now().time_since_epoch().count()));
    ASSERT_TRUE(fs::create_directory(directory_));
    tile_map::PointCloud cloud;
    for (double x : {-0.1, 0.0, 49.9, 50.0, 100.0, 200.0})
      cloud.emplace_back(x, 0, 0);
    ASSERT_EQ(
        pcl::io::savePCDFileBinary((directory_ / "map.pcd").string(), cloud),
        0);
    std::string error;
    ASSERT_TRUE(BuildTiledMap((directory_ / "map.pcd").string(),
                              (directory_ / "tiles").string(), 50.0, 0.1,
                              &error))
        << error;
  }

  void TearDown() override {
    std::error_code error;
    fs::remove_all(directory_, error);
  }

  TiledMap::Result Wait(TiledMap* map, double x) {
    TiledMap::Result result;
    for (int i = 0; i < 500; ++i) {
      result = map->Request(x, 0);
      if (result.status != TiledMap::Status::kLoading) return result;
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return result;
  }

  std::unique_ptr<TiledMap> Open(size_t maximum_points = 100) {
    const auto manifest = (directory_ / "tiles/manifest.txt").string();
    return std::make_unique<TiledMap>(manifest, Sha256File(manifest),
                                      maximum_points);
  }

  fs::path directory_;
};

TEST_F(TileMapTest, UsesFloorAcrossBoundariesAndLoadsOnlyNeighboringTiles) {
  auto map = Open();
  EXPECT_EQ(map->cell_size_m(), 50.0);
  auto result = Wait(map.get(), -0.1);
  ASSERT_EQ(result.status, TiledMap::Status::kReady) << result.detail;
  EXPECT_EQ(result.key.first, -1);
  ASSERT_EQ(result.cloud->size(), 3);
  result = Wait(map.get(), 50.0);
  ASSERT_EQ(result.status, TiledMap::Status::kReady) << result.detail;
  EXPECT_EQ(result.key.first, 1);
  EXPECT_EQ(result.cloud->size(), 4);
  result = Wait(map.get(), 1000.0);
  EXPECT_EQ(result.status, TiledMap::Status::kUnavailable);
  EXPECT_EQ(result.detail, "no map coverage for cell");
  EXPECT_THROW(map->Request(std::numeric_limits<double>::quiet_NaN(), 0),
               std::invalid_argument);
}

TEST_F(TileMapTest, RejectsCorruptionAndSnapshotOverflow) {
  const auto manifest = (directory_ / "tiles/manifest.txt").string();
  EXPECT_THROW(TiledMap(manifest, std::string(64, '0'), 100),
               std::invalid_argument);
  auto limited = Open(2);
  const auto overflow = Wait(limited.get(), 0);
  EXPECT_EQ(overflow.status, TiledMap::Status::kUnavailable);
  EXPECT_EQ(overflow.detail, "tile snapshot exceeds point limit");
  auto corrupted = Open();
  std::ofstream file(directory_ / "tiles/tile_4_0.pcd",
                     std::ios::binary | std::ios::app);
  file << "corrupt";
  file.close();
  const auto invalid = Wait(corrupted.get(), 200);
  EXPECT_EQ(invalid.status, TiledMap::Status::kUnavailable);
  EXPECT_EQ(invalid.detail, "tile missing or SHA-256 mismatch");
  std::string error;
  EXPECT_FALSE(BuildTiledMap((directory_ / "map.pcd").string(),
                             (directory_ / "tiles").string(), 50.0, 0.1,
                             &error));
}

}  // namespace
}  // namespace apollo::localization::scan2map
