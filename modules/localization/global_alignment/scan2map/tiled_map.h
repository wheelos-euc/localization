// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0.

#pragma once

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>

#include "modules/localization/global_alignment/scan2map/core/scan_to_map.h"

namespace apollo::localization::scan2map {

namespace tile_map = ::openloc::localization::map;

bool BuildTiledMap(const std::string& pcd_path, const std::string& output_dir,
                   double cell_size_m, double overview_voxel_size_m,
                   std::string* error);

class TiledMap {
 public:
  using Key = std::pair<int64_t, int64_t>;
  enum class Status { kLoading, kReady, kUnavailable };
  struct Result {
    Status status = Status::kLoading;
    Key key;
    tile_map::PointCloud::ConstPtr cloud;
    std::string detail;
  };

  TiledMap(const std::string& manifest_path, const std::string& manifest_sha256,
           size_t maximum_snapshot_points);
  ~TiledMap();
  TiledMap(const TiledMap&) = delete;
  TiledMap& operator=(const TiledMap&) = delete;

  double cell_size_m() const { return cell_size_m_; }
  const std::string& overview_sha256() const { return overview_sha256_; }
  Result Request(double x_m, double y_m);

 private:
  struct Entry {
    size_t points = 0;
    std::string sha256;
  };

  void Run();
  Result Load(const Key& key);

  std::string directory_;
  std::string overview_sha256_;
  double cell_size_m_ = 0.0;
  size_t maximum_snapshot_points_ = 0;
  std::map<Key, Entry> entries_;
  std::map<Key, tile_map::PointCloud::ConstPtr> cache_;
  std::mutex mutex_;
  std::condition_variable changed_;
  std::optional<Key> desired_;
  std::optional<Key> work_;
  Result result_;
  bool has_result_ = false;
  bool stopping_ = false;
  std::thread worker_;
};

}  // namespace apollo::localization::scan2map
