// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0.

#include "modules/localization/global_alignment/scan2map/tiled_map.h"

#include <cmath>
#include <filesystem>  // NOLINT(build/c++17)
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

#include "pcl/filters/voxel_grid.h"
#include "pcl/io/pcd_io.h"

#include "modules/localization/global_alignment/scan2map/sha256.h"

namespace apollo::localization::scan2map {
namespace {

namespace fs = std::filesystem;
constexpr size_t kMaxEntries = 100000;
constexpr size_t kMaxPoints = 2000000;

bool ValidHash(const std::string& hash) {
  return hash.size() == 64 &&
         hash.find_first_not_of("0123456789abcdef") == std::string::npos;
}

TiledMap::Key Cell(double x, double y, double size) {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(size) ||
      size <= 0.0 || std::abs(x / size) > 1e9 || std::abs(y / size) > 1e9)
    throw std::invalid_argument("tile position or cell size is invalid");
  return {static_cast<int64_t>(std::floor(x / size)),
          static_cast<int64_t>(std::floor(y / size))};
}

std::string TileName(const TiledMap::Key& key) {
  return "tile_" + std::to_string(key.first) + "_" +
         std::to_string(key.second) + ".pcd";
}

bool Finite(const pcl::PointXYZ& point) {
  return std::isfinite(point.x) && std::isfinite(point.y) &&
         std::isfinite(point.z);
}

bool RegularFile(const fs::path& path) {
  std::error_code error;
  return fs::is_regular_file(fs::symlink_status(path, error)) && !error;
}

}  // namespace

bool BuildTiledMap(const std::string& pcd_path, const std::string& output_dir,
                   double cell_size_m, double overview_voxel_size_m,
                   std::string* error) {
  try {
    if (!std::isfinite(cell_size_m) || cell_size_m <= 0.0 ||
        cell_size_m > 1000000.0 || !std::isfinite(overview_voxel_size_m) ||
        overview_voxel_size_m <= 0.0 || overview_voxel_size_m > cell_size_m ||
        !RegularFile(pcd_path))
      throw std::invalid_argument("invalid source PCD or tile size");
    const auto source_hash = Sha256File(pcd_path);
    auto cloud = std::make_shared<tile_map::PointCloud>();
    if (pcl::io::loadPCDFile(pcd_path, *cloud) < 0 || cloud->empty() ||
        cloud->size() > 100000000)
      throw std::runtime_error("source PCD is empty, invalid or too large");
    if (Sha256File(pcd_path) != source_hash)
      throw std::runtime_error("source PCD changed while reading");
    std::map<TiledMap::Key, tile_map::PointCloud::Ptr> tiles;
    for (const auto& point : *cloud) {
      if (!Finite(point))
        throw std::runtime_error("source PCD has non-finite points");
      const auto key = Cell(point.x, point.y, cell_size_m);
      auto& tile = tiles[key];
      if (!tile) tile = std::make_shared<tile_map::PointCloud>();
      tile->push_back(point);
      if (tile->size() > kMaxPoints || tiles.size() > kMaxEntries)
        throw std::runtime_error("source exceeds tile limits");
    }
    if (!fs::create_directory(output_dir))
      throw std::runtime_error("output tile directory already exists");
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(cloud);
    const float leaf = static_cast<float>(overview_voxel_size_m);
    voxel.setLeafSize(leaf, leaf, leaf);
    tile_map::PointCloud overview;
    voxel.filter(overview);
    if (overview.empty() || overview.size() > kMaxPoints)
      throw std::runtime_error("overview map is empty or exceeds point limit");
    const auto overview_path = fs::path(output_dir) / "overview.pcd";
    if (pcl::io::savePCDFileBinary(overview_path.string(), overview) != 0)
      throw std::runtime_error("failed to write overview PCD");
    std::ostringstream manifest;
    manifest << "indoor_tiles_v1\ncell_size_m " << std::setprecision(17)
             << cell_size_m << "\nsource_sha256 " << source_hash
             << "\noverview_sha256 " << Sha256File(overview_path.string())
             << "\n";
    for (const auto& [key, tile] : tiles) {
      const auto path = fs::path(output_dir) / TileName(key);
      if (pcl::io::savePCDFileBinary(path.string(), *tile) != 0)
        throw std::runtime_error("failed to write tile PCD");
      manifest << "tile " << key.first << ' ' << key.second << ' '
               << tile->size() << ' ' << Sha256File(path.string()) << '\n';
    }
    std::ofstream file(fs::path(output_dir) / "manifest.txt", std::ios::binary);
    file << manifest.str();
    file.close();
    if (!file) throw std::runtime_error("failed to write tile manifest");
    if (error) error->clear();
    return true;
  } catch (const std::exception& exception) {
    if (error) *error = exception.what();
    return false;
  }
}

TiledMap::TiledMap(const std::string& manifest_path,
                   const std::string& manifest_sha256,
                   size_t maximum_snapshot_points)
    : directory_(fs::path(manifest_path).parent_path().string()),
      maximum_snapshot_points_(maximum_snapshot_points) {
  if (!ValidHash(manifest_sha256) || !RegularFile(manifest_path) ||
      fs::file_size(manifest_path) > 16 * 1024 * 1024 ||
      maximum_snapshot_points_ == 0 || maximum_snapshot_points_ > kMaxPoints ||
      Sha256File(manifest_path) != manifest_sha256)
    throw std::invalid_argument("tile manifest identity or limit is invalid");
  std::ifstream file(manifest_path);
  std::string line, name, source_hash, extra;
  if (!std::getline(file, line) || line != "indoor_tiles_v1" ||
      !std::getline(file, line))
    throw std::invalid_argument("invalid tile manifest header");
  {
    std::istringstream row(line);
    if (!(row >> name >> cell_size_m_) || name != "cell_size_m" ||
        (row >> extra) || !std::isfinite(cell_size_m_) || cell_size_m_ <= 0.0 ||
        cell_size_m_ > 1000000.0)
      throw std::invalid_argument("invalid tile cell size");
  }
  if (!std::getline(file, line))
    throw std::invalid_argument("missing tile source identity");
  {
    std::istringstream row(line);
    if (!(row >> name >> source_hash) || name != "source_sha256" ||
        !ValidHash(source_hash) || (row >> extra))
      throw std::invalid_argument("invalid tile source identity");
  }
  if (!std::getline(file, line))
    throw std::invalid_argument("missing overview identity");
  {
    std::istringstream row(line);
    if (!(row >> name >> overview_sha256_) || name != "overview_sha256" ||
        !ValidHash(overview_sha256_) || (row >> extra))
      throw std::invalid_argument("invalid overview identity");
  }
  while (std::getline(file, line)) {
    std::istringstream row(line);
    Key key;
    Entry entry;
    if (!(row >> name >> key.first >> key.second >> entry.points >>
          entry.sha256) ||
        name != "tile" || (row >> extra) || key.first < -1000000001LL ||
        key.first > 1000000001LL || key.second < -1000000001LL ||
        key.second > 1000000001LL || entry.points == 0 ||
        entry.points > kMaxPoints || !ValidHash(entry.sha256) ||
        !entries_.emplace(key, entry).second || entries_.size() > kMaxEntries)
      throw std::invalid_argument("invalid tile manifest entry");
  }
  if (!file.eof() || entries_.empty() ||
      Sha256File(manifest_path) != manifest_sha256)
    throw std::invalid_argument("tile manifest changed or has no entries");
  worker_ = std::thread(&TiledMap::Run, this);
}

TiledMap::~TiledMap() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  changed_.notify_one();
  if (worker_.joinable()) worker_.join();
}

TiledMap::Result TiledMap::Request(double x_m, double y_m) {
  const auto key = Cell(x_m, y_m, cell_size_m_);
  std::lock_guard<std::mutex> lock(mutex_);
  if (!desired_ || *desired_ != key) {
    desired_ = key;
    work_ = key;
    changed_.notify_one();
  }
  if (has_result_ && result_.key == key) return result_;
  Result pending;
  pending.key = key;
  pending.detail = "tile snapshot is loading";
  return pending;
}

void TiledMap::Run() {
  for (;;) {
    Key key;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      changed_.wait(lock, [this] { return stopping_ || work_.has_value(); });
      if (stopping_) return;
      key = *work_;
      work_.reset();
    }
    Result result = Load(key);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (desired_ && *desired_ == key) {
        result_ = std::move(result);
        has_result_ = true;
      }
    }
  }
}

TiledMap::Result TiledMap::Load(const Key& key) {
  Result result;
  result.key = key;
  result.status = Status::kUnavailable;
  try {
    for (auto it = cache_.begin(); it != cache_.end();) {
      if (std::abs(it->first.first - key.first) > 1 ||
          std::abs(it->first.second - key.second) > 1)
        it = cache_.erase(it);
      else
        ++it;
    }
    auto snapshot = std::make_shared<tile_map::PointCloud>();
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        const Key tile_key{key.first + dx, key.second + dy};
        const auto entry = entries_.find(tile_key);
        if (entry == entries_.end()) continue;
        if (entry->second.points > maximum_snapshot_points_ - snapshot->size())
          throw std::runtime_error("tile snapshot exceeds point limit");
        auto found = cache_.find(tile_key);
        if (found == cache_.end()) {
          const auto path = fs::path(directory_) / TileName(tile_key);
          if (!RegularFile(path) ||
              Sha256File(path.string()) != entry->second.sha256)
            throw std::runtime_error("tile missing or SHA-256 mismatch");
          auto cloud = std::make_shared<tile_map::PointCloud>();
          if (pcl::io::loadPCDFile(path.string(), *cloud) < 0 ||
              cloud->size() != entry->second.points ||
              Sha256File(path.string()) != entry->second.sha256)
            throw std::runtime_error("tile changed or failed to load");
          for (const auto& point : *cloud) {
            if (!Finite(point) ||
                Cell(point.x, point.y, cell_size_m_) != tile_key)
              throw std::runtime_error(
                  "tile contains invalid or misplaced point");
          }
          found = cache_.emplace(tile_key, std::move(cloud)).first;
        }
        *snapshot += *found->second;
      }
    }
    if (snapshot->empty()) throw std::runtime_error("no map coverage for cell");
    result.status = Status::kReady;
    result.cloud = std::move(snapshot);
  } catch (const std::exception& exception) {
    result.detail = exception.what();
  }
  return result;
}

}  // namespace apollo::localization::scan2map
