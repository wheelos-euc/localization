// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#pragma once

#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "modules/localization/proto/local_odometry.pb.h"
#include "modules/localization/proto/localization_config.pb.h"
#include "modules/localization/proto/localization_health.pb.h"
#include "wheelos_msgs/sensor_msgs/gnss_best_pose.pb.h"
#include "wheelos_msgs/sensor_msgs/gnss.pb.h"
#include "wheelos_msgs/sensor_msgs/heading.pb.h"

#include "modules/localization/global_alignment/global_alignment_kalman_filter.h"
#include "modules/localization/global_alignment/global_alignment_types.h"
#include "modules/localization/global_alignment/rtk_alignment_source.h"
#include "modules/localization/global_alignment/scan2map/scan2map_alignment_source.h"
#include "modules/localization/global_alignment/sdmap_alignment_source.h"
#include "modules/localization/odom/sliding_window_odom_buffer.h"

namespace apollo::localization::global_alignment {

// Read-only bypass coordinator uniting RTK, Scan2Map, and SDMapMatch sources
// into one GlobalAlignment output stream (T_odom2d_from_global &
// T_global_from_odom2d) via priority + freshness holdover + jump detection.
// Never mutates, resets, or feeds back into ODOM.
class GlobalAlignmentManager {
 public:
  GlobalAlignmentManager() = default;

  bool Init(const local_odom::GlobalAlignmentConfig& config,
            const std::string& odom_frame, const std::string& base_frame,
            bool diagnostic_only, std::string* error,
            scan2map::map::DiagnosticRegistrationFactory scan2map_factory = {});

  void SetSdMapRoadSegments(std::vector<SdMapRoadSegment> segments);
  bool SubmitScan2MapManualSeed(int64_t timestamp_ns,
                                const std::string& clock_domain,
                                const Eigen::Isometry3d& map_from_base);

  void UpdateHeading(const apollo::drivers::gnss::Heading& heading);
  // Returns true if this event supplements the current GNSS health epoch.
  bool UpdateGnssDiagnostics(const apollo::drivers::gnss::GnssDiagnostics& msg);

  GlobalAlignmentEstimate ProcessGnss(
      const apollo::drivers::gnss::GnssBestPose& gnss,
      const local_odom::SlidingWindowOdomBuffer& odom_buffer);

  GlobalAlignmentEstimate ProcessScan(
      const local_odom::OdomSample& odom_at_scan,
      const scan2map::map::PointCloud::ConstPtr& deskewed_scan_base,
      uint64_t scan_sequence, const std::string& clock_domain,
      const local_odom::SlidingWindowOdomBuffer& odom_buffer,
      local_odom::Scan2MapDiagnostic* diagnostic_out);

  GlobalAlignmentEstimate CurrentEstimate(
      int64_t reference_time_ns,
      const local_odom::SlidingWindowOdomBuffer& odom_buffer);

  apollo::localization::GlobalAlignmentHealth GetHealth(int64_t now_ns) const;
  apollo::localization::GnssHealth GetGnssHealth() const;

  bool enabled() const { return config_.enabled(); }
  bool rtk_enabled() const { return rtk_.enabled(); }
  bool sdmap_enabled() const { return sdmap_.enabled(); }
  bool scan2map_enabled() const { return scan2map_.enabled(); }
  bool kalman_enabled() const {
    return config_.kalman().enable_kalman_fusion();
  }
  void Reset();

 private:
  GlobalAlignmentEstimate SelectBestLocked(
      int64_t reference_time_ns,
      const local_odom::SlidingWindowOdomBuffer& odom_buffer,
      const std::vector<GlobalAlignmentEstimate>& fresh_observations);

  local_odom::GlobalAlignmentConfig config_;
  std::string odom_frame_ = "odom_2d";
  bool diagnostic_only_ = true;
  std::vector<local_odom::GlobalAlignmentSourceType> priority_order_;

  RtkAlignmentSource rtk_;
  SdMapAlignmentSource sdmap_;
  Scan2MapAlignmentSource scan2map_;
  GlobalAlignmentKalmanFilter kf_;

  mutable std::mutex mutex_;
  std::map<local_odom::GlobalAlignmentSourceType, GlobalAlignmentEstimate>
      latest_by_source_;
  bool has_last_selected_ = false;
  GlobalAlignmentEstimate last_selected_;
  bool sdmap_corridor_consistent_ = true;
  int64_t last_sdmap_eval_ns_ = 0;
  std::map<int64_t, std::map<int, apollo::drivers::gnss::GnssDiagnostics>>
      driver_diagnostics_;
};

}  // namespace apollo::localization::global_alignment
