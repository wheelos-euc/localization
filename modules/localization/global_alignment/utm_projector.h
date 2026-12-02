// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#pragma once

#include <string>

namespace apollo::localization::global_alignment {

// Lightweight RAII wrapper around PROJ WGS84 -> local UTM projection.
class UtmProjector {
 public:
  UtmProjector() = default;
  ~UtmProjector();

  UtmProjector(const UtmProjector&) = delete;
  UtmProjector& operator=(const UtmProjector&) = delete;

  bool Init(int utm_zone, bool northern_hemisphere, double origin_easting_m,
            double origin_northing_m, std::string* error);

  bool ProjectWgs84ToLocal(double lat_deg, double lon_deg, double* easting_m,
                           double* northing_m) const;

  bool initialized() const { return proj_transform_ != nullptr; }

 private:
  void Reset();

  double origin_easting_m_ = 0.0;
  double origin_northing_m_ = 0.0;
  void* proj_ctx_ = nullptr;
  void* proj_transform_ = nullptr;
};

}  // namespace apollo::localization::global_alignment
