// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0 (the "License");

#include "modules/localization/global_alignment/utm_projector.h"

#include <cmath>
#include <string>

#include <proj.h>  // NOLINT(build/include_order)

namespace apollo::localization::global_alignment {
namespace {

constexpr double kPi = 3.14159265358979323846;

}  // namespace

UtmProjector::~UtmProjector() { Reset(); }

void UtmProjector::Reset() {
  if (proj_transform_ != nullptr) {
    proj_destroy(static_cast<PJ*>(proj_transform_));
    proj_transform_ = nullptr;
  }
  if (proj_ctx_ != nullptr) {
    proj_context_destroy(static_cast<PJ_CONTEXT*>(proj_ctx_));
    proj_ctx_ = nullptr;
  }
}

bool UtmProjector::Init(int utm_zone, bool northern_hemisphere,
                        double origin_easting_m, double origin_northing_m,
                        std::string* error) {
  Reset();
  if (utm_zone < 1 || utm_zone > 60 || !std::isfinite(origin_easting_m) ||
      !std::isfinite(origin_northing_m)) {
    if (error != nullptr) *error = "invalid UTM zone or local origin";
    return false;
  }
  PJ_CONTEXT* ctx = proj_context_create();
  if (ctx == nullptr) {
    if (error != nullptr) *error = "failed to create PROJ context";
    return false;
  }
  const std::string pipeline =
      "+proj=utm +ellps=WGS84 +zone=" + std::to_string(utm_zone) +
      (northern_hemisphere ? "" : " +south");
  PJ* pj = proj_create(ctx, pipeline.c_str());
  if (pj == nullptr) {
    proj_context_destroy(ctx);
    if (error != nullptr) *error = "failed to create PROJ UTM transform";
    return false;
  }
  origin_easting_m_ = origin_easting_m;
  origin_northing_m_ = origin_northing_m;
  proj_ctx_ = ctx;
  proj_transform_ = pj;
  if (error != nullptr) error->clear();
  return true;
}

bool UtmProjector::ProjectWgs84ToLocal(double lat_deg, double lon_deg,
                                       double* easting_m,
                                       double* northing_m) const {
  if (proj_transform_ == nullptr || easting_m == nullptr ||
      northing_m == nullptr || !std::isfinite(lat_deg) ||
      !std::isfinite(lon_deg) || lat_deg < -80.0 || lat_deg > 84.0) {
    return false;
  }
  auto* pj = static_cast<PJ*>(proj_transform_);
  proj_errno_reset(pj);
  const PJ_COORD out = proj_trans(
      pj, PJ_FWD,
      proj_coord(lon_deg * kPi / 180.0, lat_deg * kPi / 180.0, 0.0, 0.0));
  if (proj_errno(pj) != 0 || !std::isfinite(out.xy.x) ||
      !std::isfinite(out.xy.y)) {
    return false;
  }
  *easting_m = out.xy.x - origin_easting_m_;
  *northing_m = out.xy.y - origin_northing_m_;
  return true;
}

}  // namespace apollo::localization::global_alignment
