// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0.

#pragma once

#include "modules/localization/global_alignment/scan2map/core/scan_to_map.h"

namespace apollo::localization::scan2map {

namespace map = ::openloc::localization::map;

map::DiagnosticRegistrationFactory SmallGicpFactory(
    const map::ScanToMapConfig& config, int threads);

}  // namespace apollo::localization::scan2map
