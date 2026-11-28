// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0.

#pragma once

#include "openloc/localization/map/scan_to_map.h"

namespace indoor_localization {

namespace map = ::openloc::localization::map;

map::DiagnosticRegistrationFactory SmallGicpFactory(
    const map::ScanToMapConfig& config, int threads);

}  // namespace indoor_localization
