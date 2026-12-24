// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <optional>

namespace aliceVision {
namespace cameraInit {

/**
 * @brief Sensor size in mm. The width is the long side; the height is optional.
 */
struct SensorSize
{
    double width;
    std::optional<double> height;
};

}  // namespace cameraInit
}  // namespace aliceVision
