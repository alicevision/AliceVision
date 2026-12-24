// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/cameraInit/IntrinsicBuilder.hpp>
#include <aliceVision/types.hpp>

namespace aliceVision {
namespace cameraInit {

/**
 * @brief Intrinsic id: views with the same key share the same intrinsic.
 */
IndexT groupingKey(const sfmData::View& view,
                   const SensorSize& sensor,
                   const std::optional<Resolved<double, EFocalOrigin>>& focalMm,
                   const ModelChoice& model,
                   const std::vector<double>& distortion,
                   const std::string& serial,
                   camera::EInitMode initMode,
                   const BuilderDefaults& defaults);

}  // namespace cameraInit
}  // namespace aliceVision
