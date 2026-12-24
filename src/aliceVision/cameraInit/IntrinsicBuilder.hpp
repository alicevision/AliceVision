// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/cameraInit/Resolved.hpp>
#include <aliceVision/cameraInit/focal/FocalOrigin.hpp>
#include <aliceVision/cameraInit/sensor/SensorOrigin.hpp>
#include <aliceVision/cameraInit/sensor/SensorSize.hpp>
#include <aliceVision/cameraInit/model/ModelChoice.hpp>
#include <aliceVision/cameraInit/distortion/DistortionOrigin.hpp>
#include <aliceVision/camera/IntrinsicBase.hpp>
#include <aliceVision/sfmData/View.hpp>

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace aliceVision {
namespace cameraInit {

/**
 * @brief User defaults used when building an intrinsic.
 */
struct BuilderDefaults
{
    double focalRatio = 1.0;
    double offsetX = 0.0;
    double offsetY = 0.0;
    camera::EInitMode providedInitMode = camera::EInitMode::UNKNOWN;
};

/**
 * @brief Pixel aspect ratio (vertical size of a pixel over the horizontal one): the metadata value if valid, else 1 / focalRatio.
 */
double pixelAspectRatio(const sfmData::View& view, const BuilderDefaults& defaults);

/**
 * @brief Initialization mode of the intrinsic from the origin of its sensor and focal.
 * Provided sensor and focal give providedInitMode; an Exif focal with a trusted sensor gives ESTIMATED; else UNKNOWN.
 */
camera::EInitMode initMode(ESensorOrigin sensorOrigin, const std::optional<Resolved<double, EFocalOrigin>>& focal, const BuilderDefaults& defaults);

/**
 * @brief Build the intrinsic from the resolved values. The pixel aspect ratio and the offset are kept as given.
 * @param[in] initMode the mode computed by initMode()
 */
std::shared_ptr<camera::IntrinsicBase> buildIntrinsic(const sfmData::View& view,
                                                      const SensorSize& sensor,
                                                      camera::EInitMode initMode,
                                                      const std::optional<Resolved<double, EFocalOrigin>>& focalMm,
                                                      const ModelChoice& model,
                                                      const Resolved<std::vector<double>, EDistortionOrigin>& distortion,
                                                      const std::string& serial,
                                                      const BuilderDefaults& defaults);

}  // namespace cameraInit
}  // namespace aliceVision
