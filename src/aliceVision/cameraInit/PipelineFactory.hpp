// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/cameraInit/IntrinsicPipeline.hpp>
#include <aliceVision/camera/cameraCommon.hpp>
#include <aliceVision/lensCorrectionProfile/lcp.hpp>
#include <aliceVision/sensorDB/Datasheet.hpp>

#include <vector>

namespace aliceVision {
namespace cameraInit {

/**
 * @brief User options of the intrinsic initialization. Only PipelineFactory reads them.
 */
struct Options
{
    double defaultFocalLength = -1;
    double defaultFieldOfView = -1;
    double defaultFocalRatio = 1;
    double defaultOffsetX = 0;
    double defaultOffsetY = 0;
    camera::EINTRINSIC defaultCameraModel = camera::EINTRINSIC::UNKNOWN;
    camera::EDISTORTION defaultDistortionModel = camera::EDISTORTION::DISTORTION_NONE;
    EGroupCameraFallback groupCameraFallback = EGroupCameraFallback::FOLDER;
    double providedFocalMm = -1;      // KeyframeSelector only
    double providedSensorWidth = -1;  // KeyframeSelector only
    camera::EInitMode providedInitMode = camera::EInitMode::UNKNOWN;
};

/**
 * @brief Databases used by the sources (not owned, may be null).
 */
struct Databases
{
    const std::vector<sensorDB::Datasheet>* sensors = nullptr;
    LCPdatabase* lcp = nullptr;
};

class PipelineFactory
{
  public:
    /// Create the pipeline with only the sources enabled by the options and databases.
    static IntrinsicPipeline createIntrinsicPipeline(const Options& options, const Databases& databases);
};

}  // namespace cameraInit
}  // namespace aliceVision
