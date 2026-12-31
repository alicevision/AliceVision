// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/cameraInit/PipelineFactory.hpp>
#include <aliceVision/image/io.hpp>
#include <aliceVision/sfmData/SfMData.hpp>

#include <string>

namespace aliceVision {
namespace cameraInit {

/**
 * @brief Parameters of the cameraInit processing of a list of views.
 */
struct SfMDataInitParams
{
    Options options;
    std::string sensorDatabasePath;  // empty: ALICEVISION_SENSOR_DB, then the installed database
    std::string lensCorrectionProfileInfo;
    bool lensCorrectionProfileSearchIgnoreCameraModel = true;
    std::string colorProfileDatabaseDirPath;
    image::ERawColorInterpretation rawColorInterpretation = image::ERawColorInterpretation::LibRawWhiteBalancing;
    bool errorOnMissingColorProfile = true;
    bool allowSingleView = false;
    bool isSequence = false;
};

/**
 * @brief Complete the views of an SfMData as aliceVision_cameraInit does:
 * rigs, frame ids, multi-exposure / photometric stereo pose groups, raw color metadata (DCP),
 * intrinsics (sensor database, LCP), image group. Logs the cameraInit report.
 * @return false on error (the error is logged)
 */
bool initializeSfMData(sfmData::SfMData& sfmData, const SfMDataInitParams& params);

}  // namespace cameraInit
}  // namespace aliceVision
