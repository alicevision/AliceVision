// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/cameraInit/IntrinsicPipeline.hpp>
#include <aliceVision/sfmData/View.hpp>

#include <cstddef>
#include <string>
#include <vector>

namespace aliceVision {
namespace cameraInit {

/**
 * @brief Counts and grouped warnings computed from the per-view intrinsic results, after the resolution of all views.
 * Index i of the views and of the results is the same view. Results with existingKept are skipped by every warning.
 */
struct Report
{
    struct Counts
    {
        std::size_t initialized = 0;  // focal resolved or existing intrinsic kept
        std::size_t noMetadata = 0;
        std::size_t lcpGeometry = 0;
        std::size_t lcpVignetting = 0;
        std::size_t lcpChromatic = 0;
    };

    static std::size_t initializedViewCount(const std::vector<IntrinsicResult>& results);

    static Counts counts(const std::vector<const sfmData::View*>& views, const std::vector<IntrinsicResult>& results);

    /// True if the Exif PixelX/YDimension is valid and differs from the image size (also after a swap).
    static bool isResized(const sfmData::View& view);

    /// One grouped message (warning level, or debug level if warning is false).
    struct Message
    {
        bool warning;
        std::string text;
    };

    /// Builds the grouped messages: no metadata, missing device UID, unsure and unknown sensors, 35mm init, resized images.
    static std::vector<Message> warningMessages(const std::vector<const sfmData::View*>& views, const std::vector<IntrinsicResult>& results);

    /// Logs the grouped warnings: no metadata, missing device UID, unsure and unknown sensors, 35mm init, resized images.
    static void logWarnings(const std::vector<const sfmData::View*>& views, const std::vector<IntrinsicResult>& results);
};

}  // namespace cameraInit
}  // namespace aliceVision
