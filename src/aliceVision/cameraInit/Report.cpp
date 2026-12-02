// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/cameraInit/Report.hpp>
#include <aliceVision/camera/IntrinsicScaleOffset.hpp>
#include <aliceVision/system/Logger.hpp>

#include <boost/algorithm/string/join.hpp>

#include <algorithm>
#include <filesystem>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>

namespace fs = std::filesystem;

namespace aliceVision {
namespace cameraInit {

namespace {

bool isNoMetadata(const sfmData::View& view, const IntrinsicResult& result)
{
    return view.getImage().getMetadataMake().empty() && view.getImage().getMetadataModel().empty() && result.sensorOrigin == ESensorOrigin::Default;
}

double sensorWidth(const IntrinsicResult& result) { return result.intrinsic ? result.intrinsic->sensorWidth() : 0.0; }

/// focal length in mm of the built intrinsic, when a focal was resolved
std::optional<double> focalLengthMm(const IntrinsicResult& result)
{
    if (!result.focalOrigin.has_value())
        return std::nullopt;
    const auto scaleOffset = std::dynamic_pointer_cast<camera::IntrinsicScaleOffset>(result.intrinsic);
    if (!scaleOffset)
        return std::nullopt;
    return scaleOffset->getFocalLength();
}

std::string fileName(const sfmData::View& view)
{
    return fs::path(view.getImage().getImagePath()).filename().string();
}

}  // namespace

std::size_t Report::initializedViewCount(const std::vector<IntrinsicResult>& results)
{
    // a resolved focal only counts when it gives a valid (positive) focal length
    return std::count_if(results.begin(), results.end(), [](const IntrinsicResult& r) {
        if (r.existingKept)
            return true;
        const std::optional<double> focal = focalLengthMm(r);
        return focal.has_value() && *focal > 0.0;
    });
}

Report::Counts Report::counts(const std::vector<const sfmData::View*>& views, const std::vector<IntrinsicResult>& results)
{
    Counts c;
    c.initialized = initializedViewCount(results);
    for (std::size_t i = 0; i < results.size(); ++i)
    {
        const IntrinsicResult& r = results[i];
        if (r.existingKept)
            continue;
        if (i < views.size() && isNoMetadata(*views[i], r))
            ++c.noMetadata;
        if (r.lensProfile.has_value())
        {
            c.lcpGeometry += r.lensProfile->isEmpty() ? 0 : 1;
            c.lcpVignetting += hasVignettingProfile(*r.lensProfile) ? 1 : 0;
            c.lcpChromatic += hasChromaticProfile(*r.lensProfile) ? 1 : 0;
        }
    }
    return c;
}

bool Report::isResized(const sfmData::View& view)
{
    const auto& image = view.getImage();
    int exifWidth = image.getMetadataPixelXDimension();
    int exifHeight = image.getMetadataPixelYDimension();
    if (exifWidth <= 0 || exifHeight <= 0)
        return false;

    // metadata may be rotated
    if (exifWidth == static_cast<int>(image.getHeight()) && exifHeight == static_cast<int>(image.getWidth()))
        std::swap(exifWidth, exifHeight);

    return exifWidth != static_cast<int>(image.getWidth()) || exifHeight != static_cast<int>(image.getHeight());
}

std::vector<Report::Message> Report::warningMessages(const std::vector<const sfmData::View*>& views, const std::vector<IntrinsicResult>& results)
{
    std::vector<Message> messages;
    std::vector<std::string> noMetadata;
    std::vector<std::string> missingDeviceUID;
    std::map<std::pair<std::string, std::string>, std::pair<std::string, double>> unsureSensors;  // (make,model) -> (first image, sensor width)
    std::map<std::pair<std::string, std::string>, std::string> unknownSensors;                    // (make,model) -> first image
    std::vector<std::tuple<std::string, double, std::optional<double>>> from35mmInfo;             // (image, sensor width, focal length mm)
    std::vector<std::string> resized;

    const std::size_t n = std::min(views.size(), results.size());
    for (std::size_t i = 0; i < n; ++i)
    {
        const IntrinsicResult& r = results[i];
        if (r.existingKept)
            continue;

        const sfmData::View& view = *views[i];
        const std::string& path = view.getImage().getImagePath();
        const std::string& make = view.getImage().getMetadataMake();
        const std::string& model = view.getImage().getMetadataModel();

        const bool from35mm = r.sensorOrigin == ESensorOrigin::Exif35mm || r.sensorOrigin == ESensorOrigin::FullFrameGuess ||
                              (r.focalOrigin.has_value() && *r.focalOrigin == EFocalOrigin::Exif35mm);

        // exclusive categories, as today (35mm init overrides the sensor categories)
        if (from35mm)
            from35mmInfo.emplace_back(fileName(view), sensorWidth(r), focalLengthMm(r));
        else if (isNoMetadata(view, r))
            noMetadata.push_back(path);
        else if (r.sensorOrigin == ESensorOrigin::DatabaseApprox)
            unsureSensors.emplace(std::make_pair(make, model), std::make_pair(path, sensorWidth(r)));
        else if (r.sensorOrigin == ESensorOrigin::Default && (!make.empty() || !model.empty()))  // no sensor width found at all
            unknownSensors.emplace(std::make_pair(make, model), path);

        if (r.serialOrigin == ESerialOrigin::Fallback)
            missingDeviceUID.push_back(path);

        if (isResized(view))
        {
            std::stringstream ss;
            ss << "\t- " << fileName(view) << ": real image size " << view.getImage().getWidth() << "x" << view.getImage().getHeight()
               << ", size from exif metadata " << view.getImage().getMetadataPixelXDimension() << "x"
               << view.getImage().getMetadataPixelYDimension();
            resized.push_back(ss.str());
        }
    }

    if (!noMetadata.empty())
    {
        std::stringstream ss;
        ss << "No metadata in image(s):\n";
        for (const auto& imagePath : noMetadata)
            ss << "\t- '" << imagePath << "'\n";
        messages.push_back({false, ss.str()});
    }

    if (!missingDeviceUID.empty())
    {
        std::stringstream ss;
        ss << "Some image(s) have no serial number to identify the camera/lens device.\n"
              "This makes it impossible to correctly group the images by device if you have used multiple identical (same model) camera devices.\n"
              "The reconstruction will assume that only one device has been used, "
              "so if 2 images share the same focal length approximation they will share the same internal camera parameters.\n"
           << missingDeviceUID.size() << " image(s) are concerned.";
        messages.push_back({true, ss.str()});
        messages.push_back({false, "The following images are concerned:\n" + boost::algorithm::join(missingDeviceUID, "\n")});
    }

    if (!unsureSensors.empty())
    {
        // The datasheet of the database is not available in the results: the image make/model and the resolved sensor width are printed.
        std::stringstream ss;
        ss << "The camera found in the sensor database is slightly different for image(s):\n";
        for (const auto& unsureSensor : unsureSensors)
            ss << "image: '" << fs::path(unsureSensor.second.first).filename().string() << "'\n"
               << "\t- image camera brand: " << unsureSensor.first.first << "\n"
               << "\t- image camera model: " << unsureSensor.first.second << "\n"
               << "\t- sensor width found in the database: " << unsureSensor.second.second << "\n";
        ss << "Please check and correct camera model(s) name in the sensor database.";
        messages.push_back({true, ss.str()});
    }

    if (!unknownSensors.empty())
    {
        std::stringstream ss;
        ss << "Sensor width doesn't exist in the sensor database for image(s):\n";
        for (const auto& unknownSensor : unknownSensors)
        {
            ss << "\t- camera brand: " << unknownSensor.first.first << "\n"
               << "\t- camera model: " << unknownSensor.first.second << "\n"
               << "\t   - image: " << fs::path(unknownSensor.second).filename().string() << "\n";
        }
        ss << "Please add camera model(s) and sensor width(s) in the database.";
        messages.push_back({true, ss.str()});
    }

    if (!from35mmInfo.empty())
    {
        std::stringstream ss;
        ss << "Intrinsic(s) initialized from 'FocalLengthIn35mmFilm' exif metadata in image(s):\n";
        for (const auto& [image, width, focal] : from35mmInfo)
        {
            ss << "\t- image: " << image << "\n"
               << "\t   - sensor width: " << width << "\n";
            if (focal.has_value())
                ss << "\t   - focal length: " << *focal << "\n";
        }
        messages.push_back({false, ss.str()});
    }

    if (!resized.empty())
        messages.push_back({true, "Resized image detected in " + std::to_string(resized.size()) + " image(s):\n" + boost::algorithm::join(resized, "\n")});

    return messages;
}

void Report::logWarnings(const std::vector<const sfmData::View*>& views, const std::vector<IntrinsicResult>& results)
{
    for (const Message& message : warningMessages(views, results))
    {
        if (message.warning)
        {
            ALICEVISION_LOG_WARNING(message.text);
        }
        else
        {
            ALICEVISION_LOG_DEBUG(message.text);
        }
    }
}

}  // namespace cameraInit
}  // namespace aliceVision
