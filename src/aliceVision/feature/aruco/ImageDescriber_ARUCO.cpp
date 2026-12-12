// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "ImageDescriber_ARUCO.hpp"
#include <aliceVision/feature/squareMarker.hpp>
#include <aliceVision/image/Image.hpp>
#include <aliceVision/system/Logger.hpp>

#include <opencv2/core.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>

#include <stdexcept>
#include <vector>

namespace aliceVision {
namespace feature {

namespace {

cv::aruco::PredefinedDictionaryType getDictionaryType(EImageDescriberType dictionary)
{
    switch (dictionary)
    {
        case EImageDescriberType::ARUCO4X4_50:
            return cv::aruco::DICT_4X4_50;
        case EImageDescriberType::ARUCO5X5_100:
            return cv::aruco::DICT_5X5_100;
        case EImageDescriberType::ARUCO6X6_250:
            return cv::aruco::DICT_6X6_250;
        case EImageDescriberType::ARUCO_ORIGINAL:
            return cv::aruco::DICT_ARUCO_ORIGINAL;
        case EImageDescriberType::ARUCO_MIP36H12:
            return cv::aruco::DICT_ARUCO_MIP_36h12;
        default:
            break;
    }
    throw std::out_of_range("Invalid ArUco dictionary: " + EImageDescriberType_enumToString(dictionary));
}

/**
 * @brief Add the 5 features (center and 4 corners) of each detected marker to the regions
 */
template<class RegionsT>
void addDetections(RegionsT& regions, const std::vector<std::vector<cv::Point2f>>& corners, const std::vector<int>& ids)
{
    // OpenCV puts the center of the first pixel at (0, 0), AliceVision at (0.5, 0.5)
    const auto toVec2 = [](const cv::Point2f& p) { return Vec2(p.x + 0.5, p.y + 0.5); };

    for (std::size_t i = 0; i < ids.size(); ++i)
    {
        if (ids[i] < 0 || corners[i].size() != 4)
        {
            continue;
        }
        // note: OpenCV corner points are listed clockwise from the top-left one,
        // they are stored counter-clockwise like the AprilTag ones:
        const Vec2 tl = toVec2(corners[i][0]);
        const Vec2 tr = toVec2(corners[i][1]);
        const Vec2 br = toVec2(corners[i][2]);
        const Vec2 bl = toVec2(corners[i][3]);
        if (addSquareMarker(regions, static_cast<std::size_t>(ids[i]), tl, bl, br, tr))
        {
            ALICEVISION_LOG_DEBUG(" New ArUco marker: Id " << ids[i] << " ; Top-left corner ( " << tl[0] << " , " << tl[1] << " )");
        }
    }
}

}  // namespace

ImageDescriber_ARUCO::ImageDescriber_ARUCO(EImageDescriberType dictionary)
  : ImageDescriber(),
    _dictionary(dictionary)
{
    if (!isAruco(dictionary))
    {
        throw std::out_of_range("Invalid ArUco dictionary: " + EImageDescriberType_enumToString(dictionary));
    }
}

void ImageDescriber_ARUCO::allocate(std::unique_ptr<Regions>& regions) const
{
    switch (_dictionary)
    {
        case EImageDescriberType::ARUCO4X4_50:
            regions.reset(new ARUCO4X4_50_Regions);
            break;
        case EImageDescriberType::ARUCO5X5_100:
            regions.reset(new ARUCO5X5_100_Regions);
            break;
        case EImageDescriberType::ARUCO6X6_250:
            regions.reset(new ARUCO6X6_250_Regions);
            break;
        case EImageDescriberType::ARUCO_ORIGINAL:
            regions.reset(new ARUCO_ORIGINAL_Regions);
            break;
        case EImageDescriberType::ARUCO_MIP36H12:
            regions.reset(new ARUCO_MIP36H12_Regions);
            break;
        default:
            throw std::out_of_range("Invalid ArUco dictionary: " + EImageDescriberType_enumToString(_dictionary));
    }
}

bool ImageDescriber_ARUCO::describe(const image::Image<unsigned char>& image,
                                    std::unique_ptr<Regions>& regions,
                                    [[maybe_unused]] const image::Image<unsigned char>* mask)
{
    allocate(regions);

    // header on the image buffer, without copy (the detector does not modify its input)
    const cv::Mat img(image.height(), image.width(), CV_8UC1, const_cast<unsigned char*>(image.data()));

    cv::aruco::DetectorParameters parameters;
    parameters.cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
    // the detector is created for each image, so that it is not shared between threads
    const cv::aruco::ArucoDetector detector(cv::aruco::getPredefinedDictionary(getDictionaryType(_dictionary)), parameters);

    std::vector<std::vector<cv::Point2f>> corners;
    std::vector<int> ids;
    detector.detectMarkers(img, corners, ids);

    switch (_dictionary)
    {
        case EImageDescriberType::ARUCO4X4_50:
            addDetections(static_cast<ARUCO4X4_50_Regions&>(*regions), corners, ids);
            break;
        case EImageDescriberType::ARUCO5X5_100:
            addDetections(static_cast<ARUCO5X5_100_Regions&>(*regions), corners, ids);
            break;
        case EImageDescriberType::ARUCO6X6_250:
            addDetections(static_cast<ARUCO6X6_250_Regions&>(*regions), corners, ids);
            break;
        case EImageDescriberType::ARUCO_ORIGINAL:
            addDetections(static_cast<ARUCO_ORIGINAL_Regions&>(*regions), corners, ids);
            break;
        case EImageDescriberType::ARUCO_MIP36H12:
            addDetections(static_cast<ARUCO_MIP36H12_Regions&>(*regions), corners, ids);
            break;
        default:
            break;
    }

    return true;
}

}  // namespace feature
}  // namespace aliceVision
