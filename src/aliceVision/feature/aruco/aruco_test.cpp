// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/feature/ImageDescriber.hpp>
#include <aliceVision/feature/imageDescriberCommon.hpp>
#include <aliceVision/image/Image.hpp>

#include <opencv2/core.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>

#include <cmath>
#include <memory>
#include <set>
#include <vector>

#define BOOST_TEST_MODULE ArUco

#include <boost/test/unit_test.hpp>

using namespace aliceVision;
using namespace aliceVision::feature;

namespace {

struct Dictionary
{
    EImageDescriberType type;
    cv::aruco::PredefinedDictionaryType cvType;
};

const std::vector<Dictionary> dictionaries = {
  {EImageDescriberType::ARUCO4X4_50, cv::aruco::DICT_4X4_50},
  {EImageDescriberType::ARUCO5X5_100, cv::aruco::DICT_5X5_100},
  {EImageDescriberType::ARUCO6X6_250, cv::aruco::DICT_6X6_250},
  {EImageDescriberType::ARUCO_ORIGINAL, cv::aruco::DICT_ARUCO_ORIGINAL},
  {EImageDescriberType::ARUCO_MIP36H12, cv::aruco::DICT_ARUCO_MIP_36h12},
};

constexpr int markerSize = 160;
constexpr int margin = 64;

/**
 * @brief Draw the given markers of a dictionary side by side on a white image.
 * @param[out] topLefts The top-left corner of each marker in the image
 */
image::Image<unsigned char> drawMarkers(const cv::aruco::Dictionary& dictionary, const std::vector<int>& ids, std::vector<Vec2>& topLefts)
{
    const int width = margin + static_cast<int>(ids.size()) * (markerSize + margin);
    const int height = 2 * margin + markerSize;
    image::Image<unsigned char> out(width, height, true, 255);

    topLefts.clear();
    for (std::size_t m = 0; m < ids.size(); ++m)
    {
        cv::Mat marker;
        cv::aruco::generateImageMarker(dictionary, ids[m], markerSize, marker, 1);
        const int x0 = margin + static_cast<int>(m) * (markerSize + margin);
        const int y0 = margin;
        for (int y = 0; y < markerSize; ++y)
        {
            for (int x = 0; x < markerSize; ++x)
            {
                out(y0 + y, x0 + x) = marker.at<unsigned char>(y, x);
            }
        }
        topLefts.emplace_back(x0, y0);
    }
    return out;
}

}  // namespace

BOOST_AUTO_TEST_CASE(aruco_describerTypes)
{
    for (const Dictionary& dictionary : dictionaries)
    {
        BOOST_CHECK(isAruco(dictionary.type));
        BOOST_CHECK(isMarker(dictionary.type));
        BOOST_CHECK(!isAprilTag(dictionary.type));
        BOOST_CHECK(EImageDescriberType_stringToEnum(EImageDescriberType_enumToString(dictionary.type)) == dictionary.type);

        const cv::aruco::Dictionary cvDictionary = cv::aruco::getPredefinedDictionary(dictionary.cvType);
        BOOST_CHECK_EQUAL(getArucoNbIds(dictionary.type), static_cast<std::size_t>(cvDictionary.bytesList.rows));

        std::unique_ptr<ImageDescriber> describer = createImageDescriber(dictionary.type);
        BOOST_CHECK(describer->getDescriberType() == dictionary.type);
        std::unique_ptr<Regions> regions;
        describer->allocate(regions);
        BOOST_CHECK_EQUAL(regions->DescriptorLength(), 5 * getArucoNbIds(dictionary.type));
    }
    BOOST_CHECK(!isAruco(EImageDescriberType::SIFT));
    BOOST_CHECK_EQUAL(getArucoNbIds(EImageDescriberType::SIFT), 0);
}

BOOST_AUTO_TEST_CASE(aruco_detection)
{
    for (const Dictionary& dictionary : dictionaries)
    {
        const std::string name = EImageDescriberType_enumToString(dictionary.type);
        BOOST_TEST_CONTEXT("dictionary " << name)
        {
            const std::size_t nbIds = getArucoNbIds(dictionary.type);

            // first and last markers of the dictionary
            const std::vector<int> ids = {0, static_cast<int>(nbIds) - 1};
            std::vector<Vec2> topLefts;
            const image::Image<unsigned char> image = drawMarkers(cv::aruco::getPredefinedDictionary(dictionary.cvType), ids, topLefts);

            std::unique_ptr<ImageDescriber> describer = createImageDescriber(dictionary.type);
            std::unique_ptr<Regions> regions;
            BOOST_CHECK(describer->describe(image, regions));

            // 5 features per marker: the center, then the 4 corners
            BOOST_REQUIRE_EQUAL(regions->RegionCount(), 5 * ids.size());
            BOOST_REQUIRE_EQUAL(regions->DescriptorLength(), 5 * nbIds);

            // expected position of each point, relative to the top-left corner of the marker:
            // center, top-left, bottom-left, bottom-right, top-right
            const double s = markerSize;
            const Vec2 expected[5] = {Vec2(s / 2, s / 2), Vec2(0, 0), Vec2(0, s), Vec2(s, s), Vec2(s, 0)};

            const unsigned char* descriptors = static_cast<const unsigned char*>(regions->DescriptorRawData());
            std::set<std::size_t> foundMarkerIds;
            for (std::size_t i = 0; i < regions->RegionCount(); ++i)
            {
                // one-hot descriptor: markerId = id + pointIndex * nbIds
                const unsigned char* desc = descriptors + i * regions->DescriptorLength();
                std::size_t markerId = UndefinedIndexT;
                std::size_t nbSet = 0;
                for (std::size_t k = 0; k < regions->DescriptorLength(); ++k)
                {
                    if (desc[k] == 255)
                    {
                        markerId = k;
                        ++nbSet;
                    }
                    else
                    {
                        BOOST_CHECK_EQUAL(desc[k], 0);
                    }
                }
                BOOST_REQUIRE_EQUAL(nbSet, 1);
                BOOST_CHECK(foundMarkerIds.insert(markerId).second);

                const std::size_t id = markerId % nbIds;
                const std::size_t pointIndex = markerId / nbIds;
                BOOST_CHECK_EQUAL(pointIndex, i % 5);

                const std::size_t m = (id == 0) ? 0 : 1;
                BOOST_CHECK_EQUAL(id, static_cast<std::size_t>(ids[m]));

                const Vec2 pt = regions->GetRegionPosition(i);
                BOOST_CHECK_SMALL((pt - (topLefts[m] + expected[pointIndex])).norm(), 1.0);
            }
            BOOST_CHECK_EQUAL(foundMarkerIds.size(), 5 * ids.size());
        }
    }
}

BOOST_AUTO_TEST_CASE(aruco_noDetectionOnBlankImage)
{
    const image::Image<unsigned char> image(320, 240, true, 255);
    for (const Dictionary& dictionary : dictionaries)
    {
        std::unique_ptr<ImageDescriber> describer = createImageDescriber(dictionary.type);
        std::unique_ptr<Regions> regions;
        BOOST_CHECK(describer->describe(image, regions));
        BOOST_CHECK_EQUAL(regions->RegionCount(), 0);
    }
}
