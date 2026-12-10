// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/feature/ImageDescriber.hpp>
#include <aliceVision/feature/apriltag/ImageDescriber_APRILTAG.hpp>
#include <aliceVision/feature/imageDescriberCommon.hpp>
#include <aliceVision/image/Image.hpp>

#include <apriltag/apriltag.h>
#include <apriltag/tag16h5.h>
#include <apriltag/tag25h9.h>
#include <apriltag/tag36h11.h>
#include <apriltag/tagCircle21h7.h>
#include <apriltag/tagStandard41h12.h>

#include <memory>
#include <set>
#include <vector>

#define BOOST_TEST_MODULE AprilTag

#include <boost/test/unit_test.hpp>

using namespace aliceVision;
using namespace aliceVision::feature;

namespace {

struct Family
{
    EImageDescriberType type;
    apriltag_family_t* (*create)();
    void (*destroy)(apriltag_family_t*);
};

const std::vector<Family> families = {
  {EImageDescriberType::APRILTAG16H5, tag16h5_create, tag16h5_destroy},
  {EImageDescriberType::APRILTAG25H9, tag25h9_create, tag25h9_destroy},
  {EImageDescriberType::APRILTAG36H11, tag36h11_create, tag36h11_destroy},
  {EImageDescriberType::APRILTAGCIRCLE21H7, tagCircle21h7_create, tagCircle21h7_destroy},
  {EImageDescriberType::APRILTAGSTANDARD41H12, tagStandard41h12_create, tagStandard41h12_destroy},
};

constexpr int cellSize = 16;
constexpr int margin = 64;

/**
 * @brief Draw the given tags of a family side by side on a white image.
 * @param[out] centers The center of each tag in the image
 */
image::Image<unsigned char> drawTags(apriltag_family_t* family, const std::vector<int>& ids, std::vector<Vec2>& centers)
{
    const int tagSize = family->total_width * cellSize;
    const int width = margin + static_cast<int>(ids.size()) * (tagSize + margin);
    const int height = 2 * margin + tagSize;
    image::Image<unsigned char> out(width, height, true, 255);

    centers.clear();
    for (std::size_t t = 0; t < ids.size(); ++t)
    {
        image_u8_t* tag = apriltag_to_image(family, ids[t]);
        const int x0 = margin + static_cast<int>(t) * (tagSize + margin);
        const int y0 = margin;
        for (int y = 0; y < tagSize; ++y)
        {
            for (int x = 0; x < tagSize; ++x)
            {
                out(y0 + y, x0 + x) = tag->buf[(y / cellSize) * tag->stride + (x / cellSize)];
            }
        }
        image_u8_destroy(tag);
        centers.emplace_back(x0 + 0.5 * tagSize, y0 + 0.5 * tagSize);
    }
    return out;
}

}  // namespace

BOOST_AUTO_TEST_CASE(aprilTagFamilies_describerTypes)
{
    for (const Family& family : families)
    {
        BOOST_CHECK(isAprilTag(family.type));
        BOOST_CHECK(isMarker(family.type));
        // the name must survive a round trip, whatever its case
        BOOST_CHECK(EImageDescriberType_stringToEnum(EImageDescriberType_enumToString(family.type)) == family.type);

        apriltag_family_t* tf = family.create();
        BOOST_CHECK_EQUAL(getAprilTagNbIds(family.type), static_cast<std::size_t>(tf->ncodes));
        family.destroy(tf);

        std::unique_ptr<ImageDescriber> describer = createImageDescriber(family.type);
        BOOST_CHECK(describer->getDescriberType() == family.type);
        std::unique_ptr<Regions> regions;
        describer->allocate(regions);
        BOOST_CHECK_EQUAL(regions->DescriptorLength(), 5 * getAprilTagNbIds(family.type));
    }
    BOOST_CHECK(!isAprilTag(EImageDescriberType::SIFT));
    BOOST_CHECK_EQUAL(getAprilTagNbIds(EImageDescriberType::SIFT), 0);
}

BOOST_AUTO_TEST_CASE(aprilTagFamilies_detection)
{
    for (const Family& family : families)
    {
        const std::string name = EImageDescriberType_enumToString(family.type);
        BOOST_TEST_CONTEXT("family " << name)
        {
            const std::size_t nbIds = getAprilTagNbIds(family.type);

            // first and last tags of the family
            const std::vector<int> ids = {0, static_cast<int>(nbIds) - 1};
            apriltag_family_t* tf = family.create();
            std::vector<Vec2> centers;
            const image::Image<unsigned char> image = drawTags(tf, ids, centers);
            const double tagSize = tf->total_width * cellSize;
            family.destroy(tf);

            std::unique_ptr<ImageDescriber> describer = createImageDescriber(family.type);
            std::unique_ptr<Regions> regions;
            BOOST_CHECK(describer->describe(image, regions));

            // 5 features per tag: the center, then the 4 corners
            BOOST_REQUIRE_EQUAL(regions->RegionCount(), 5 * ids.size());
            BOOST_REQUIRE_EQUAL(regions->DescriptorLength(), 5 * nbIds);

            const unsigned char* descriptors = static_cast<const unsigned char*>(regions->DescriptorRawData());
            std::set<std::size_t> foundMarkerIds;
            for (std::size_t i = 0; i < regions->RegionCount(); ++i)
            {
                // one-hot descriptor: markerId = tagId + pointIndex * nbIds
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

                const std::size_t tagId = markerId % nbIds;
                const std::size_t pointIndex = markerId / nbIds;
                BOOST_CHECK_EQUAL(pointIndex, i % 5);

                const std::size_t t = (tagId == 0) ? 0 : 1;
                BOOST_CHECK_EQUAL(tagId, static_cast<std::size_t>(ids[t]));

                const Vec2 pt = regions->GetRegionPosition(i);
                const double dist = (pt - centers[t]).norm();
                if (pointIndex == 0)
                {
                    BOOST_CHECK_SMALL(dist, 1.5);
                }
                else
                {
                    // the corners are strictly inside the drawn tag and far from its center
                    BOOST_CHECK_GT(dist, 0.2 * tagSize);
                    BOOST_CHECK_LT(std::abs(pt.x() - centers[t].x()), 0.5 * tagSize + 1.5);
                    BOOST_CHECK_LT(std::abs(pt.y() - centers[t].y()), 0.5 * tagSize + 1.5);
                }
            }
            BOOST_CHECK_EQUAL(foundMarkerIds.size(), 5 * ids.size());
        }
    }
}

BOOST_AUTO_TEST_CASE(aprilTagFamilies_noDetectionOnBlankImage)
{
    const image::Image<unsigned char> image(320, 240, true, 255);
    for (const Family& family : families)
    {
        std::unique_ptr<ImageDescriber> describer = createImageDescriber(family.type);
        std::unique_ptr<Regions> regions;
        BOOST_CHECK(describer->describe(image, regions));
        BOOST_CHECK_EQUAL(regions->RegionCount(), 0);
    }
}
