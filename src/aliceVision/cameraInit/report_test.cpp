// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/cameraInit/Report.hpp>
#include <aliceVision/camera/Pinhole.hpp>
#include <aliceVision/camera/camera.hpp>

#define BOOST_TEST_MODULE cameraInitReport

#include <boost/test/unit_test.hpp>

using namespace aliceVision;
using namespace aliceVision::cameraInit;

namespace {

sfmData::View makeView(std::size_t w, std::size_t h)
{
    sfmData::View v;
    v.getImage().setImagePath("/a/b/img.jpg");
    v.getImage().setWidth(w);
    v.getImage().setHeight(h);
    return v;
}

IntrinsicResult makeResult(std::optional<EFocalOrigin> focal, double focalPx = 1000.0)
{
    IntrinsicResult r;
    r.focalOrigin = focal;
    r.intrinsic = camera::createIntrinsic(
      camera::EINTRINSIC::PINHOLE_CAMERA, camera::EDISTORTION::DISTORTION_NONE, camera::EUNDISTORTION::UNDISTORTION_NONE, 4000, 3000, focalPx, focalPx);
    return r;
}

}  // namespace

BOOST_AUTO_TEST_CASE(initializedCount)
{
    std::vector<IntrinsicResult> results{makeResult(EFocalOrigin::Exif), makeResult(std::nullopt, -1.0), makeResult(EFocalOrigin::UserFocal)};
    BOOST_CHECK_EQUAL(Report::initializedViewCount(results), 2u);
    BOOST_CHECK_EQUAL(Report::counts({}, results).initialized, 2u);

    results[1].existingKept = true;
    BOOST_CHECK_EQUAL(Report::initializedViewCount(results), 3u);
}

BOOST_AUTO_TEST_CASE(invalidFocalNotInitialized)
{
    // a resolved focal that gives a focal length <= 0 (e.g. an out-of-range field of view) does not count
    std::vector<IntrinsicResult> results{makeResult(EFocalOrigin::UserFov, -3.17), makeResult(EFocalOrigin::Exif)};
    BOOST_CHECK_EQUAL(Report::initializedViewCount(results), 1u);
}

BOOST_AUTO_TEST_CASE(countsLcp)
{
    // index 3: flagged as having vignetting / chromatic parameters, but the models are empty -> not counted (as the metadata write)
    std::vector<IntrinsicResult> results(4);
    for (int i = 0; i < 4; ++i)
    {
        LensParam lp;
        lp.setVignetteParamsStatus(i != 1);
        lp.setChromaticParamsStatus(i == 0 || i == 3);
        lp.vignParams.isEmpty = (i == 3);
        lp.ChromaticGreenParams.isEmpty = (i == 3);
        if (i == 2)
            lp.perspParams.isEmpty = false;
        results[i].lensProfile = lp;
    }
    const auto c = Report::counts({}, results);
    BOOST_CHECK_EQUAL(c.lcpVignetting, 2u);
    BOOST_CHECK_EQUAL(c.lcpChromatic, 1u);
    BOOST_CHECK_EQUAL(c.lcpGeometry, 1u);
}

BOOST_AUTO_TEST_CASE(noMetadataCount)
{
    std::vector<IntrinsicResult> results(2);
    results[0].sensorOrigin = ESensorOrigin::Default;
    results[1].sensorOrigin = ESensorOrigin::Default;
    auto v0 = makeView(10, 10);
    auto v1 = makeView(10, 10);
    v1.getImage().addMetadata("Make", "Foo");
    BOOST_CHECK_EQUAL(Report::counts({&v0, &v1}, results).noMetadata, 1u);
}

namespace {

bool hasMessage(const std::vector<Report::Message>& messages, const std::string& substring)
{
    for (const auto& m : messages)
        if (m.text.find(substring) != std::string::npos)
            return true;
    return false;
}

}  // namespace

BOOST_AUTO_TEST_CASE(existingKeptNotWarned)
{
    auto v = makeView(2000, 1500);
    v.getImage().addMetadata("Make", "Foo");
    v.getImage().addMetadata("Model", "Bar");
    v.getImage().addMetadata("Exif:PixelXDimension", "4000");
    v.getImage().addMetadata("Exif:PixelYDimension", "3000");
    IntrinsicResult r;
    r.existingKept = true;
    r.sensorOrigin = ESensorOrigin::Default;
    r.serialOrigin = ESerialOrigin::Fallback;
    BOOST_CHECK(Report::warningMessages({&v}, {r}).empty());
    BOOST_CHECK_NO_THROW(Report::logWarnings({&v}, {r}));
    BOOST_CHECK_EQUAL(Report::counts({&v}, {r}).noMetadata, 0u);
}

BOOST_AUTO_TEST_CASE(warningCategories)
{
    auto v = makeView(2000, 1500);
    v.getImage().setImagePath("/a/b/img.jpg");
    v.getImage().addMetadata("Make", "Foo");
    v.getImage().addMetadata("Model", "Bar");

    IntrinsicResult r;
    r.serialOrigin = ESerialOrigin::BodyLens;
    r.sensorOrigin = ESensorOrigin::Database;
    BOOST_CHECK(Report::warningMessages({&v}, {r}).empty());

    r.serialOrigin = ESerialOrigin::Fallback;
    BOOST_CHECK(hasMessage(Report::warningMessages({&v}, {r}), "no serial number"));

    r.serialOrigin = ESerialOrigin::BodyLens;
    r.sensorOrigin = ESensorOrigin::DatabaseApprox;
    BOOST_CHECK(hasMessage(Report::warningMessages({&v}, {r}), "slightly different"));

    r.sensorOrigin = ESensorOrigin::Default;
    auto messages = Report::warningMessages({&v}, {r});
    BOOST_CHECK(hasMessage(messages, "Sensor width doesn't exist"));
    BOOST_CHECK(!hasMessage(messages, "No metadata"));

    // a width was found (Sony effective size): not an unknown sensor
    r.sensorOrigin = ESensorOrigin::SonyEffective;
    BOOST_CHECK(!hasMessage(Report::warningMessages({&v}, {r}), "Sensor width doesn't exist"));

    // a 35mm initialization is not also an unknown sensor
    r.sensorOrigin = ESensorOrigin::Exif35mm;
    messages = Report::warningMessages({&v}, {r});
    BOOST_CHECK(!hasMessage(messages, "Sensor width doesn't exist"));
    BOOST_CHECK(hasMessage(messages, "FocalLengthIn35mmFilm"));

    // no make nor model: no metadata
    auto bare = makeView(2000, 1500);
    r.sensorOrigin = ESensorOrigin::Default;
    BOOST_CHECK(hasMessage(Report::warningMessages({&bare}, {r}), "No metadata"));
}

BOOST_AUTO_TEST_CASE(resizedDetected)
{
    auto v = makeView(2000, 1500);
    v.getImage().addMetadata("Exif:PixelXDimension", "4000");
    v.getImage().addMetadata("Exif:PixelYDimension", "3000");
    BOOST_CHECK(Report::isResized(v));
    IntrinsicResult r;
    r.serialOrigin = ESerialOrigin::BodyLens;
    BOOST_CHECK(hasMessage(Report::warningMessages({&v}, {r}), "Resized image detected"));
    BOOST_CHECK_NO_THROW(Report::logWarnings({&v}, {r}));

    auto rotated = makeView(1500, 2000);
    rotated.getImage().addMetadata("Exif:PixelXDimension", "2000");
    rotated.getImage().addMetadata("Exif:PixelYDimension", "1500");
    BOOST_CHECK(!Report::isResized(rotated));

    auto garbage = makeView(1500, 2000);
    garbage.getImage().addMetadata("Exif:PixelXDimension", "abc");
    garbage.getImage().addMetadata("Exif:PixelYDimension", "1500");
    BOOST_CHECK(!Report::isResized(garbage));
}

BOOST_AUTO_TEST_CASE(unsureAnd35mmDetails)
{
    auto v = makeView(6000, 4000);
    v.getImage().addMetadata("Make", "Foo");
    v.getImage().addMetadata("Model", "Bar");

    // focal 50 mm on a 23.5 mm sensor
    const double fPx = 50.0 / 23.5 * 6000.0;
    auto intrinsic = std::make_shared<camera::Pinhole>(6000, 4000, fPx, fPx, 0.0, 0.0);
    intrinsic->setSensorWidth(23.5);

    IntrinsicResult r;
    r.intrinsic = intrinsic;
    r.serialOrigin = ESerialOrigin::BodyLens;
    r.sensorOrigin = ESensorOrigin::DatabaseApprox;
    BOOST_CHECK(hasMessage(Report::warningMessages({&v}, {r}), "sensor width found in the database: 23.5"));

    r.sensorOrigin = ESensorOrigin::Exif35mm;
    r.focalOrigin = EFocalOrigin::Exif;
    auto messages = Report::warningMessages({&v}, {r});
    BOOST_CHECK(hasMessage(messages, "sensor width: 23.5"));
    BOOST_CHECK(hasMessage(messages, "focal length: 50"));

    // no focal resolved: no focal length line
    r.focalOrigin.reset();
    BOOST_CHECK(!hasMessage(Report::warningMessages({&v}, {r}), "focal length:"));
}
