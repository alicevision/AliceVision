// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/cameraInit/serial/SerialSources.hpp>

#define BOOST_TEST_MODULE cameraInitSerial

#include <boost/test/unit_test.hpp>

using namespace aliceVision;
using namespace aliceVision::cameraInit;

namespace {

sfmData::View makeView(const std::string& path)
{
    sfmData::View v;
    v.getImage().setImagePath(path);
    return v;
}

}  // namespace

BOOST_AUTO_TEST_CASE(bodyLens)
{
    sfmData::View v = makeView("/a/b/img.jpg");
    v.getImage().addMetadata("Exif:BodySerialNumber", "123");
    v.getImage().addMetadata("Exif:LensSerialNumber", "456");
    const auto r = SerialBodyLens().provide(v);
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK_EQUAL(r->value, "123_456");
    BOOST_CHECK(r->origin == ESerialOrigin::BodyLens);
}

BOOST_AUTO_TEST_CASE(bodyLensAbsent) { BOOST_CHECK(!SerialBodyLens().provide(makeView("/a/b/img.jpg")).has_value()); }

BOOST_AUTO_TEST_CASE(folderFallback)
{
    sfmData::View v = makeView("/a/b/img.jpg");
    v.getImage().addMetadata("Make", "Canon");
    v.getImage().addMetadata("Model", "EOS");
    const auto r = SerialFallback(EGroupCameraFallback::FOLDER).provide(v);
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK_EQUAL(r->value, "/a/b_Canon_EOS");
    BOOST_CHECK(r->origin == ESerialOrigin::Fallback);
}

BOOST_AUTO_TEST_CASE(imageFallback)
{
    sfmData::View v = makeView("/a/b/img.jpg");
    v.getImage().addMetadata("Make", "Canon");
    v.getImage().addMetadata("Model", "EOS");
    const auto r = SerialFallback(EGroupCameraFallback::IMAGE).provide(v);
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK_EQUAL(r->value, "/a/b/img.jpg_Canon_EOS");
}

BOOST_AUTO_TEST_CASE(globalFallbackNoMake)
{
    const auto r = SerialFallback(EGroupCameraFallback::GLOBAL).provide(makeView("/a/b/img.jpg"));
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK_EQUAL(r->value, "");
}

BOOST_AUTO_TEST_CASE(rigSuffix)
{
    sfmData::View v = makeView("/a/b/img.jpg");
    v.setRigAndSubPoseId(7, 0);
    const auto r = SerialFallback(EGroupCameraFallback::GLOBAL).provide(v);
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK_EQUAL(r->value, "_rig_7_0");
}

BOOST_AUTO_TEST_CASE(groupCameraFallbackStrings)
{
    BOOST_CHECK(EGroupCameraFallback_stringToEnum("folder") == EGroupCameraFallback::FOLDER);
    BOOST_CHECK_EQUAL(EGroupCameraFallback_enumToString(EGroupCameraFallback::IMAGE), "image");
}
