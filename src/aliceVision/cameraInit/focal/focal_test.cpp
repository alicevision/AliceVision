// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/cameraInit/focal/FocalSources.hpp>
#include <aliceVision/cameraInit/sensor/SensorSources.hpp>  // finalizeSensor, SensorFullFrameGuess

#include <cmath>

#define BOOST_TEST_MODULE cameraInitFocal

#include <boost/test/unit_test.hpp>
#include <boost/test/tools/floating_point_comparison.hpp>

using namespace aliceVision;
using namespace aliceVision::cameraInit;

namespace {

sfmData::View makeView(std::size_t w, std::size_t h)
{
    sfmData::View v;
    v.getImage().setWidth(w);
    v.getImage().setHeight(h);
    return v;
}

}  // namespace

BOOST_AUTO_TEST_CASE(exifWins)
{
    sfmData::View v = makeView(6000, 4000);
    v.getImage().addMetadata("Exif:FocalLength", "24");
    v.getImage().addMetadata("Exif:FocalLengthIn35mmFilm", "36");
    FocalResolver resolver;
    resolver.add(std::make_unique<FocalFromExif>());
    resolver.add(std::make_unique<FocalFrom35mm>());
    resolver.add(std::make_unique<FocalFromUserFov>(45.0));
    const auto r = resolver.resolve(v, SensorSize{36.0, 24.0});
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK_CLOSE(r->value, 24.0, 1e-9);
    BOOST_CHECK(r->origin == EFocalOrigin::Exif);
}

BOOST_AUTO_TEST_CASE(provided)
{
    const auto r = FocalProvided(35.0).provide(makeView(10, 10), SensorSize{36.0, 24.0});
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK_CLOSE(r->value, 35.0, 1e-9);
    BOOST_CHECK(r->origin == EFocalOrigin::Provided);
}

BOOST_AUTO_TEST_CASE(from35mmFullFrame)
{
    sfmData::View v = makeView(6000, 4000);
    v.getImage().addMetadata("Exif:FocalLengthIn35mmFilm", "50");
    const auto r = FocalFrom35mm().provide(v, SensorSize{36.0, 24.0});
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK_CLOSE(r->value, 50.0, 1e-9);
    BOOST_CHECK(r->origin == EFocalOrigin::Exif35mm);
}

BOOST_AUTO_TEST_CASE(from35mmAfterFullFrameGuess4by3)
{
    sfmData::View v = makeView(4000, 3000);
    v.getImage().addMetadata("Exif:FocalLengthIn35mmFilm", "26");
    const auto guess = SensorFullFrameGuess().provide(v);
    BOOST_REQUIRE(guess.has_value());
    const SensorSize sensor = finalizeSensor(guess->value, v);
    const auto r = FocalFrom35mm().provide(v, sensor);
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK_CLOSE(r->value, 26.0, 1e-9);
}

BOOST_AUTO_TEST_CASE(zero35mmGivesNothing)
{
    sfmData::View v = makeView(4000, 3000);
    v.getImage().addMetadata("Exif:FocalLengthIn35mmFilm", "0");
    BOOST_CHECK(!FocalFrom35mm().provide(v, SensorSize{36.0, 24.0}).has_value());
    BOOST_CHECK(!FocalFrom35mm().provide(makeView(4000, 3000), SensorSize{36.0, 24.0}).has_value());
}

BOOST_AUTO_TEST_CASE(userFov)
{
    const auto r = FocalFromUserFov(90.0).provide(makeView(4000, 3000), SensorSize{36.0, 24.0});
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK_CLOSE(r->value, 18.0, 1e-9);
    BOOST_CHECK(r->origin == EFocalOrigin::UserFov);
}

BOOST_AUTO_TEST_CASE(userFovOutOfRange)
{
    for (const double fov : {0.0, -10.0, 180.0, 200.0})
        BOOST_CHECK(!FocalFromUserFov(fov).provide(makeView(4000, 3000), SensorSize{36.0, 24.0}).has_value());
}

BOOST_AUTO_TEST_CASE(userFocal)
{
    const auto r = FocalFromUserFocal(28.0).provide(makeView(4000, 3000), SensorSize{36.0, 24.0});
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK_CLOSE(r->value, 28.0, 1e-9);
    BOOST_CHECK(r->origin == EFocalOrigin::UserFocal);
}

BOOST_AUTO_TEST_CASE(sentinelFocalIsMissing)
{
    sfmData::View v = makeView(4000, 3000);
    v.getImage().addMetadata("Exif:FocalLength", "65535");
    BOOST_CHECK(!FocalFromExif().provide(v, SensorSize{36.0, 24.0}).has_value());
}

BOOST_AUTO_TEST_CASE(originToString)
{
    BOOST_CHECK_EQUAL(EFocalOrigin_enumToString(EFocalOrigin::Provided), "Provided");
    BOOST_CHECK_EQUAL(EFocalOrigin_enumToString(EFocalOrigin::Exif), "Exif");
    BOOST_CHECK_EQUAL(EFocalOrigin_enumToString(EFocalOrigin::Exif35mm), "Exif35mm");
    BOOST_CHECK_EQUAL(EFocalOrigin_enumToString(EFocalOrigin::UserFov), "UserFov");
    BOOST_CHECK_EQUAL(EFocalOrigin_enumToString(EFocalOrigin::UserFocal), "UserFocal");
}
