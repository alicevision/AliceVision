// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/cameraInit/sensor/SensorSources.hpp>

#include <cmath>

#define BOOST_TEST_MODULE cameraInitSensor

#include <boost/test/unit_test.hpp>
#include <boost/test/tools/floating_point_comparison.hpp>

using namespace aliceVision;
using namespace aliceVision::cameraInit;

namespace {

const double diag24x36 = std::sqrt(36.0 * 36.0 + 24.0 * 24.0);

std::vector<sensorDB::Datasheet> makeDb()
{ return {sensorDB::Datasheet("Canon", "Canon EOS 5D", 35.8), sensorDB::Datasheet("Sony", "ILCE-7", 35.8), sensorDB::Datasheet("Bad", "B0", 0)}; }

sfmData::View makeView(std::size_t w, std::size_t h)
{
    sfmData::View v;
    v.getImage().setWidth(w);
    v.getImage().setHeight(h);
    return v;
}

}  // namespace

BOOST_AUTO_TEST_CASE(databaseExact)
{
    sfmData::View v = makeView(4000, 3000);
    v.getImage().addMetadata("Make", "Canon");
    v.getImage().addMetadata("Model", "Canon EOS 5D");
    const auto r = SensorFromDatabase(makeDb()).provide(v);
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK_CLOSE(r->value.width, 35.8, 1e-9);
    BOOST_CHECK(r->origin == ESensorOrigin::Database);
}

BOOST_AUTO_TEST_CASE(databaseApprox)
{
    sfmData::View v = makeView(4000, 3000);
    v.getImage().addMetadata("Make", "Canon");
    v.getImage().addMetadata("Model", "eos 5d");
    const auto r = SensorFromDatabase(makeDb()).provide(v);
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK(r->origin == ESensorOrigin::DatabaseApprox);
}

BOOST_AUTO_TEST_CASE(databaseNeedsMakeOrModel) { BOOST_CHECK(!SensorFromDatabase(makeDb()).provide(makeView(4000, 3000)).has_value()); }

BOOST_AUTO_TEST_CASE(databaseZeroWidthIgnored)
{
    sfmData::View v = makeView(4000, 3000);
    v.getImage().addMetadata("Make", "Bad");
    v.getImage().addMetadata("Model", "B0");
    BOOST_CHECK(!SensorFromDatabase(makeDb()).provide(v).has_value());
}

BOOST_AUTO_TEST_CASE(sonyEffective)
{
    sfmData::View v = makeView(4000, 3000);
    v.getImage().addMetadata("ImageSensorEffectiveWidth", "23500");
    v.getImage().addMetadata("ImageSensorEffectiveHeight", "15600");
    const auto r = SensorSonyEffective().provide(v);
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK_CLOSE(r->value.width, 23.5, 1e-9);
    BOOST_REQUIRE(r->value.height.has_value());
    BOOST_CHECK_CLOSE(*r->value.height, 15.6, 1e-9);
    BOOST_CHECK(r->origin == ESensorOrigin::SonyEffective);

    sfmData::View bad = makeView(4000, 3000);
    bad.getImage().addMetadata("ImageSensorEffectiveWidth", "-5");
    BOOST_CHECK(!SensorSonyEffective().provide(bad).has_value());
}

BOOST_AUTO_TEST_CASE(from35mmWithFocal)
{
    sfmData::View v = makeView(4000, 3000);
    v.getImage().addMetadata("Exif:FocalLength", "4.25");
    v.getImage().addMetadata("Exif:FocalLengthIn35mmFilm", "26");
    const auto r = SensorFrom35mmWithFocal().provide(v);
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK_CLOSE(r->value.width, 4.25 * diag24x36 / 26.0 / std::sqrt(1.0 + 0.5625), 1e-9);
    BOOST_CHECK(r->origin == ESensorOrigin::Exif35mm);
}

BOOST_AUTO_TEST_CASE(fullFrameGuess)
{
    sfmData::View v = makeView(6000, 4000);
    v.getImage().addMetadata("Exif:FocalLengthIn35mmFilm", "50");
    const auto r = SensorFullFrameGuess().provide(v);
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK_CLOSE(r->value.width, 36.0, 1e-9);
    BOOST_CHECK(r->origin == ESensorOrigin::FullFrameGuess);
}

BOOST_AUTO_TEST_CASE(zero35mmGivesNothing)
{
    sfmData::View v = makeView(4000, 3000);
    v.getImage().addMetadata("Exif:FocalLength", "4.25");
    v.getImage().addMetadata("Exif:FocalLengthIn35mmFilm", "0");
    BOOST_CHECK(!SensorFrom35mmWithFocal().provide(v).has_value());
    BOOST_CHECK(!SensorFullFrameGuess().provide(v).has_value());

    sfmData::View absent = makeView(4000, 3000);
    absent.getImage().addMetadata("Exif:FocalLength", "4.25");
    BOOST_CHECK(!SensorFrom35mmWithFocal().provide(absent).has_value());
    BOOST_CHECK(!SensorFullFrameGuess().provide(absent).has_value());
}

BOOST_AUTO_TEST_CASE(zeroSizeNoNaN)
{
    sfmData::View v = makeView(0, 0);
    v.getImage().addMetadata("Exif:FocalLengthIn35mmFilm", "50");
    const auto r = SensorFullFrameGuess().provide(v);
    BOOST_REQUIRE(r.has_value());
    const SensorSize s = finalizeSensor(r->value, v);
    BOOST_CHECK(std::isfinite(s.width));
    BOOST_REQUIRE(s.height.has_value());
    BOOST_CHECK(std::isfinite(*s.height));
    BOOST_CHECK_CLOSE(*s.height, s.width / 1.5, 1e-9);
}

BOOST_AUTO_TEST_CASE(portraitSameAsLandscape)
{
    sfmData::View land = makeView(4000, 3000);
    sfmData::View port = makeView(3000, 4000);
    for (auto* v : {&land, &port})
    {
        v->getImage().addMetadata("Exif:FocalLength", "4.25");
        v->getImage().addMetadata("Exif:FocalLengthIn35mmFilm", "26");
    }
    const auto a = SensorFrom35mmWithFocal().provide(land);
    const auto b = SensorFrom35mmWithFocal().provide(port);
    BOOST_REQUIRE(a.has_value() && b.has_value());
    BOOST_CHECK_CLOSE(a->value.width, b->value.width, 1e-9);
    const SensorSize fa = finalizeSensor(a->value, land);
    const SensorSize fb = finalizeSensor(b->value, port);
    BOOST_CHECK_CLOSE(*fa.height, *fb.height, 1e-9);
}

BOOST_AUTO_TEST_CASE(default36)
{
    const auto r = SensorDefault36().provide(makeView(4000, 3000));
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK_CLOSE(r->value.width, 36.0, 1e-9);
    BOOST_CHECK(r->origin == ESensorOrigin::Default);
}

BOOST_AUTO_TEST_CASE(originToString)
{
    BOOST_CHECK_EQUAL(ESensorOrigin_enumToString(ESensorOrigin::Provided), "Provided");
    BOOST_CHECK_EQUAL(ESensorOrigin_enumToString(ESensorOrigin::Database), "Database");
    BOOST_CHECK_EQUAL(ESensorOrigin_enumToString(ESensorOrigin::DatabaseApprox), "DatabaseApprox");
    BOOST_CHECK_EQUAL(ESensorOrigin_enumToString(ESensorOrigin::SonyEffective), "SonyEffective");
    BOOST_CHECK_EQUAL(ESensorOrigin_enumToString(ESensorOrigin::Exif35mm), "Exif35mm");
    BOOST_CHECK_EQUAL(ESensorOrigin_enumToString(ESensorOrigin::FullFrameGuess), "FullFrameGuess");
    BOOST_CHECK_EQUAL(ESensorOrigin_enumToString(ESensorOrigin::Default), "Default");
}
