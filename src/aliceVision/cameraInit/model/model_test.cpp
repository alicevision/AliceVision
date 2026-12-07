// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/cameraInit/model/ModelSources.hpp>

#define BOOST_TEST_MODULE cameraInitModel

#include <boost/test/unit_test.hpp>

using namespace aliceVision;
using namespace aliceVision::cameraInit;

namespace {

LensParam makeLens(bool fisheye)
{
    LensParam lp;
    lp.perspParams.isEmpty = false;
    lp.perspParams.RadialDistortParam1 = 0.01;
    lp.perspParams.RadialDistortParam2 = -0.02;
    lp.perspParams.RadialDistortParam3 = 0.003;
    lp.fisheyeParams.RadialDistortParam1 = 0.1;
    lp.fisheyeParams.RadialDistortParam2 = 0.2;
    lp.setFisheyeStatus(fisheye);
    return lp;
}

}  // namespace

BOOST_AUTO_TEST_CASE(lcpModelRadial)
{
    const LensParam lp = makeLens(false);
    const auto r = ModelFromLcp().provide(sfmData::View(), &lp);
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK(r->value.type == camera::EINTRINSIC::PINHOLE_CAMERA);
    BOOST_CHECK(r->value.distortion == camera::EDISTORTION::DISTORTION_RADIALK3);
    BOOST_CHECK(r->origin == EModelOrigin::Lcp);
}

BOOST_AUTO_TEST_CASE(lcpModelFisheye)
{
    const LensParam lp = makeLens(true);
    const auto r = ModelFromLcp().provide(sfmData::View(), &lp);
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK(r->value.distortion == camera::EDISTORTION::DISTORTION_FISHEYE);
}

BOOST_AUTO_TEST_CASE(noProfileNoLcpModel)
{
    const LensParam empty;
    BOOST_CHECK(!ModelFromLcp().provide(sfmData::View(), nullptr).has_value());
    BOOST_CHECK(!ModelFromLcp().provide(sfmData::View(), &empty).has_value());
}

BOOST_AUTO_TEST_CASE(fisheyeFov)
{
    const auto r = ModelFisheyeFov(120.0).provide(sfmData::View(), nullptr);
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK(r->value.distortion == camera::EDISTORTION::DISTORTION_FISHEYE);
    BOOST_CHECK(r->origin == EModelOrigin::FisheyeFov);
    BOOST_CHECK(!ModelFisheyeFov(90.0).provide(sfmData::View(), nullptr).has_value());
}

BOOST_AUTO_TEST_CASE(fallbackRadialK3)
{
    const auto r = ModelPinholeRadialK3().provide(sfmData::View(), nullptr);
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK(r->value.type == camera::EINTRINSIC::PINHOLE_CAMERA);
    BOOST_CHECK(r->value.distortion == camera::EDISTORTION::DISTORTION_RADIALK3);
    BOOST_CHECK(r->origin == EModelOrigin::Default);
}

BOOST_AUTO_TEST_CASE(userDefaultModel)
{
    const auto r = ModelUserDefault(camera::EINTRINSIC::PINHOLE_CAMERA, camera::EDISTORTION::DISTORTION_NONE).provide(sfmData::View(), nullptr);
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK(r->origin == EModelOrigin::User);
}

BOOST_AUTO_TEST_CASE(goProFisheye)
{
    sfmData::View goPro;
    goPro.getImage().addMetadata("Make", "GoPro");
    const auto r = ModelGoPro().provide(goPro, nullptr);
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK(r->value.type == camera::EINTRINSIC::PINHOLE_CAMERA);
    BOOST_CHECK(r->value.distortion == camera::EDISTORTION::DISTORTION_FISHEYE);
    BOOST_CHECK(r->origin == EModelOrigin::GoPro);

    sfmData::View canon;
    canon.getImage().addMetadata("Make", "Canon");
    BOOST_CHECK(!ModelGoPro().provide(canon, nullptr).has_value());
    BOOST_CHECK(!ModelGoPro().provide(sfmData::View(), nullptr).has_value());
}

BOOST_AUTO_TEST_CASE(originToString)
{
    BOOST_CHECK_EQUAL(EModelOrigin_enumToString(EModelOrigin::Lcp), "Lcp");
    BOOST_CHECK_EQUAL(EModelOrigin_enumToString(EModelOrigin::User), "User");
    BOOST_CHECK_EQUAL(EModelOrigin_enumToString(EModelOrigin::GoPro), "GoPro");
    BOOST_CHECK_EQUAL(EModelOrigin_enumToString(EModelOrigin::FisheyeFov), "FisheyeFov");
    BOOST_CHECK_EQUAL(EModelOrigin_enumToString(EModelOrigin::Default), "Default");
}
