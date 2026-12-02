// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/cameraInit/distortion/DistortionSources.hpp>

#define BOOST_TEST_MODULE cameraInitDistortion

#include <boost/test/unit_test.hpp>
#include <boost/test/tools/floating_point_comparison.hpp>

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

sfmData::View makeView(const std::string& make)
{
    sfmData::View v;
    v.getImage().addMetadata("Make", make);
    return v;
}

}  // namespace

BOOST_AUTO_TEST_CASE(lcpDistortionRadial)
{
    const LensParam lp = makeLens(false);
    const ModelChoice m{camera::EINTRINSIC::PINHOLE_CAMERA, camera::EDISTORTION::DISTORTION_RADIALK3};
    const auto r = DistortionFromLcp().provide(makeView("Canon"), m, &lp);
    BOOST_REQUIRE(r.has_value());
    BOOST_REQUIRE_EQUAL(r->value.size(), 3u);
    BOOST_CHECK_SMALL(r->value[0] - (0.01), 1e-7);
    BOOST_CHECK_SMALL(r->value[1] - (-0.02), 1e-7);
    BOOST_CHECK_SMALL(r->value[2] - (0.003), 1e-7);
    BOOST_CHECK(r->origin == EDistortionOrigin::Lcp);
}

BOOST_AUTO_TEST_CASE(lcpDistortionFisheye)
{
    const LensParam lp = makeLens(true);
    const ModelChoice m{camera::EINTRINSIC::PINHOLE_CAMERA, camera::EDISTORTION::DISTORTION_FISHEYE};
    const auto r = DistortionFromLcp().provide(makeView("Canon"), m, &lp);
    BOOST_REQUIRE(r.has_value());
    BOOST_REQUIRE_EQUAL(r->value.size(), 4u);
    BOOST_CHECK_SMALL(r->value[0] - 0.1, 1e-7);
    BOOST_CHECK_SMALL(r->value[1] - 0.2, 1e-7);
    BOOST_CHECK_EQUAL(r->value[2], 0.0);
    BOOST_CHECK_EQUAL(r->value[3], 0.0);
}

BOOST_AUTO_TEST_CASE(lcpDistortionSkippedForCustom)
{
    const LensParam lp = makeLens(false);
    const ModelChoice m{camera::EINTRINSIC::PINHOLE_CAMERA, camera::EDISTORTION::DISTORTION_RADIALK3};
    BOOST_CHECK(!DistortionFromLcp().provide(makeView("Custom"), m, &lp).has_value());
    BOOST_CHECK(!DistortionFromLcp().provide(makeView("Canon"), m, nullptr).has_value());
}

BOOST_AUTO_TEST_CASE(goProFisheye)
{
    const ModelChoice m{camera::EINTRINSIC::PINHOLE_CAMERA, camera::EDISTORTION::DISTORTION_FISHEYE};
    const auto r = DistortionGoPro().provide(makeView("GoPro"), m, nullptr);
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK((r->value == std::vector<double>{0.0524, 0.0094, -0.0037, -0.0004}));
    BOOST_CHECK(!DistortionGoPro().provide(makeView("Canon"), m, nullptr).has_value());

    const ModelChoice m1{camera::EINTRINSIC::PINHOLE_CAMERA, camera::EDISTORTION::DISTORTION_FISHEYE1};
    const auto r1 = DistortionGoPro().provide(makeView("GoPro"), m1, nullptr);
    BOOST_REQUIRE(r1.has_value());
    BOOST_CHECK((r1->value == std::vector<double>{1.04}));
}

BOOST_AUTO_TEST_CASE(zeroDistortion)
{
    const ModelChoice m{camera::EINTRINSIC::PINHOLE_CAMERA, camera::EDISTORTION::DISTORTION_RADIALK3};
    const auto r = DistortionZero().provide(sfmData::View(), m, nullptr);
    BOOST_REQUIRE(r.has_value());
    BOOST_CHECK(r->value.empty());
    BOOST_CHECK(r->origin == EDistortionOrigin::None);
}

BOOST_AUTO_TEST_CASE(originToString)
{
    BOOST_CHECK_EQUAL(EDistortionOrigin_enumToString(EDistortionOrigin::Lcp), "Lcp");
    BOOST_CHECK_EQUAL(EDistortionOrigin_enumToString(EDistortionOrigin::GoPro), "GoPro");
    BOOST_CHECK_EQUAL(EDistortionOrigin_enumToString(EDistortionOrigin::None), "None");
}
