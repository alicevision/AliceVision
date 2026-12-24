// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/cameraInit/IntrinsicBuilder.hpp>
#include <aliceVision/cameraInit/GroupingKey.hpp>
#include <aliceVision/camera/IntrinsicScaleOffsetDisto.hpp>

#define BOOST_TEST_MODULE cameraInitBuilder

#include <boost/test/unit_test.hpp>

#include <vector>

using namespace aliceVision;
using namespace aliceVision::cameraInit;

namespace {

sfmData::View makeView(std::size_t w = 6000, std::size_t h = 4000)
{
    sfmData::View v;
    v.getImage().setImagePath("/a/b/img.jpg");
    v.getImage().setWidth(w);
    v.getImage().setHeight(h);
    return v;
}

const SensorSize sensor36{36.0, 24.0};
const ModelChoice pinholeK3{camera::EINTRINSIC::PINHOLE_CAMERA, camera::EDISTORTION::DISTORTION_RADIALK3};
const Resolved<std::vector<double>, EDistortionOrigin> noDisto{{}, EDistortionOrigin::None};

std::optional<Resolved<double, EFocalOrigin>> focal(double mm, EFocalOrigin o = EFocalOrigin::Exif) { return Resolved<double, EFocalOrigin>{mm, o}; }

}  // namespace

BOOST_AUTO_TEST_CASE(focalPixels)
{
    const auto v = makeView();
    const auto i = buildIntrinsic(v, sensor36, camera::EInitMode::ESTIMATED, focal(50), pinholeK3, noDisto, "s", BuilderDefaults());
    const auto sc = std::dynamic_pointer_cast<camera::IntrinsicScaleOffset>(i);
    BOOST_REQUIRE(sc);
    BOOST_CHECK_CLOSE(sc->getScale().y(), 50.0 / 36.0 * 6000.0, 1e-6);
    BOOST_CHECK_CLOSE(sc->getScale().x(), 50.0 / 36.0 * 6000.0, 1e-6);
    BOOST_CHECK_CLOSE(i->sensorWidth(), 36.0, 1e-9);
    BOOST_CHECK_CLOSE(i->sensorHeight(), 24.0, 1e-9);
    BOOST_CHECK_EQUAL(i->serialNumber(), "s");
}

BOOST_AUTO_TEST_CASE(pixelAspectRatioFromMetadata)
{
    auto v = makeView();
    BOOST_CHECK_CLOSE(cameraInit::pixelAspectRatio(v, BuilderDefaults{2.0}), 0.5, 1e-9);  // 1 / focalRatio without metadata
    v.getImage().addMetadata("PixelAspectRatio", "2");
    BOOST_CHECK_CLOSE(cameraInit::pixelAspectRatio(v, BuilderDefaults{4.0}), 2.0, 1e-9);  // metadata wins
    const auto i = buildIntrinsic(v, sensor36, camera::EInitMode::ESTIMATED, focal(50), pinholeK3, noDisto, "s", BuilderDefaults());
    const auto sc = std::dynamic_pointer_cast<camera::IntrinsicScaleOffset>(i);
    BOOST_CHECK_CLOSE(sc->getScale().x(), sc->getScale().y() / 2.0, 1e-6);
}

BOOST_AUTO_TEST_CASE(lcpKeepsParAndOffset)
{
    auto v = makeView();
    v.getImage().addMetadata("PixelAspectRatio", "2");
    BuilderDefaults d;
    d.offsetX = 5;
    d.offsetY = -3;
    const Resolved<std::vector<double>, EDistortionOrigin> disto{{0.01, 0.0, 0.0}, EDistortionOrigin::Lcp};
    const auto i = buildIntrinsic(v, sensor36, camera::EInitMode::ESTIMATED, focal(50), pinholeK3, disto, "s", d);
    const auto sc = std::dynamic_pointer_cast<camera::IntrinsicScaleOffsetDisto>(i);
    BOOST_REQUIRE(sc);
    BOOST_CHECK_CLOSE(sc->getScale().x(), sc->getScale().y() / 2.0, 1e-6);
    BOOST_CHECK_CLOSE(sc->getOffset().x(), 5.0, 1e-9);
    BOOST_CHECK_CLOSE(sc->getOffset().y(), -3.0, 1e-9);
    BOOST_CHECK_CLOSE(sc->getDistortionParams()[0], 0.01, 1e-9);
    BOOST_CHECK(sc->getDistortionInitializationMode() == camera::EInitMode::ESTIMATED);
}

BOOST_AUTO_TEST_CASE(distortionNoneMode)
{
    const auto i = buildIntrinsic(makeView(), sensor36, camera::EInitMode::ESTIMATED, focal(50), pinholeK3, noDisto, "s", BuilderDefaults());
    BOOST_CHECK(i->getDistortionInitializationMode() == camera::EInitMode::NONE);
}

BOOST_AUTO_TEST_CASE(initModes)
{
    BuilderDefaults d;
    d.providedInitMode = camera::EInitMode::CALIBRATED;
    BOOST_CHECK(initMode(ESensorOrigin::Database, focal(50, EFocalOrigin::Exif), d) == camera::EInitMode::ESTIMATED);
    BOOST_CHECK(initMode(ESensorOrigin::Default, focal(50, EFocalOrigin::Exif), d) == camera::EInitMode::UNKNOWN);
    BOOST_CHECK(initMode(ESensorOrigin::Database, focal(50, EFocalOrigin::UserFocal), d) == camera::EInitMode::UNKNOWN);
    BOOST_CHECK(initMode(ESensorOrigin::Provided, focal(50, EFocalOrigin::Provided), d) == camera::EInitMode::CALIBRATED);
    BOOST_CHECK(initMode(ESensorOrigin::Provided, focal(50, EFocalOrigin::Exif), d) == camera::EInitMode::ESTIMATED);
    BOOST_CHECK(initMode(ESensorOrigin::Database, std::nullopt, d) == camera::EInitMode::UNKNOWN);

    const auto v = makeView();
    const auto est = buildIntrinsic(v, sensor36, initMode(ESensorOrigin::Database, focal(50), d), focal(50), pinholeK3, noDisto, "s", d);
    BOOST_CHECK(est->getInitializationMode() == camera::EInitMode::ESTIMATED);
    BOOST_CHECK_GT(std::dynamic_pointer_cast<camera::IntrinsicScaleOffset>(est)->getInitialScale().y(), 0.0);

    const auto unk = buildIntrinsic(v,
                                    sensor36,
                                    initMode(ESensorOrigin::Database, focal(50, EFocalOrigin::UserFocal), d),
                                    focal(50, EFocalOrigin::UserFocal),
                                    pinholeK3,
                                    noDisto,
                                    "s",
                                    d);
    BOOST_CHECK(unk->getInitializationMode() == camera::EInitMode::UNKNOWN);
    BOOST_CHECK_LE(std::dynamic_pointer_cast<camera::IntrinsicScaleOffset>(unk)->getInitialScale().y(), 0.0);
}

BOOST_AUTO_TEST_CASE(noFocal)
{
    const auto i = buildIntrinsic(makeView(), sensor36, camera::EInitMode::UNKNOWN, std::nullopt, pinholeK3, noDisto, "s", BuilderDefaults());
    const auto sc = std::dynamic_pointer_cast<camera::IntrinsicScaleOffset>(i);
    BOOST_REQUIRE(sc);
    BOOST_CHECK_EQUAL(sc->getScale().x(), -1.0);
    BOOST_CHECK_EQUAL(sc->getScale().y(), -1.0);
    BOOST_CHECK_LE(sc->getInitialScale().y(), 0.0);
}

BOOST_AUTO_TEST_CASE(keyDeterministic)
{
    const auto v = makeView();
    const BuilderDefaults d;
    const auto m = camera::EInitMode::ESTIMATED;
    BOOST_CHECK_EQUAL(groupingKey(v, sensor36, focal(50), pinholeK3, {}, "s", m, d), groupingKey(v, sensor36, focal(50), pinholeK3, {}, "s", m, d));
    BOOST_CHECK_NE(groupingKey(v, sensor36, focal(50), pinholeK3, {}, "s", m, d), groupingKey(v, sensor36, focal(35), pinholeK3, {}, "s", m, d));
    BOOST_CHECK_NE(groupingKey(v, sensor36, focal(50), pinholeK3, {}, "s", m, d), groupingKey(v, sensor36, std::nullopt, pinholeK3, {}, "s", m, d));
}

BOOST_AUTO_TEST_CASE(keyLensSplits)
{
    auto a = makeView();
    auto b = makeView();
    a.getImage().addMetadata("Exif:LensModel", "A");
    b.getImage().addMetadata("Exif:LensModel", "B");
    const BuilderDefaults d;
    const auto m = camera::EInitMode::ESTIMATED;
    BOOST_CHECK_NE(groupingKey(a, sensor36, focal(50), pinholeK3, {}, "s", m, d), groupingKey(b, sensor36, focal(50), pinholeK3, {}, "s", m, d));
    const auto v = makeView();
    BOOST_CHECK_NE(groupingKey(v, sensor36, focal(50), pinholeK3, {0.01}, "s", m, d),
                   groupingKey(v, sensor36, focal(50), pinholeK3, {0.02}, "s", m, d));
}

BOOST_AUTO_TEST_CASE(keyInitModeSplits)
{
    const auto v = makeView();
    const BuilderDefaults d;
    BOOST_CHECK_NE(groupingKey(v, sensor36, focal(50), pinholeK3, {}, "s", camera::EInitMode::ESTIMATED, d),
                   groupingKey(v, sensor36, focal(50), pinholeK3, {}, "s", camera::EInitMode::UNKNOWN, d));
}

BOOST_AUTO_TEST_CASE(keyParallelStable)
{
    const auto v = makeView();
    const BuilderDefaults d;
    std::vector<IndexT> keys(1000);
#pragma omp parallel for
    for (int i = 0; i < 1000; ++i)
    {
        keys[i] = groupingKey(v, sensor36, focal(50), pinholeK3, {0.01}, "s", camera::EInitMode::ESTIMATED, d);
    }
    for (const IndexT k : keys)
    {
        BOOST_CHECK_EQUAL(k, keys[0]);
    }
}
