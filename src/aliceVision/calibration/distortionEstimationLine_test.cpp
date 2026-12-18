// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/calibration/distortionEstimationLine.hpp>
#include <aliceVision/calibration/distortionEstimation_test_common.hpp>
#include <aliceVision/camera/UndistortionRadial.hpp>
#include <aliceVision/camera/camera.hpp>

#define BOOST_TEST_MODULE distortionEstimationLine
#include <boost/test/unit_test.hpp>
#include <boost/test/tools/floating_point_comparison.hpp>
#include <aliceVision/unitTest.hpp>

#include <cmath>
#include <memory>
#include <vector>

using namespace aliceVision;
using namespace aliceVision::calibration;
using namespace aliceVision::calibration::test;

namespace {

/**
 * @brief Grid of slightly rotated horizontal and vertical physical lines, distorted by a radial sensor.
 * Line parameters are initialized from the distorted end points only.
 */
std::vector<LineWithPoints> radialLines(const RadialSensor& sensor)
{
    const double rotation = 3.0 * M_PI / 180.0;
    const Vec2 u(std::cos(rotation), std::sin(rotation));
    const Vec2 v(-u.y(), u.x());

    std::vector<LineWithPoints> result;
    for (int direction = 0; direction < 2; ++direction)
    {
        const Vec2 along = direction == 0 ? u : v;
        const Vec2 across = direction == 0 ? v : u;

        for (double offset = -0.6; offset <= 0.6001; offset += 0.1)
        {
            LineWithPoints line;
            for (double t = -1.2; t <= 1.2001; t += 0.02)
            {
                // Straight line in normalized undistorted desqueezed coordinates
                const Vec2 p = sensor.distort(sensor.unnormalize(across * offset + along * t));
                if (sensor.inside(p))
                {
                    line.points.push_back({p, 0.0});
                }
            }

            if (line.points.size() < 10)
            {
                continue;
            }

            // Initial line from the distorted end points, in desqueezed pixel coordinates (y / pa)
            const double pa = sensor.pixelAspectRatio;
            const Vec2 a(line.points.front().center.x(), line.points.front().center.y() / pa);
            const Vec2 b(line.points.back().center.x(), line.points.back().center.y() / pa);
            const Vec2 dir = (b - a).normalized();
            const Vec2 normal(-dir.y(), dir.x());
            line.angle = std::atan2(normal.y(), normal.x());
            line.dist = normal.dot(a);

            result.push_back(line);
        }
    }
    return result;
}


/**
 * @brief Ground truth parameters for each undistortion model, initial values and locks used by distortionCalibration.
 */
struct ModelCase
{
    camera::EUNDISTORTION type;
    std::vector<double> truth;
    std::vector<double> initial;
    std::vector<bool> locks;
    // Parameters acting as a linear map on the undistorted image keep lines straight: lines cannot observe them
    std::vector<bool> unobservable;
    // Locks of the estimations run before the final one (lines only first, as in distortionCalibration)
    std::vector<std::vector<bool>> firstSteps = {};
};

const std::vector<ModelCase> allModels = {
  {camera::EUNDISTORTION::UNDISTORTION_RADIALK3, {-0.12, 0.025, -0.004}, {0.0, 0.0, 0.0}, {false, false, false}, {false, false, false}},
  {camera::EUNDISTORTION::UNDISTORTION_3DECLASSICLD,
   {-0.08, 1.02, 0.01, -0.015, 0.01},
   {0.0, 1.0, 0.0, 0.0, 0.0},
   {false, false, false, false, false},
   {false, false, false, false, false}},
  {camera::EUNDISTORTION::UNDISTORTION_3DERADIAL4,
   {-0.08, 0.002, -0.003, 0.01, 0.001, -0.001, 0.3, 0.02},
   {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
   {false, false, false, false, false, false, false, false},
   // Cylindric direction and bending
   {false, false, false, false, false, false, true, true}},
  // Squeeze cannot be observed from lines: locked to 1
  {camera::EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4,
   {-0.08, -0.07, 0.01, -0.01, 0.01, 0.012, 0.002, -0.002, 0.001, 0.001, 0.01, 1.0, 1.0},
   {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0},
   {false, false, false, false, false, false, false, false, false, false, false, true, true},
   {false, false, false, false, false, false, false, false, false, false, false, false, false}},
  // 3deanamorphic4 followed by the tan step of a wide lens (F = 1): squeeze locked as above.
  // F locked at its true value: lines alone determine F only weakly (see distortionEstimationLine_fisheyeFreeF_straightensLines)
  {camera::EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4FISHEYE,
   {-0.08, -0.07, 0.01, -0.01, 0.01, 0.012, 0.002, -0.002, 0.001, 0.001, 0.01, 1.0, 1.0, 1.0},
   {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0},
   {false, false, false, false, false, false, false, false, false, false, false, true, true, true},
   {false, false, false, false, false, false, false, false, false, false, false, false, false, false},
   {{true, true, true, true, true, true, true, true, true, true, true, true, true, true}}},
};


/**
 * @brief Grid of slightly rotated straight lines in undistorted sensor coordinates, distorted by a ground truth model.
 * Line parameters are initialized from the distorted end points only.
 */
std::vector<LineWithPoints> distortedLines(const camera::Undistortion& truth)
{
    const double width = truth.getSize().x();
    const double height = truth.getSize().y();
    const double pa = truth.getPixelAspectRatio();
    const Vec2 center(width / 2.0, height / 2.0);

    const double rotation = 3.0 * M_PI / 180.0;
    const Vec2 u(std::cos(rotation), std::sin(rotation));
    const Vec2 v(-u.y(), u.x());

    std::vector<LineWithPoints> result;
    for (int direction = 0; direction < 2; ++direction)
    {
        const Vec2 along = direction == 0 ? u : v;
        const Vec2 across = direction == 0 ? v : u;

        for (double offset = -0.45; offset <= 0.4501; offset += 0.075)
        {
            LineWithPoints line;
            for (double t = -0.7; t <= 0.7001; t += 0.01)
            {
                const Vec2 p = truth.inverse(center + (across * offset + along * t) * width);
                if (p.x() >= 0.0 && p.y() >= 0.0 && p.x() < width && p.y() < height)
                {
                    line.points.push_back({p, 0.0});
                }
            }

            if (line.points.size() < 10)
            {
                continue;
            }

            const Vec2 a(line.points.front().center.x(), line.points.front().center.y() / pa);
            const Vec2 b(line.points.back().center.x(), line.points.back().center.y() / pa);
            const Vec2 dir = (b - a).normalized();
            const Vec2 normal(-dir.y(), dir.x());
            line.angle = std::atan2(normal.y(), normal.x());
            line.dist = normal.dot(a);

            result.push_back(line);
        }
    }
    return result;
}

void checkRecovery(const RadialSensor& sensor)
{
    std::vector<LineWithPoints> lines = radialLines(sensor);
    BOOST_REQUIRE_GT(lines.size(), 10);

    std::shared_ptr<camera::Undistortion> undistortion = sensor.makeUndistortion();

    Statistics statistics;
    BOOST_REQUIRE(estimate(undistortion, statistics, lines, true, false, noLock));

    const std::vector<double>& params = undistortion->getParameters();
    BOOST_TEST_MESSAGE("pa=" << sensor.pixelAspectRatio << " desqueezed=" << sensor.isDesqueezed << " max residual=" << statistics.max << " k=" << params[0]
                             << " " << params[1] << " " << params[2]);
    BOOST_CHECK_SMALL(statistics.max, 1e-3);
    BOOST_CHECK_SMALL(params[0] - sensor.k1, 1e-4);
    BOOST_CHECK_SMALL(params[1] - sensor.k2, 1e-4);
    BOOST_CHECK_SMALL(params[2] - sensor.k3, 1e-4);
}

}  // namespace

// Test summary:
// - Generate a grid of physical straight lines (distorted points only) on a 1600x1200 sensor, square pixels
//   - the ground truth is a radial k1/k2/k3 distortion written independently of camera::Undistortion
//     (radial only on purpose: see RadialSensor in distortionEstimation_test_common.hpp)
//   - the sensor squeezes the width by the pixel aspect ratio: physical (X, Y) lands at sensor pixel (X / pa, Y)
// - Estimate an UndistortionRadialK3 starting from zero parameters (distortion center locked)
// - Check that the residual is negligible and that k1, k2, k3 are recovered
BOOST_AUTO_TEST_CASE(distortionEstimationLine_recover_squarePixels)
{
    checkRecovery(makeSensor(1.0, false));
}

// Test summary:
// - Generate a grid of physical straight lines (distorted points only) on a 1600x1200 sensor, pixel aspect ratio 1.33
//   - the ground truth is a radial k1/k2/k3 distortion written independently of camera::Undistortion
//     (radial only on purpose: see RadialSensor in distortionEstimation_test_common.hpp)
//   - the sensor squeezes the width by the pixel aspect ratio: physical (X, Y) lands at sensor pixel (X / pa, Y)
// - Estimate an UndistortionRadialK3 starting from zero parameters (distortion center locked)
// - Check that the residual is negligible and that k1, k2, k3 are recovered
BOOST_AUTO_TEST_CASE(distortionEstimationLine_recover_anamorphic133)
{
    checkRecovery(makeSensor(1.33, false));
}

// Test summary:
// - Generate a grid of physical straight lines (distorted points only) on a 1600x1200 sensor, pixel aspect ratio 2
//   - the ground truth is a radial k1/k2/k3 distortion written independently of camera::Undistortion
//     (radial only on purpose: see RadialSensor in distortionEstimation_test_common.hpp)
//   - the sensor squeezes the width by the pixel aspect ratio: physical (X, Y) lands at sensor pixel (X / pa, Y)
// - Estimate an UndistortionRadialK3 starting from zero parameters (distortion center locked)
// - Check that the residual is negligible and that k1, k2, k3 are recovered
BOOST_AUTO_TEST_CASE(distortionEstimationLine_recover_anamorphic2)
{
    checkRecovery(makeSensor(2.0, false));
}

// Test summary:
// - Generate a grid of physical straight lines (distorted points only) on a 1600x1200 sensor, pixel aspect ratio 2 on an image already desqueezed (square pixels)
//   - the ground truth is a radial k1/k2/k3 distortion written independently of camera::Undistortion
//     (radial only on purpose: see RadialSensor in distortionEstimation_test_common.hpp)
//   - the sensor squeezes the width by the pixel aspect ratio: physical (X, Y) lands at sensor pixel (X / pa, Y)
// - Estimate an UndistortionRadialK3 flagged as desqueezed starting from zero parameters (distortion center locked)
// - Check that the residual is negligible and that k1, k2, k3 are recovered
BOOST_AUTO_TEST_CASE(distortionEstimationLine_recover_anamorphic2_desqueezed)
{
    checkRecovery(makeSensor(2.0, true));
}

// Test summary:
// - Generate distorted lines on a sensor with a pixel aspect ratio of 2
// - Estimate an UndistortionRadialK3 assuming square pixels
// - Check that the lines cannot be straightened (residual > 1 pixel): the pixel aspect ratio is required
BOOST_AUTO_TEST_CASE(distortionEstimationLine_wrongPixelAspectRatio_cannotStraighten)
{
    // Lines bent on a 2x anamorphic sensor cannot be straightened by a radial model on square pixels
    const RadialSensor sensor = makeSensor(2.0, false);
    std::vector<LineWithPoints> lines = radialLines(sensor);

    auto undistortion = std::make_shared<camera::UndistortionRadialK3>(1600, 1200);

    Statistics statistics;
    BOOST_REQUIRE(estimate(undistortion, statistics, lines, true, false, noLock));

    BOOST_TEST_MESSAGE("max residual with wrong pa=" << statistics.max);
    BOOST_CHECK_GT(statistics.max, 1.0);
}

// Test summary:
// - Generate distorted lines on a sensor with a pixel aspect ratio of 2
// - Estimate with k2 locked to a wrong value (0.05), the distortion center locked to (3, -2) and line angles locked
// - Check that k2, the center and every line angle are exactly unchanged while k1 is estimated
BOOST_AUTO_TEST_CASE(distortionEstimationLine_lockedParameters_unchanged)
{
    const RadialSensor sensor = makeSensor(2.0, false);
    std::vector<LineWithPoints> lines = radialLines(sensor);

    std::shared_ptr<camera::Undistortion> undistortion = sensor.makeUndistortion();
    undistortion->setParameters({0.0, 0.05, 0.0});
    undistortion->setOffset(Vec2(3.0, -2.0));

    std::vector<double> anglesBefore;
    for (const auto& l : lines)
    {
        anglesBefore.push_back(l.angle);
    }

    Statistics statistics;
    BOOST_REQUIRE(estimate(undistortion, statistics, lines, true, true, {false, true, false}));

    BOOST_CHECK_EQUAL(undistortion->getParameters()[1], 0.05);
    BOOST_CHECK_NE(undistortion->getParameters()[0], 0.0);
    BOOST_CHECK_EQUAL(undistortion->getOffset().x(), 3.0);
    BOOST_CHECK_EQUAL(undistortion->getOffset().y(), -2.0);
    for (std::size_t i = 0; i < lines.size(); ++i)
    {
        BOOST_CHECK_EQUAL(lines[i].angle, anglesBefore[i]);
    }
}

// Test summary:
// - Generate distorted lines on a square pixel sensor whose distortion center is the image center
// - Start the estimation from a wrong center (5, -4) with the center unlocked
// - Check that both axes of the center move toward the true center
BOOST_AUTO_TEST_CASE(distortionEstimationLine_unlockedCenter_movesTowardTruth)
{
    const RadialSensor sensor = makeSensor(1.0, false);
    std::vector<LineWithPoints> lines = radialLines(sensor);

    std::shared_ptr<camera::Undistortion> undistortion = sensor.makeUndistortion();
    const Vec2 wrongCenter(5.0, -4.0);
    undistortion->setOffset(wrongCenter);

    Statistics statistics;
    BOOST_REQUIRE(estimate(undistortion, statistics, lines, false, false, noLock));

    const Vec2 offset = undistortion->getOffset();
    BOOST_TEST_MESSAGE("estimated center offset=" << offset.transpose());
    BOOST_CHECK_LT(std::abs(offset.x()), std::abs(wrongCenter.x()));
    BOOST_CHECK_LT(std::abs(offset.y()), std::abs(wrongCenter.y()));
}

// Test summary:
// - Check that estimation fails on: a null undistortion, an empty set of lines,
//   a lock vector whose size does not match the number of parameters
BOOST_AUTO_TEST_CASE(distortionEstimationLine_invalidInput_fails)
{
    const RadialSensor sensor = makeSensor(1.0, false);
    std::shared_ptr<camera::Undistortion> undistortion = sensor.makeUndistortion();
    std::vector<LineWithPoints> lines = radialLines(sensor);
    std::vector<LineWithPoints> noLines;
    Statistics statistics;

    BOOST_CHECK(!estimate(nullptr, statistics, lines, true, false, noLock));
    BOOST_CHECK(!estimate(undistortion, statistics, noLines, true, false, noLock));
    BOOST_CHECK(!estimate(undistortion, statistics, lines, true, false, {false, false}));
}

// Test summary:
// - Generate straight lines distorted with the inverse of a ground truth undistortion model
//   - for each undistortion model: radialk3, 3declassicld, 3deradial4, 3deanamorphic4, 3deanamorphic4fisheye
//   - for each sensor: pixel aspect ratio 1, 1.33, 2, and 1.33, 2 on already desqueezed images
// - Estimate the same model starting from the initial values and locks used by distortionCalibration
//   (3deanamorphic4 squeeze is locked as it cannot be observed from lines)
// - Check that the lines are straightened (negligible residual) and that the parameters are recovered,
//   except 3deradial4 cylindric direction and bending which keep lines straight and cannot be observed
BOOST_AUTO_TEST_CASE(distortionEstimationLine_recover_allModels)
{
    for (const ModelCase& model : allModels)
    {
        for (const SensorCase& sensor : allSensors)
        {
            BOOST_TEST_CONTEXT("model=" << camera::EUNDISTORTION_enumToString(model.type) << " pa=" << sensor.pixelAspectRatio
                                         << " desqueezed=" << sensor.isDesqueezed)
            {
                const std::shared_ptr<camera::Undistortion> truth = makeModel(model.type, model.truth, sensor);
                std::vector<LineWithPoints> lines = distortedLines(*truth);
                BOOST_REQUIRE_GT(lines.size(), 10);

                std::shared_ptr<camera::Undistortion> undistortion = makeModel(model.type, model.initial, sensor);

                Statistics statistics;
                for (const std::vector<bool>& locks : model.firstSteps)
                {
                    BOOST_REQUIRE(estimate(undistortion, statistics, lines, true, false, locks));
                }
                BOOST_REQUIRE(estimate(undistortion, statistics, lines, true, false, model.locks));

                const std::vector<double>& params = undistortion->getParameters();
                std::stringstream ss;
                for (std::size_t i = 0; i < params.size(); ++i)
                {
                    ss << " " << params[i] - model.truth[i];
                }
                BOOST_TEST_MESSAGE(camera::EUNDISTORTION_enumToString(model.type) << " pa=" << sensor.pixelAspectRatio << " desqueezed=" << sensor.isDesqueezed << " max residual=" << statistics.max
                                                                                  << " param errors:" << ss.str());
                BOOST_CHECK_SMALL(statistics.max, 1e-3);

                for (std::size_t i = 0; i < params.size(); ++i)
                {
                    if (model.unobservable[i])
                    {
                        continue;
                    }
                    BOOST_TEST_CONTEXT("param " << i)
                    {
                        BOOST_CHECK_SMALL(params[i] - model.truth[i], 1e-4);
                    }
                }
            }
        }
    }
}

// Test summary:
// - Tan step only (no polynomial, F = 1): distorted pixels are the pixels before the tan step
// - Move one point of the rightmost (almost vertical) line by 0.5 pixel across the line, in the distorted image
// - Estimate the lines with the model locked: the error statistics are expressed before the tan step,
//   so the moved point is reported at about 0.5 pixel, not at 0.5 times the radial stretch (about 1.5 there)
BOOST_AUTO_TEST_CASE(distortionEstimationLine_fisheyeStatistics_beforeTanStep)
{
    const SensorCase sensor = {1.0, false};
    const std::vector<double> params = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0};
    const std::shared_ptr<camera::Undistortion> truth = makeModel(camera::EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4FISHEYE, params, sensor);
    std::vector<LineWithPoints> lines = distortedLines(*truth);

    // Rightmost line, and its point closest to the image middle row
    std::size_t idLine = 0;
    for (std::size_t i = 0; i < lines.size(); ++i)
    {
        if (lines[i].points.front().center.x() + lines[i].points.back().center.x() >
            lines[idLine].points.front().center.x() + lines[idLine].points.back().center.x())
        {
            idLine = i;
        }
    }
    std::vector<PointWithScale>& points = lines[idLine].points;
    std::size_t idPoint = 0;
    for (std::size_t i = 0; i < points.size(); ++i)
    {
        if (std::abs(points[i].center.y() - 600.0) < std::abs(points[idPoint].center.y() - 600.0))
        {
            idPoint = i;
        }
    }
    BOOST_REQUIRE_GT(points[idPoint].center.x(), 1400.0);
    points[idPoint].center.x() += 0.5;

    const std::vector<bool> locks(params.size(), true);
    std::shared_ptr<camera::Undistortion> undistortion = makeModel(camera::EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4FISHEYE, params, sensor);
    Statistics statistics;
    BOOST_REQUIRE(estimate(undistortion, statistics, lines, true, false, locks));

    BOOST_TEST_MESSAGE("max residual=" << statistics.max);
    BOOST_CHECK_GT(statistics.max, 0.4);
    BOOST_CHECK_LT(statistics.max, 0.6);
}

// Test summary:
// - Lines distorted by 3deanamorphic4fisheye (F = 1), estimation with the steps of distortionCalibration:
//   lines only, degree 2 coefficients, then all the coefficients and F (starting from F = 1.2)
// - F and the polynomial are strongly correlated when observed by lines only: solutions with F up to 50% off
//   straighten the lines to a few hundredths of a pixel, below the detection noise (the synthetic boards of
//   distortionEstimationGeometry_test do not separate them either). F is only determined when the polynomial cannot
//   represent the tan step (distortionEstimationLine_fisheye_recoversWideLens). Check that the lines are straightened.
BOOST_AUTO_TEST_CASE(distortionEstimationLine_fisheyeFreeF_straightensLines)
{
    const camera::EUNDISTORTION type = camera::EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4FISHEYE;
    const std::vector<double> truthParams = {-0.08, -0.07, 0.01, -0.01, 0.01, 0.012, 0.002, -0.002, 0.001, 0.001, 0.01, 1.0, 1.0, 1.0};
    const std::vector<double> initialParams = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.2};
    const std::vector<std::vector<bool>> steps = {
      {true, true, true, true, true, true, true, true, true, true, true, true, true, true},
      {false, false, false, false, true, true, true, true, true, true, true, true, true, true},
      {false, false, false, false, false, false, false, false, false, false, true, true, true, false},
    };

    for (const SensorCase& sensor : allSensors)
    {
        BOOST_TEST_CONTEXT("pa=" << sensor.pixelAspectRatio << " desqueezed=" << sensor.isDesqueezed)
        {
            const std::shared_ptr<camera::Undistortion> truth = makeModel(type, truthParams, sensor);
            std::vector<LineWithPoints> lines = distortedLines(*truth);
            std::shared_ptr<camera::Undistortion> undistortion = makeModel(type, initialParams, sensor);

            Statistics statistics;
            for (const std::vector<bool>& locks : steps)
            {
                BOOST_REQUIRE(estimate(undistortion, statistics, lines, true, false, locks));
            }

            const double F = undistortion->getParameters()[13];
            BOOST_TEST_MESSAGE("pa=" << sensor.pixelAspectRatio << " desqueezed=" << sensor.isDesqueezed << " max residual=" << statistics.max
                                     << " F=" << F);
            BOOST_CHECK_LT(statistics.max, 0.1);
            BOOST_CHECK(F > 0.5 && F < 2.0);
        }
    }
}

// Test summary:
// - Lines distorted by the tan step of a very wide lens only (F = 0.6, no polynomial): the case of the target lenses,
//   which a degree 4 polynomial cannot represent
// - 3deanamorphic4 cannot straighten them (max residual above 0.5 pixel)
// - 3deanamorphic4fisheye, with the steps of distortionCalibration and F starting 20% off, straightens them (a few
//   thousandths of a pixel) and recovers F within 0.05: F and the polynomial are partly correlated through lines
BOOST_AUTO_TEST_CASE(distortionEstimationLine_fisheye_recoversWideLens)
{
    const std::vector<double> truthParams = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.6};
    const std::vector<std::vector<bool>> steps = {
      {true, true, true, true, true, true, true, true, true, true, true, true, true, true},
      {false, false, false, false, true, true, true, true, true, true, true, true, true, true},
      {false, false, false, false, false, false, false, false, false, false, true, true, true, false},
    };

    for (const SensorCase& sensor : allSensors)
    {
        BOOST_TEST_CONTEXT("pa=" << sensor.pixelAspectRatio << " desqueezed=" << sensor.isDesqueezed)
        {
            const std::shared_ptr<camera::Undistortion> truth = makeModel(camera::EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4FISHEYE, truthParams, sensor);
            const std::vector<LineWithPoints> lines = distortedLines(*truth);

            // Pinhole base: degree 4 cannot follow the edges
            {
                std::vector<LineWithPoints> linesPinhole = lines;
                std::shared_ptr<camera::Undistortion> undistortion = makeModel(
                  camera::EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4, {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0}, sensor);
                Statistics statistics;
                for (const std::vector<bool>& locks : steps)
                {
                    const std::vector<bool> locksPinhole(locks.begin(), locks.end() - 1);
                    BOOST_REQUIRE(estimate(undistortion, statistics, linesPinhole, true, false, locksPinhole));
                }
                BOOST_TEST_MESSAGE("3deanamorphic4 pa=" << sensor.pixelAspectRatio << " desqueezed=" << sensor.isDesqueezed
                                                        << " max residual=" << statistics.max);
                BOOST_CHECK_GT(statistics.max, 0.5);
            }

            std::vector<LineWithPoints> linesFisheye = lines;
            std::vector<double> initialParams = truthParams;
            initialParams[13] = 0.72;
            std::shared_ptr<camera::Undistortion> undistortion =
              makeModel(camera::EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4FISHEYE, initialParams, sensor);
            Statistics statistics;
            for (const std::vector<bool>& locks : steps)
            {
                BOOST_REQUIRE(estimate(undistortion, statistics, linesFisheye, true, false, locks));
            }

            const double F = undistortion->getParameters()[13];
            BOOST_TEST_MESSAGE("3deanamorphic4fisheye pa=" << sensor.pixelAspectRatio << " desqueezed=" << sensor.isDesqueezed
                                                           << " max residual=" << statistics.max << " F=" << F);
            BOOST_CHECK_LT(statistics.max, 1e-2);
            BOOST_CHECK_SMALL(F - 0.6, 0.05);
        }
    }
}

// Test summary:
// - Lines of a wide lens (tan step only, F = 0.6), and an initial F from the metadata too small (0.4): with the
//   initial parameters (no polynomial), the corners of the image are beyond 90 degrees, and the estimation fails
// - minimalInitialF gives the smallest initial F keeping every point within 80% of 90 degrees: starting from it, the
//   estimation runs
BOOST_AUTO_TEST_CASE(distortionEstimationLine_fisheye_minimalInitialF)
{
    const SensorCase sensor = {2.0, false};
    const std::vector<double> truthParams = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.6};
    const std::shared_ptr<camera::Undistortion> truth = makeModel(camera::EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4FISHEYE, truthParams, sensor);
    const std::vector<LineWithPoints> lines = distortedLines(*truth);
    const std::vector<bool> linesOnly(truthParams.size(), true);

    std::vector<double> initialParams = truthParams;
    initialParams[13] = 0.4;
    std::shared_ptr<camera::Undistortion> undistortion =
      makeModel(camera::EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4FISHEYE, initialParams, sensor);

    {
        std::vector<LineWithPoints> linesCopy = lines;
        Statistics statistics;
        BOOST_CHECK(!estimate(undistortion, statistics, linesCopy, true, false, linesOnly));
    }

    const double minimalF = minimalInitialF(*undistortion, lines, 0.8 * M_PI_2);
    BOOST_TEST_MESSAGE("minimal initial F=" << minimalF);
    BOOST_CHECK_GT(minimalF, 0.4);
    BOOST_CHECK_LT(minimalF, 0.6);

    initialParams[13] = std::max(initialParams[13], minimalF);
    undistortion->setParameters(initialParams);
    for (const auto& l : lines)
    {
        for (const auto& pt : l.points)
        {
            BOOST_CHECK(undistortion->undistort(pt.center).allFinite());
        }
    }

    std::vector<LineWithPoints> linesCopy = lines;
    Statistics statistics;
    BOOST_CHECK(estimate(undistortion, statistics, linesCopy, true, false, linesOnly));
}
