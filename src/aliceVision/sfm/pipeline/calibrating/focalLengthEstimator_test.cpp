// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/multiview/essential.hpp>
#include <aliceVision/sfm/pipeline/calibrating/FocalLengthEstimator.hpp>

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#define BOOST_TEST_MODULE focalLengthEstimator

#include <boost/test/unit_test.hpp>

using namespace aliceVision;

namespace {

const double width = 1920.0;
const double height = 1080.0;
const double halfDiagonal = 0.5 * std::hypot(width, height);

struct Scene
{
    double fieldOfView = 40.0;  // degrees
    double pan = 5.0;           // degrees between two views
    Vec3 step = Vec3::Zero();   // translation between two views, the scene is at a distance of 5 to 50
    double k1Corner = 0.0;      // relative displacement of the corners: k1 * r^2
    double outliers = 0.3;
    int nbViews = 5;
    int seed = 0;

    double focal() const { return 0.5 * width / std::tan(0.5 * fieldOfView * M_PI / 180.0); }
    double k1() const { return k1Corner * Square(focal() / halfDiagonal); }
};

/// The matrices are the exact ones, without distortion
std::vector<sfm::FocalLengthPair> createPairs(const Scene& scene)
{
    std::mt19937 generator(scene.seed);
    std::uniform_real_distribution<double> uniform(0.0, 1.0);
    std::normal_distribution<double> noise(0.0, 0.5);
    const double focal = scene.focal();

    std::vector<Mat3> rotations;
    std::vector<Vec3> centers;
    for (int i = 0; i < scene.nbViews; ++i)
    {
        const double angle = (i - 0.5 * (scene.nbViews - 1)) * scene.pan * M_PI / 180.0;
        const double tilt = (i % 2) * 0.3 * scene.pan * M_PI / 180.0;
        rotations.push_back((Eigen::AngleAxisd(tilt, Vec3::UnitX()) * Eigen::AngleAxisd(angle, Vec3::UnitY())).toRotationMatrix());
        centers.push_back(i * scene.step);
    }

    const auto randomPixel = [&]() {
        const double x = (uniform(generator) - 0.5) * width;
        return Vec2(x, (uniform(generator) - 0.5) * height);
    };
    const auto distort = [&](const Vec2& pixel) { return Vec2(pixel * (1.0 + scene.k1() * (pixel / focal).squaredNorm())); };

    std::vector<sfm::FocalLengthPair> pairs;
    for (int i = 0; i < scene.nbViews; ++i)
    {
        for (int j = i + 1; j < scene.nbViews; ++j)
        {
            const Mat3 R = rotations[j] * rotations[i].transpose();
            const Vec3 t = rotations[j] * (centers[i] - centers[j]);

            std::vector<Vec2> xI, xJ;
            for (int k = 0; k < 400; ++k)
            {
                const Vec2 pixel = randomPixel();
                const double depth = 1.0 / (0.02 + 0.18 * uniform(generator));
                const Vec3 point = R * (depth * Vec3(pixel.x() / focal, pixel.y() / focal, 1.0)) + t;
                const Vec2 projection = focal * point.hnormalized();
                if (point.z() <= 0.0 || std::abs(projection.x()) > 0.5 * width || std::abs(projection.y()) > 0.5 * height)
                {
                    continue;
                }
                const double noiseIx = noise(generator);
                const double noiseIy = noise(generator);
                const double noiseJx = noise(generator);
                const double noiseJy = noise(generator);
                xI.push_back(distort(pixel) + Vec2(noiseIx, noiseIy));
                xJ.push_back(uniform(generator) < scene.outliers ? randomPixel() : Vec2(distort(projection) + Vec2(noiseJx, noiseJy)));
            }
            if (xI.size() < 60)
            {
                continue;
            }

            sfm::FocalLengthPair pair;
            pair.viewI = 10 + i;
            pair.viewJ = 10 + j;
            // Any direction is valid for a pure rotation
            const Vec3 direction = (t.norm() > 0.0) ? Vec3(t) : Vec3(1.0, 0.3, 0.2);
            const Vec3 inverseK(1.0 / focal, 1.0 / focal, 1.0);
            pair.F = inverseK.asDiagonal() * CrossProductMatrix(direction) * R * inverseK.asDiagonal();
            pair.threshold = 4.0;
            pair.xI.resize(2, xI.size());
            pair.xJ.resize(2, xI.size());
            for (std::size_t k = 0; k < xI.size(); ++k)
            {
                pair.xI.col(k) = xI[k];
                pair.xJ.col(k) = xJ[k];
            }
            pairs.push_back(pair);
        }
    }
    return pairs;
}

sfm::FocalLengthEstimation estimate(const std::vector<sfm::FocalLengthPair>& pairs, bool estimateDistortion, double initialFocal = -1.0)
{
    std::mt19937 generator(0);
    sfm::FocalLengthEstimatorParams params;
    params.estimateDistortion = estimateDistortion;
    const sfm::FocalLengthEstimation estimation = sfm::estimateFocalLength(pairs, halfDiagonal, initialFocal, params, generator);
    BOOST_TEST_MESSAGE("focal " << estimation.focal << " +/- " << 100.0 * estimation.focalUncertainty << " %, k1 " << estimation.k1 << " +/- "
                                << estimation.k1Uncertainty << ", error " << estimation.medianError << ", pairs " << estimation.nbPairs << ", "
                                << estimation.message);
    return estimation;
}

double relativeError(double value, double expected) { return std::abs(value / expected - 1.0); }

}  // namespace

BOOST_AUTO_TEST_CASE(focalLengthEstimator_motions)
{
    // Pure rotation, low parallax, large parallax
    for (const double fieldOfView : {20.0, 60.0})
    {
        for (const double baseline : {0.0, 0.05, 0.5})
        {
            Scene scene;
            scene.fieldOfView = fieldOfView;
            scene.pan = fieldOfView / 8.0;
            scene.step = Vec3(baseline, 0.2 * baseline, 0.0);
            BOOST_TEST_CONTEXT("field of view " << fieldOfView << ", baseline " << baseline)
            {
                // A wrong initial focal length must not have any influence
                const sfm::FocalLengthEstimation estimation = estimate(createPairs(scene), false, 5.0 * scene.focal());
                BOOST_CHECK(estimation.success);
                BOOST_CHECK(!estimation.distortionDetected);
                BOOST_CHECK_LT(relativeError(estimation.focal, scene.focal()), 0.03);
                // The uncertainty is a first order approximation, slightly optimistic for a low parallax
                BOOST_CHECK_LT(relativeError(estimation.focal, scene.focal()), 5.0 * estimation.focalUncertainty + 1e-3);
                BOOST_CHECK_EQUAL(estimation.k1, 0.0);
            }
        }
    }
}

BOOST_AUTO_TEST_CASE(focalLengthEstimator_distortion)
{
    for (const double k1Corner : {-0.08, 0.0, 0.03})
    {
        for (const double baseline : {0.0, 0.5})
        {
            Scene scene;
            scene.fieldOfView = 50.0;
            scene.pan = 8.0;
            scene.step = Vec3(baseline, 0.2 * baseline, 0.0);
            scene.k1Corner = k1Corner;
            BOOST_TEST_CONTEXT("distortion " << k1Corner << ", baseline " << baseline)
            {
                const std::vector<sfm::FocalLengthPair> pairs = createPairs(scene);
                const sfm::FocalLengthEstimation estimation = estimate(pairs, true);
                BOOST_CHECK(estimation.success);
                BOOST_CHECK_LT(relativeError(estimation.focal, scene.focal()), 0.03);
                BOOST_CHECK_LT(std::abs(estimation.k1 - scene.k1()), 4.0 * estimation.k1Uncertainty + 1e-3);

                // The distortion is reported when it is not estimated
                const sfm::FocalLengthEstimation ignored = estimate(pairs, false);
                BOOST_CHECK_EQUAL(ignored.distortionDetected, k1Corner != 0.0);
                BOOST_CHECK(!ignored.success || relativeError(ignored.focal, scene.focal()) < 0.12);
            }
        }
    }
}

BOOST_AUTO_TEST_CASE(focalLengthEstimator_translationOnly)
{
    // The focal length has no influence on the epipolar geometry of a translation
    Scene scene;
    scene.pan = 0.0;
    scene.step = Vec3(0.5, 0.1, 0.0);
    BOOST_CHECK(!estimate(createPairs(scene), false).success);
    BOOST_CHECK(!estimate(createPairs(scene), true).success);
}

BOOST_AUTO_TEST_CASE(focalLengthEstimator_smallRotation)
{
    // Translation with a small rotation: the estimation must be refused, or its uncertainty must be valid
    for (const double pan : {0.02, 0.5, 2.0})
    {
        Scene scene;
        scene.fieldOfView = 60.0;
        scene.pan = pan;
        scene.step = Vec3(0.5, 0.1, 0.0);
        BOOST_TEST_CONTEXT("rotation of " << pan << " degrees between two views")
        {
            const sfm::FocalLengthEstimation estimation = estimate(createPairs(scene), false);
            BOOST_CHECK(pan > 0.1 || !estimation.success);
            BOOST_CHECK(pan < 1.0 || estimation.success);
            BOOST_CHECK(!estimation.success || relativeError(estimation.focal, scene.focal()) < 4.0 * estimation.focalUncertainty + 1e-3);
        }
    }
}

BOOST_AUTO_TEST_CASE(focalLengthEstimator_wrongPairs)
{
    // Pairs of similar but different objects: the matches are consistent together, but not with the camera
    Scene scene;
    scene.pan = 6.0;
    scene.step = Vec3(0.1, 0.0, 0.0);
    std::vector<sfm::FocalLengthPair> pairs = createPairs(scene);
    Scene other;
    other.fieldOfView = 15.0;
    other.pan = 1.5;
    other.seed = 1;
    other.step = Vec3(0.0, 0.1, 0.0);
    const std::vector<sfm::FocalLengthPair> otherPairs = createPairs(other);
    for (const std::size_t i : {std::size_t(1), std::size_t(6)})
    {
        BOOST_REQUIRE(i < pairs.size() && i < otherPairs.size());
        const IndexT viewI = pairs[i].viewI;
        const IndexT viewJ = pairs[i].viewJ;
        pairs[i] = otherPairs[i];
        pairs[i].viewI = viewI;
        pairs[i].viewJ = viewJ;
    }
    const sfm::FocalLengthEstimation estimation = estimate(pairs, false);
    BOOST_CHECK(estimation.success);
    BOOST_CHECK_LT(relativeError(estimation.focal, scene.focal()), 0.03);
}

BOOST_AUTO_TEST_CASE(focalLengthEstimator_manyViews)
{
    // More pairs than allowed, and two sequences without any link
    Scene scene;
    scene.nbViews = 16;
    scene.pan = 4.0;
    scene.step = Vec3(0.02, 0.0, 0.0);
    std::vector<sfm::FocalLengthPair> pairs = createPairs(scene);
    scene.seed = 1;
    for (sfm::FocalLengthPair pair : createPairs(scene))
    {
        pair.viewI += 100;
        pair.viewJ += 100;
        pairs.push_back(pair);
    }

    std::mt19937 generator(0);
    sfm::FocalLengthEstimatorParams params;
    params.maxPairs = 40;
    BOOST_REQUIRE_GT(pairs.size(), params.maxPairs);
    const sfm::FocalLengthEstimation estimation = sfm::estimateFocalLength(pairs, halfDiagonal, -1.0, params, generator);
    BOOST_CHECK(estimation.success);
    BOOST_CHECK_LE(estimation.nbPairs, params.maxPairs);
    BOOST_CHECK_LT(relativeError(estimation.focal, scene.focal()), 0.02);
}

BOOST_AUTO_TEST_CASE(focalLengthEstimator_invalidInputs)
{
    BOOST_CHECK(!estimate({}, false).success);

    // Too few matches
    std::vector<sfm::FocalLengthPair> pairs = createPairs(Scene());
    pairs.resize(1);
    pairs[0].xI = Mat2X(pairs[0].xI.leftCols(10));
    pairs[0].xJ = Mat2X(pairs[0].xJ.leftCols(10));
    BOOST_CHECK(!estimate(pairs, true).success);

    // Random matches
    pairs = createPairs(Scene());
    std::mt19937 generator(0);
    std::uniform_real_distribution<double> uniform(-0.5, 0.5);
    for (sfm::FocalLengthPair& pair : pairs)
    {
        for (int i = 0; i < pair.xJ.cols(); ++i)
        {
            const double x = uniform(generator) * width;
            pair.xJ.col(i) = Vec2(x, uniform(generator) * height);
        }
    }
    BOOST_CHECK(!estimate(pairs, false).success);
}

BOOST_AUTO_TEST_CASE(focalLengthEstimator_staticCamera)
{
    // Same images, noise only, vibration, then objects which move in front of a static background
    Scene scene;
    scene.fieldOfView = 60.0;
    scene.pan = 0.0;
    std::vector<sfm::FocalLengthPair> identical = createPairs(scene);
    for (sfm::FocalLengthPair& pair : identical)
    {
        pair.xJ = pair.xI;
    }
    BOOST_CHECK(!estimate(identical, true).success);
    BOOST_CHECK(!estimate(createPairs(scene), true).success);

    scene.pan = 0.03;
    BOOST_CHECK(!estimate(createPairs(scene), true).success);

    // The matrices are the ones of the objects
    scene.pan = 8.0;
    scene.step = Vec3(0.5, 0.1, 0.0);
    std::vector<sfm::FocalLengthPair> objects = createPairs(scene);
    BOOST_CHECK(estimate(objects, true).success);
    for (sfm::FocalLengthPair& pair : objects)
    {
        for (int i = 0; i < pair.xI.cols(); i += 2)
        {
            pair.xJ.col(i) = pair.xI.col(i);
        }
    }
    BOOST_CHECK(!estimate(objects, true).success);
}

BOOST_AUTO_TEST_CASE(focalLengthEstimator_loops)
{
    // The same features are matched in several views. Most of the pairs are wrong, but each one agrees with its own matrix
    std::mt19937 generator(3);
    std::uniform_real_distribution<double> uniform(-1.0, 1.0);
    std::normal_distribution<double> noise(0.0, 0.5);
    const int nbViews = 8;
    const double focal = 2000.0;
    const Vec3 inverseK(1.0 / focal, 1.0 / focal, 1.0);

    std::vector<Vec3> points;
    for (int i = 0; i < 4000; ++i)
    {
        const double depth = 1.0 / (0.11 + 0.09 * uniform(generator));
        points.push_back(depth * Vec3(uniform(generator), 0.4 * uniform(generator), 1.0));
    }
    std::vector<Mat3> rotations;
    std::vector<Vec3> centers;
    std::vector<std::vector<Vec2>> features(nbViews);
    for (int i = 0; i < nbViews; ++i)
    {
        rotations.push_back((Eigen::AngleAxisd(0.02 * (i % 2), Vec3::UnitX()) * Eigen::AngleAxisd(0.06 * (i - 3.5), Vec3::UnitY())).toRotationMatrix());
        centers.push_back(Vec3(0.1 * i, 0.0, 0.0));
        for (const Vec3& point : points)
        {
            const Vec2 projection = focal * Vec3(rotations[i] * (point - centers[i])).hnormalized();
            const double noiseX = noise(generator);
            const double noiseY = noise(generator);
            features[i].push_back(projection + Vec2(noiseX, noiseY));
        }
    }
    const auto isVisible = [](const Vec2& x) { return std::abs(x.x()) < 0.5 * width && std::abs(x.y()) < 0.5 * height; };

    std::vector<sfm::FocalLengthPair> pairs;
    int nbWrong = 0;
    for (int i = 0; i < nbViews; ++i)
    {
        for (int j = i + 1; j < nbViews; ++j)
        {
            // The pairs with a wide baseline are wrong
            const bool isWrong = j - i > 2;
            Mat3 R = rotations[j] * rotations[i].transpose();
            const Vec3 t = rotations[j] * (centers[i] - centers[j]);
            if (isWrong)
            {
                R = Eigen::AngleAxisd(0.15 * uniform(generator), Vec3::UnitZ()) * Eigen::AngleAxisd(0.1 * uniform(generator), Vec3::UnitX()) * R;
            }

            sfm::FocalLengthPair pair;
            pair.viewI = 10 + i;
            pair.viewJ = 10 + j;
            pair.F = inverseK.asDiagonal() * CrossProductMatrix(t) * R * inverseK.asDiagonal();
            pair.threshold = 4.0;
            std::vector<Vec2> xI, xJ;
            for (std::size_t k = 0; k < points.size(); ++k)
            {
                const Vec2& x = features[i][k];
                Vec2 match = features[j][k];
                if (isWrong)
                {
                    // Nearest feature to a wrong position
                    const Vec2 position = focal * Vec3(R * Vec3(x.x() / focal, x.y() / focal, 1.0)).hnormalized();
                    match = *std::min_element(features[j].begin(), features[j].end(), [&](const Vec2& a, const Vec2& b) {
                        return (a - position).squaredNorm() < (b - position).squaredNorm();
                    });
                }
                if (isVisible(x) && isVisible(match))
                {
                    xI.push_back(x);
                    xJ.push_back(match);
                }
            }
            if (xI.size() < 60)
            {
                continue;
            }
            pair.xI.resize(2, xI.size());
            pair.xJ.resize(2, xI.size());
            for (std::size_t k = 0; k < xI.size(); ++k)
            {
                pair.xI.col(k) = xI[k];
                pair.xJ.col(k) = xJ[k];
            }
            nbWrong += isWrong ? 1 : 0;
            pairs.push_back(pair);
        }
    }
    BOOST_CHECK_GT(2 * nbWrong, static_cast<int>(pairs.size()));

    const sfm::FocalLengthEstimation estimation = estimate(pairs, false);
    BOOST_CHECK(estimation.success);
    BOOST_CHECK_LT(relativeError(estimation.focal, focal), 0.03);
    BOOST_CHECK_LE(estimation.nbPairs, pairs.size() - nbWrong);
}

BOOST_AUTO_TEST_CASE(focalLengthEstimator_principalPoint)
{
    // The error of the principal point is not visible in the matches, but it must be in the uncertainty
    for (const double baseline : {0.0, 0.5})
    {
        Scene scene;
        scene.fieldOfView = 60.0;
        scene.pan = 8.0;
        scene.step = Vec3(baseline, 0.2 * baseline, 0.0);
        std::vector<sfm::FocalLengthPair> pairs = createPairs(scene);
        for (sfm::FocalLengthPair& pair : pairs)
        {
            pair.xI.colwise() += Vec2(0.01 * width, 0.01 * height);
            pair.xJ.colwise() += Vec2(0.01 * width, 0.01 * height);
        }
        BOOST_TEST_CONTEXT("baseline " << baseline)
        {
            const sfm::FocalLengthEstimation estimation = estimate(pairs, false);
            BOOST_CHECK(!estimation.success || relativeError(estimation.focal, scene.focal()) < 3.0 * estimation.focalUncertainty);
        }
    }
}

BOOST_AUTO_TEST_CASE(focalLengthEstimator_calibratedDistortion)
{
    // The points still have a small distortion: it is only searched if the distortion was not calibrated
    Scene scene;
    scene.fieldOfView = 60.0;
    scene.pan = 8.0;
    scene.step = Vec3(0.5, 0.1, 0.0);
    scene.k1Corner = 0.01;
    const std::vector<sfm::FocalLengthPair> pairs = createPairs(scene);
    for (const bool isCalibrated : {false, true})
    {
        std::mt19937 generator(0);
        sfm::FocalLengthEstimatorParams params;
        params.estimateDistortion = false;
        params.isDistortionCalibrated = isCalibrated;
        const sfm::FocalLengthEstimation estimation = sfm::estimateFocalLength(pairs, halfDiagonal, -1.0, params, generator);
        BOOST_TEST_CONTEXT("calibrated " << isCalibrated << ", focal " << estimation.focal << ", uncertainty " << estimation.focalUncertainty)
        {
            BOOST_CHECK_EQUAL(estimation.distortionDetected, !isCalibrated);
            BOOST_CHECK_EQUAL(estimation.success, isCalibrated);
            BOOST_CHECK_LT(relativeError(estimation.focal, scene.focal()), 0.05);
        }
    }
}
