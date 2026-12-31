// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/camera/Equidistant.hpp>
#include <aliceVision/camera/Pinhole.hpp>
#include <aliceVision/feature/PointFeature.hpp>
#include <aliceVision/matchingImageCollection/GeometricFilterMatrix_F_AC.hpp>

#define BOOST_TEST_MODULE GeometricFilterMatrix_F_AC

#include <boost/test/unit_test.hpp>

#include <limits>
#include <random>
#include <stdexcept>
#include <utility>
#include <vector>

using namespace aliceVision;

namespace {

const std::pair<std::size_t, std::size_t> imageSize(1920, 1080);
const std::size_t maxIterations = 2000;

Vec2 randomPixel(std::mt19937& gen)
{
    std::uniform_real_distribution<double> x(0.0, static_cast<double>(imageSize.first));
    std::uniform_real_distribution<double> y(0.0, static_cast<double>(imageSize.second));
    const double px = x(gen);
    return Vec2(px, y(gen));
}

/// Estimate a fundamental matrix without any upper bound on the error
bool estimate(const Mat& xI, const Mat& xJ, std::mt19937& gen, std::vector<std::size_t>& inliers, double& threshold)
{
    matchingImageCollection::GeometricFilterMatrix_F_AC filter(std::numeric_limits<double>::infinity(), maxIterations);
    const bool found = filter
                         .geometricEstimation_Mat_ACRANSAC<multiview::relativePose::Fundamental7PSolver, robustEstimation::Mat3Model>(
                           xI, xJ, imageSize, imageSize, gen, inliers)
                         .first;
    threshold = filter.m_dPrecision_robust;
    return found;
}

}  // namespace

// The a-contrario score depends on the image size: with a wrong height,
// unrelated matches are accepted with a threshold of several hundred pixels.
BOOST_AUTO_TEST_CASE(GeometricFilterMatrix_F_AC_unrelatedMatches)
{
    const std::size_t count = 500;

    for (int trial = 0; trial < 10; ++trial)
    {
        std::mt19937 gen(trial);
        Mat xI(2, count);
        Mat xJ(2, count);
        for (std::size_t i = 0; i < count; ++i)
        {
            xI.col(i) = randomPixel(gen);
            xJ.col(i) = randomPixel(gen);
        }

        std::vector<std::size_t> inliers;
        double threshold = 0.0;
        BOOST_CHECK_MESSAGE(!estimate(xI, xJ, gen, inliers, threshold),
                            "trial " << trial << ": " << inliers.size() << " inliers, threshold " << threshold);
    }
}

// The refit uses all the inliers, so it must be closer to the noiseless matches than the minimal model.
// The fundamental matrix is not unique for a pure rotation, but any solution must fit the matches.
BOOST_AUTO_TEST_CASE(GeometricFilterMatrix_F_AC_refit)
{
    using Filter = matchingImageCollection::GeometricFilterMatrix_F_AC;

    const std::size_t countInliers = 250;
    const std::size_t count = 350;
    const double focal = 1600.0;
    const Vec2 center(imageSize.first / 2.0, imageSize.second / 2.0);
    const Mat3 R = Eigen::AngleAxisd(0.1, Vec3::UnitY()).toRotationMatrix();

    for (const Vec3& t : {Vec3(1.0, 0.2, 0.1), Vec3(0.05, 0.01, 0.0), Vec3(0.0, 0.0, 0.0)})
    {
        double sumMinimal = 0.0;
        double sumRefit = 0.0;

        for (int trial = 0; trial < 10; ++trial)
        {
            std::mt19937 gen(trial);
            std::uniform_real_distribution<double> depth(5.0, 50.0);
            std::normal_distribution<double> noise(0.0, 0.5);

            Mat xI(2, count);
            Mat xJ(2, count);
            Mat xJNoiseless(2, countInliers);
            for (std::size_t i = 0; i < count; ++i)
            {
                xI.col(i) = randomPixel(gen);
                xJ.col(i) = randomPixel(gen);
                if (i < countInliers)
                {
                    const Vec2 p = (xI.col(i) - center) / focal;
                    const Vec3 X = R * (depth(gen) * Vec3(p.x(), p.y(), 1.0)) + t;
                    xJNoiseless.col(i) = focal * X.hnormalized() + center;
                    const double noiseX = noise(gen);
                    xJ.col(i) = xJNoiseless.col(i) + Vec2(noiseX, noise(gen));
                }
            }

            const auto meanSquaredError = [&](bool refitModel) {
                Filter filter(std::numeric_limits<double>::infinity(), maxIterations, robustEstimation::ERobustEstimator::ACRANSAC, false, refitModel);
                std::vector<std::size_t> inliers;
                std::mt19937 estimationGen(trial);
                const auto result = filter.geometricEstimation_Mat_ACRANSAC<multiview::relativePose::Fundamental7PSolver, robustEstimation::Mat3Model>(
                  xI, xJ, imageSize, imageSize, estimationGen, inliers);
                BOOST_REQUIRE(result.first);
                BOOST_CHECK_GT(inliers.size(), countInliers * 9 / 10);
                BOOST_CHECK_LT(inliers.size(), countInliers * 11 / 10);
                const Mat3 invN = Vec3(1e3, 1e3, 1.0).asDiagonal();
                BOOST_CHECK_SMALL((invN * filter.getMatrix() * invN).normalized().determinant(), 1e-9);

                const multiview::relativePose::FundamentalEpipolarDistanceError errorEstimator;
                double sum = 0.0;
                for (std::size_t i = 0; i < countInliers; ++i)
                {
                    sum += errorEstimator.error(robustEstimation::Mat3Model(filter.getMatrix()), xI.col(i), xJNoiseless.col(i));
                }
                return sum / countInliers;
            };

            sumMinimal += meanSquaredError(false);
            sumRefit += meanSquaredError(true);
        }

        BOOST_TEST_MESSAGE("translation " << t.transpose() << ": mean squared error " << sumMinimal / 10 << " -> " << sumRefit / 10);
        BOOST_CHECK_LT(sumRefit, 0.5 * sumMinimal);
    }
}

// With 8 inliers, the 8 points algorithm fits all of them exactly with a matrix of rank 3,
// which is not a fundamental matrix and must not replace the minimal model.
BOOST_AUTO_TEST_CASE(GeometricFilterMatrix_F_AC_refitMinimalInliers)
{
    const std::size_t count = 8;
    const double threshold = 1e4;  // every match is an inlier

    for (int trial = 0; trial < 10; ++trial)
    {
        std::mt19937 gen(trial);
        Mat xI(2, count);
        Mat xJ(2, count);
        std::vector<std::size_t> inliers;
        for (std::size_t i = 0; i < count; ++i)
        {
            xI.col(i) = randomPixel(gen);
            xJ.col(i) = randomPixel(gen);
            inliers.push_back(i);
        }

        std::vector<robustEstimation::Mat3Model> models;
        multiview::relativePose::Fundamental7PSolver().solve(xI.leftCols(7) / 1000.0, xJ.leftCols(7) / 1000.0, models);
        BOOST_REQUIRE(!models.empty());

        const Mat3 N = Vec3(1e-3, 1e-3, 1.0).asDiagonal();
        const Mat3 minimal = N * models.front().getMatrix() * N;
        Mat3 F = minimal;
        matchingImageCollection::GeometricFilterMatrix_F_AC::refitFundamental(xI, xJ, imageSize, imageSize, threshold, F, inliers);

        // the determinant is computed on normalized points, it is always tiny in pixels
        const Mat3 normalized = (N.inverse() * F * N.inverse()).normalized();
        BOOST_CHECK_SMALL(normalized.determinant(), 1e-9);
        BOOST_CHECK_EQUAL(inliers.size(), count);
    }
}

// The refit is not implemented for equidistant cameras: it must be refused, not silently ignored
BOOST_AUTO_TEST_CASE(GeometricFilterMatrix_F_AC_refitEquidistant)
{
    const camera::Pinhole pinhole(imageSize.first, imageSize.second, 1600.0, 1600.0, 0.0, 0.0);
    const camera::Equidistant equidistant(imageSize.first, imageSize.second, 1000.0, 0.0, 0.0);

    const std::size_t count = 50;
    std::mt19937 gen(0);
    feature::MapFeaturesPerDesc features;
    matching::MatchesPerDescType matches;
    for (std::size_t i = 0; i < count; ++i)
    {
        const Vec2 pixel = randomPixel(gen);
        features[feature::EImageDescriberType::SIFT].emplace_back(pixel.x(), pixel.y(), 1.0f, 0.0f);
        matches[feature::EImageDescriberType::SIFT].emplace_back(i, i);
    }

    const auto run = [&](const camera::IntrinsicBase& camI, const camera::IntrinsicBase& camJ, bool refitModel) {
        matchingImageCollection::GeometricFilterMatrix_F_AC filter(
          std::numeric_limits<double>::infinity(), 10, robustEstimation::ERobustEstimator::ACRANSAC, false, refitModel);
        matching::MatchesPerDescType inliers;
        filter.geometricEstimation(features, features, &camI, &camJ, imageSize, imageSize, matches, gen, inliers);
    };

    BOOST_CHECK_THROW(run(equidistant, equidistant, true), std::runtime_error);
    BOOST_CHECK_THROW(run(equidistant, pinhole, true), std::runtime_error);
    BOOST_CHECK_THROW(run(pinhole, equidistant, true), std::runtime_error);
    BOOST_CHECK_NO_THROW(run(pinhole, pinhole, true));
    BOOST_CHECK_NO_THROW(run(equidistant, equidistant, false));
}

// Half of the matches follow a relative pose, the others are unrelated
BOOST_AUTO_TEST_CASE(GeometricFilterMatrix_F_AC_relativePose)
{
    const std::size_t countInliers = 250;
    const std::size_t count = 500;
    const double focal = 1600.0;
    const Vec2 center(imageSize.first / 2.0, imageSize.second / 2.0);
    const Mat3 R = Eigen::AngleAxisd(0.1, Vec3::UnitY()).toRotationMatrix();
    const Vec3 t(1.0, 0.2, 0.1);

    for (int trial = 0; trial < 10; ++trial)
    {
        std::mt19937 gen(trial);
        std::uniform_real_distribution<double> depth(5.0, 50.0);
        std::normal_distribution<double> noise(0.0, 0.5);

        Mat xI(2, count);
        Mat xJ(2, count);
        for (std::size_t i = 0; i < count; ++i)
        {
            xI.col(i) = randomPixel(gen);
            xJ.col(i) = randomPixel(gen);
            if (i < countInliers)
            {
                const Vec2 p = (xI.col(i) - center) / focal;
                const Vec3 X = R * (depth(gen) * Vec3(p.x(), p.y(), 1.0)) + t;
                const double noiseX = noise(gen);
                xJ.col(i) = focal * X.hnormalized() + center + Vec2(noiseX, noise(gen));
            }
        }

        std::vector<std::size_t> inliers;
        double threshold = 0.0;
        BOOST_REQUIRE(estimate(xI, xJ, gen, inliers, threshold));
        BOOST_CHECK_LT(threshold, 3.0);
        BOOST_CHECK_GT(inliers.size(), countInliers * 9 / 10);
        BOOST_CHECK_LT(inliers.size(), countInliers * 11 / 10);
    }
}
