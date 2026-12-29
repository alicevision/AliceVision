// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/matchingImageCollection/GeometricFilterMatrix_F_AC.hpp>

#define BOOST_TEST_MODULE GeometricFilterMatrix_F_AC

#include <boost/test/unit_test.hpp>

#include <limits>
#include <random>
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
