// This file is part of the AliceVision project.
// Copyright (c) 2018 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/matchingImageCollection/geometricFilterUtils.hpp>
#include <aliceVision/multiview/relativePose/FundamentalError.hpp>

#define BOOST_TEST_MODULE matchingImageCollectionPairBuilder

#include <boost/test/unit_test.hpp>
#include <boost/test/tools/floating_point_comparison.hpp>

#include <cmath>
#include <random>

using namespace aliceVision;

void meanAndStd(const Eigen::Matrix2Xf& points2d, Vec2f& mean, Vec2f& stdDev)
{
    mean = points2d.rowwise().mean();
    const auto nbPoints = points2d.cols();
    stdDev = ((points2d.colwise() - mean).cwiseAbs2().rowwise().sum() / (nbPoints - 1)).cwiseSqrt();
}

BOOST_AUTO_TEST_CASE(matchingImageCollection_centerMatrix)
{
    makeRandomOperationsReproducible();

    const std::size_t numPoints{100};
    const std::size_t numTrials{100};
    const float threshold{0.0001f};
    for (std::size_t i = 0; i < numTrials; ++i)
    {
        Eigen::Matrix2Xf points(2, numPoints);
        Vec2f coeff = 100 * Vec2f::Random();
        // centerMatrix clamps the standard deviation to 0.1: keep the spread of the points well above it
        coeff(0) = std::copysign(std::max(std::abs(coeff(0)), 1.f), coeff(0));
        points = ((coeff(0) * points.setRandom()).array() + coeff(1)).matrix();

        Mat3 transformation;
        matchingImageCollection::centerMatrix(points, transformation);

        Eigen::Matrix2Xf points2d = (transformation.cast<float>() * points.colwise().homogeneous()).colwise().hnormalized();
        Vec2f mean;
        Vec2f stdDev;
        meanAndStd(points2d, mean, stdDev);
        std::cout << "points2d\n" << points2d << std::endl;
        //    std::cout << "Mean " << mean << "\nStd dev " << stdDev << std::endl;
        //    std::cout << "Mean " << mean.isZero() << "\nStd dev " << stdDev.isOnes() << std::endl;
        BOOST_CHECK(mean.isZero(threshold));
        BOOST_CHECK(stdDev.isOnes());
    }
}

BOOST_AUTO_TEST_CASE(matchingImageCollection_centerMatrix_degenerate)
{
    makeRandomOperationsReproducible();

    const std::size_t numPoints{100};
    const float threshold{0.001f};

    // points almost on a horizontal line: the y standard deviation is far below the 0.1 clamp
    Eigen::Matrix2Xf line(2, numPoints);
    line.row(0) = 100.f * Eigen::RowVectorXf::Random(numPoints);
    line.row(1) = (50.f + 0.001f * Eigen::RowVectorXf::Random(numPoints).array()).matrix();

    // all the points at the same location
    const Eigen::Matrix2Xf coincident = Vec2f(12.f, -7.f).replicate(1, numPoints);

    for (const Eigen::Matrix2Xf& points : {line, coincident})
    {
        Mat3 transformation;
        matchingImageCollection::centerMatrix(points, transformation);

        // the clamp keeps the transformation finite and invertible
        BOOST_CHECK(transformation.allFinite());
        BOOST_CHECK((transformation.inverse() * transformation).isIdentity());

        Eigen::Matrix2Xf points2d = (transformation.cast<float>() * points.colwise().homogeneous()).colwise().hnormalized();
        Vec2f mean;
        Vec2f stdDev;
        meanAndStd(points2d, mean, stdDev);

        // still centered, and the degenerate axis is not blown up
        BOOST_CHECK(points2d.allFinite());
        BOOST_CHECK(mean.isZero(threshold));
        BOOST_CHECK(stdDev(1) <= 1.f);
    }
}

BOOST_AUTO_TEST_CASE(matchingImageCollection_similarityEstimation)
{
    makeRandomOperationsReproducible();

    // same point should give the identity matrix
    const feature::PointFeature feat1{1.0f, 5.0f, 1.0f, 0.1f};
    Mat3 S;
    matchingImageCollection::computeSimilarity(feat1, feat1, S);

    // up to eigen's default tolerance
    BOOST_CHECK(S.isIdentity());

    const std::size_t numTrials{100};
    for (std::size_t i = 0; i < numTrials; ++i)
    {
        // generate a random point with a random scale and orientation
        const Vec2f point = Vec2f::Random();
        const Vec2f param = Vec2f::Random();
        const feature::PointFeature feat2{point(0), point(1), param(0), param(1)};

        // estimate the similarity
        matchingImageCollection::computeSimilarity(feat1, feat2, S);

        const Vec3 ptIp_hom = S * feat1.coords().cast<double>().homogeneous();
        const Vec2 result = point.cast<double>() - ptIp_hom.hnormalized();

        // up to eigen's default tolerance
        BOOST_CHECK(result.isZero());
        //    std::cout << result.isZero() << std::endl;
        //    std::cout <<  point.cast<double>() - ptIp_hom.hnormalized() << std::endl;
    }
}

// A perturbed matrix must converge to the fundamental matrix of noiseless matches and keep a rank of 2
BOOST_AUTO_TEST_CASE(matchingImageCollection_refineFundamental)
{
    const std::size_t count = 200;
    const double focal = 5000.0;
    const Vec2 center(960.0, 540.0);

    Mat3 K = Mat3::Identity();
    K(0, 0) = K(1, 1) = focal;
    K.topRightCorner<2, 1>() = center;
    const Mat3 R = Eigen::AngleAxisd(0.05, Vec3::UnitY()).toRotationMatrix();
    const Vec3 t(0.5, 0.1, 0.02);

    Mat3 N = Mat3::Identity();
    N(0, 0) = N(1, 1) = 1.0 / std::sqrt(1920.0 * 1080.0);
    N.topRightCorner<2, 1>() = -N(0, 0) * center;

    std::mt19937 gen(0);
    std::uniform_real_distribution<double> uniform(0.0, 1.0);
    Mat xI(2, count);
    Mat xJ(2, count);
    for (std::size_t i = 0; i < count; ++i)
    {
        const double x = 1920.0 * uniform(gen);
        const double y = 1080.0 * uniform(gen);
        const double depth = 5.0 + 45.0 * uniform(gen);
        xI.col(i) = Vec2(x, y);
        xJ.col(i) = (K * (R * (depth * (K.inverse() * Vec3(x, y, 1.0))) + t)).hnormalized();
    }

    const auto maxError = [&](const Mat3& F) {
        const multiview::relativePose::FundamentalSampsonError errorEstimator;
        double error = 0.0;
        for (std::size_t i = 0; i < count; ++i)
        {
            error = std::max(error, std::sqrt(errorEstimator.error(robustEstimation::Mat3Model(F), xI.col(i), xJ.col(i))));
        }
        return error;
    };

    Mat3 tx;
    tx << 0.0, -t(2), t(1), t(2), 0.0, -t(0), -t(1), t(0), 0.0;
    const Mat3 truth = K.inverse().transpose() * tx * R * K.inverse();
    BOOST_CHECK_SMALL(maxError(truth), 1e-6);

    // perturb the epipole and the epipolar lines, the rank stays 2
    const Mat3 perturbation = Eigen::AngleAxisd(2e-3, Vec3(1.0, 2.0, 3.0).normalized()).toRotationMatrix();
    Mat3 F = N.transpose() * perturbation * N.inverse().transpose() * truth;
    BOOST_CHECK_GT(maxError(F), 0.5);

    BOOST_CHECK(matchingImageCollection::refineFundamental(xI, xJ, N, N, 1.0, F));
    BOOST_CHECK_SMALL(maxError(F), 1e-3);
    BOOST_CHECK_SMALL((N.inverse().transpose() * F * N.inverse()).normalized().determinant(), 1e-12);
}
