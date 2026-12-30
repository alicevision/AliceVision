// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/camera/Equidistant.hpp>
#include <aliceVision/camera/Pinhole.hpp>
#include <aliceVision/camera/camera.hpp>
#include <aliceVision/multiview/resection/ResectionSphericalKernel.hpp>
#include <aliceVision/robustEstimation/NACRansac.hpp>

#include <chrono>
#include <cmath>
#include <random>

#define BOOST_TEST_MODULE ResectionSphericalKernel

#include <boost/test/unit_test.hpp>
#include <boost/mpl/list.hpp>

using namespace aliceVision;
using namespace aliceVision::multiview::resection;

namespace {

// The standard distributions depend on the library implementation, contrary to the values of std::mt19937.
// The values are drawn one by one, as the evaluation order of function arguments is not specified.

/// Uniform value in [0, 1)
double randomUniform(std::mt19937& gen)
{
    return gen() / 4294967296.0;
}

/// Uniform position in an image
Vec2 randomPixel(std::mt19937& gen, double w, double h)
{
    const double x = w * randomUniform(gen);
    const double y = h * randomUniform(gen);
    return Vec2(x, y);
}

/// Gaussian noise (Box-Muller)
Vec2 randomNoise(std::mt19937& gen, double sigma)
{
    const double radius = sigma * std::sqrt(-2.0 * std::log(1.0 - randomUniform(gen)));
    const double angle = 2.0 * M_PI * randomUniform(gen);
    return Vec2(radius * std::cos(angle), radius * std::sin(angle));
}

}  // namespace

using Kernels = boost::mpl::list<ResectionSphericalKernel, ResectionSphericalLambdaTwistKernel>;

// the pose must be found in presence of noise and outliers
BOOST_AUTO_TEST_CASE_TEMPLATE(ResectionSphericalKernel_NACRansac, KernelT, Kernels)
{
    const int w = 4000;
    const int h = 3000;
    const std::size_t nbPoints = 2000;
    std::shared_ptr<camera::IntrinsicBase> intrinsic =
      camera::createPinhole(camera::EDISTORTION::DISTORTION_NONE, camera::EUNDISTORTION::UNDISTORTION_NONE, w, h, 3000.0, 3000.0, 0.0, 0.0);

    for (const double inlierRatio : {0.9, 0.5, 0.1})
    {
        std::mt19937 gen(7);

        Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
        pose.block<3, 3>(0, 0) = Eigen::AngleAxisd(0.7, Vec3(1.0, 2.0, 3.0).normalized()).toRotationMatrix();
        pose.block<3, 1>(0, 3) = Vec3(0.5, -1.0, 2.0);
        const Eigen::Matrix4d inversePose = pose.inverse();

        std::vector<Eigen::Vector3d> structure;
        std::vector<Eigen::Vector2d> observations;
        const std::size_t nbInliers = std::size_t(inlierRatio * nbPoints);
        for (std::size_t i = 0; i < nbPoints; ++i)
        {
            const double depth = 4.0 + 8.0 * randomUniform(gen);
            const Vec2 pixel = randomPixel(gen, w, h);
            const Vec4 cameraPoint((pixel.x() - w / 2.0) / 3000.0 * depth, (pixel.y() - h / 2.0) / 3000.0 * depth, depth, 1.0);
            const Vec4 point = inversePose * cameraPoint;
            structure.push_back(point.head<3>());
            if (i < nbInliers)
            {
                observations.push_back(intrinsic->transformProject(pose, point, true) + randomNoise(gen, 0.5));
            }
            else
            {
                observations.push_back(randomPixel(gen, w, h));
            }
        }

        const KernelT kernel(intrinsic, structure, observations);
        Eigen::Matrix4d model = Eigen::Matrix4d::Identity();
        std::vector<std::size_t> inliers;
        std::mt19937 randomNumberGenerator(0);

        const auto start = std::chrono::steady_clock::now();
        const auto result = robustEstimation::NACRANSAC(kernel, randomNumberGenerator, inliers, 50000, &model);
        const std::chrono::duration<double> duration = std::chrono::steady_clock::now() - start;
        BOOST_TEST_MESSAGE("inlier ratio " << inlierRatio << ": " << inliers.size() << " inliers, threshold " << result.first << ", " << duration.count()
                                           << " s");

        BOOST_TEST_CONTEXT("inlier ratio " << inlierRatio)
        {
            BOOST_CHECK_LT(result.second, 0.0);
            BOOST_CHECK_GT(inliers.size(), 0.8 * nbInliers);
            BOOST_CHECK_LT(inliers.size(), 1.1 * nbInliers);
            BOOST_CHECK_SMALL((model.block<3, 3>(0, 0) - pose.block<3, 3>(0, 0)).norm(), 2e-3);
            BOOST_CHECK_SMALL((model.block<3, 1>(0, 3) - pose.block<3, 1>(0, 3)).norm(), 2e-2);
        }
    }
}

// the errors must be the distances, in undistorted pixels, between the observations and the projections
BOOST_AUTO_TEST_CASE(ResectionSphericalKernel_errors)
{
    const int w = 4000;
    const int h = 3000;
    const std::vector<std::shared_ptr<camera::IntrinsicBase>> intrinsics = {
      camera::createPinhole(camera::EDISTORTION::DISTORTION_NONE, camera::EUNDISTORTION::UNDISTORTION_NONE, w, h, 3000.0, 3100.0, 20.0, -30.0),
      camera::createPinhole(
        camera::EDISTORTION::DISTORTION_RADIALK3, camera::EUNDISTORTION::UNDISTORTION_NONE, w, h, 3000.0, 3100.0, 20.0, -30.0, {0.1, 0.05, -0.02}),
      camera::createEquidistant(camera::EDISTORTION::DISTORTION_NONE, w, h, 1500.0, 20.0, -30.0)};

    Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
    pose.block<3, 3>(0, 0) = Eigen::AngleAxisd(0.7, Vec3(1.0, 2.0, 3.0).normalized()).toRotationMatrix();
    pose.block<3, 1>(0, 3) = Vec3(0.5, -1.0, 2.0);

    for (std::size_t idIntrinsic = 0; idIntrinsic < intrinsics.size(); ++idIntrinsic)
    {
        std::shared_ptr<camera::IntrinsicBase> intrinsic = intrinsics[idIntrinsic];

        for (const std::size_t nbPoints : {4, 501})
        {
            std::mt19937 gen(11);
            std::vector<Eigen::Vector3d> structure;
            std::vector<Eigen::Vector2d> observations;
            for (std::size_t i = 0; i < nbPoints; ++i)
            {
                // points all around the camera, including behind
                const double x = 20.0 * randomUniform(gen) - 10.0;
                const double y = 20.0 * randomUniform(gen) - 10.0;
                const double z = 20.0 * randomUniform(gen) - 10.0;
                structure.emplace_back(x, y, z);
                observations.push_back(randomPixel(gen, w, h));
            }

            const ResectionSphericalKernel kernel(intrinsic, structure, observations);
            std::vector<double> errors(nbPoints);
            kernel.errors(pose, errors);

            double maxError = 0.0;
            for (std::size_t i = 0; i < nbPoints; ++i)
            {
                const double expected = intrinsic->residual(geometry::Pose3(pose), structure[i].homogeneous(), observations[i], true).norm();
                const double error = std::abs(errors[i] - expected) / std::max(1.0, expected);
                maxError = (error <= maxError) ? maxError : error;
            }
            BOOST_CHECK_MESSAGE(maxError < 1e-9, "camera " << idIntrinsic << ", " << nbPoints << " points: wrong errors, max error " << maxError);
        }
    }
}
