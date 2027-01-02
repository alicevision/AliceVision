// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/camera/Equidistant.hpp>
#include <aliceVision/camera/Equirectangular.hpp>
#include <aliceVision/camera/Pinhole.hpp>
#include <aliceVision/camera/camera.hpp>
#include <aliceVision/multiview/essential.hpp>
#include <aliceVision/multiview/relativePose/RelativeSphericalKernel.hpp>
#include <aliceVision/multiview/relativePose/RotationSphericalKernel.hpp>
#include <aliceVision/robustEstimation/NACRansac.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <vector>

#define BOOST_TEST_MODULE RelativePoseNFA

#include <boost/test/unit_test.hpp>

using namespace aliceVision;

namespace {

using multiview::relativePose::RelativeSphericalKernel;
using multiview::relativePose::RotationSphericalKernel;

std::map<std::string, std::shared_ptr<camera::IntrinsicBase>> createCameras()
{
    const double width = 3840.0;
    const double height = 2160.0;
    const auto pinhole = [&](double focalMm) {
        const double focal = focalMm * width / 36.0;
        return camera::createPinhole(
          camera::EDISTORTION::DISTORTION_NONE, camera::EUNDISTORTION::UNDISTORTION_NONE, width, height, focal, focal, 0.0, 0.0);
    };

    std::map<std::string, std::shared_ptr<camera::IntrinsicBase>> cameras;
    cameras["pinhole 20mm"] = pinhole(20.0);
    cameras["pinhole 35mm"] = pinhole(35.0);
    cameras["pinhole 100mm"] = pinhole(100.0);
    cameras["pinhole anamorphic"] = camera::createPinhole(
      camera::EDISTORTION::DISTORTION_NONE, camera::EUNDISTORTION::UNDISTORTION_NONE, width, height, 2700.0, 5400.0, 0.0, 0.0);
    cameras["pinhole distorted"] = camera::createPinhole(
      camera::EDISTORTION::DISTORTION_RADIALK1, camera::EUNDISTORTION::UNDISTORTION_NONE, width, height, 3733.0, 3733.0, 0.0, 0.0, {-0.1});
    cameras["equidistant"] = camera::createEquidistant(camera::EDISTORTION::DISTORTION_NONE, width, height, 1200.0);
    // Circular fisheye: the corners of the image are more than 180 degrees away from the optical axis
    const auto fisheye = camera::createEquidistant(camera::EDISTORTION::DISTORTION_NONE, width, height, 1200.0);
    const double fisheyeFocal = 1200.0 * fisheye->getHorizontalFov() / M_PI;
    fisheye->setScale(Vec2(fisheyeFocal, fisheyeFocal));
    cameras["equidistant 180deg"] = fisheye;
    cameras["equirectangular"] = std::make_shared<camera::Equirectangular>(3840, 1920, 3840.0 / (2.0 * M_PI), 3840.0 / (2.0 * M_PI), 0.0, 0.0);
    return cameras;
}

std::vector<Vec2> randomPixels(const camera::IntrinsicBase& camera, std::size_t count, std::mt19937& generator)
{
    std::uniform_real_distribution<double> x(0.0, camera.w());
    std::uniform_real_distribution<double> y(0.0, camera.h());
    const auto* fisheye = dynamic_cast<const camera::Equidistant*>(&camera);
    std::vector<Vec2> pixels;
    while (pixels.size() < count)
    {
        const double px = x(generator);
        double py = y(generator);
        if (camera.getType() == camera::EINTRINSIC::EQUIRECTANGULAR_CAMERA)
        {
            // Uniform directions on the sphere: uniform pixels would gather at the poles
            py = camera.h() * std::acos(1.0 - 2.0 * py / camera.h()) / M_PI;
        }
        if (fisheye && (Vec2(px, py) - fisheye->getCircleCenter()).norm() > fisheye->getCircleRadius())
        {
            // No feature is extracted outside of the image circle
            continue;
        }
        pixels.emplace_back(px, py);
    }
    return pixels;
}

Mat3 randomRotation(std::mt19937& generator, double maxAngle)
{
    std::normal_distribution<double> normal(0.0, 1.0);
    std::uniform_real_distribution<double> angle(0.0, maxAngle);
    const double x = normal(generator);
    const double y = normal(generator);
    const double z = normal(generator);
    return Eigen::AngleAxisd(angle(generator), Vec3(x, y, z).normalized()).toRotationMatrix();
}

Mat3 randomEssential(std::mt19937& generator)
{
    std::normal_distribution<double> normal(0.0, 1.0);
    const double x = normal(generator);
    const double y = normal(generator);
    const double z = normal(generator);
    return CrossProductMatrix(Vec3(x, y, z).normalized()) * randomRotation(generator, 0.2);
}

/// Ratio between the measured probability of a random match to be under an error, and the one used in the NFA
template<class Kernel, class RandomModel>
double measuredOverExpected(const camera::IntrinsicBase& camera, double pixels, RandomModel&& randomModel)
{
    // The models are close to each other: draw new matches regularly to get independent samples
    const std::size_t nbDraws = 100;
    const std::size_t nbModels = 4;
    const std::size_t nbMatches = 5000;
    const double maxError = camera.pixelToAngle(pixels);

    std::mt19937 generator(0);
    std::size_t count = 0;
    double expected = 0.0;
    std::vector<double> errors(nbMatches);
    for (std::size_t draw = 0; draw < nbDraws; ++draw)
    {
        const std::vector<Vec2> x1 = randomPixels(camera, nbMatches, generator);
        const std::vector<Vec2> x2 = randomPixels(camera, nbMatches, generator);
        const Kernel kernel(camera, camera, x1, x2);
        expected = std::pow(10.0, kernel.logalpha0() + kernel.errorVectorDimension() * std::log10(maxError));

        for (std::size_t i = 0; i < nbModels; ++i)
        {
            kernel.errors(robustEstimation::Mat3Model(randomModel(generator)), errors);
            count += std::count_if(errors.begin(), errors.end(), [&](double error) { return error <= maxError; });
        }
    }

    const double measured = static_cast<double>(count) / static_cast<double>(nbDraws * nbModels * nbMatches);
    return measured / expected;
}

struct RobustResult
{
    std::size_t nbInliers = 0;
    std::size_t nbWrongInliers = 0;
};

/// Matches between two views of a scene, followed by random matches. No translation for a pure rotation
template<class Kernel>
RobustResult estimate(const camera::IntrinsicBase& camera, const Vec3& translation, std::size_t nbCorrect, double maxPixels, int seed)
{
    const std::size_t nbMatches = 300;
    std::mt19937 generator(seed);
    std::uniform_real_distribution<double> depth(5.0, 15.0);
    std::normal_distribution<double> noise(0.0, 0.5);
    const Mat3 rotation = randomRotation(generator, 0.2);

    std::vector<Vec2> x1;
    std::vector<Vec2> x2;
    while (x1.size() < nbCorrect)
    {
        const Vec2 pixel = randomPixels(camera, 1, generator).front();
        const Vec3 point = rotation * (camera.backProjectUnit(pixel) * depth(generator)) + translation;
        const Vec2 projection = camera.transformProject(Eigen::Matrix4d(Eigen::Matrix4d::Identity()), point.homogeneous(), true);
        if (!camera.isVisibleRay(point) || !camera.isVisible(projection))
        {
            continue;
        }
        const double noiseX = noise(generator);
        x1.push_back(pixel);
        x2.push_back(projection + Vec2(noiseX, noise(generator)));
    }
    const std::vector<Vec2> wrong1 = randomPixels(camera, nbMatches - nbCorrect, generator);
    const std::vector<Vec2> wrong2 = randomPixels(camera, nbMatches - nbCorrect, generator);
    x1.insert(x1.end(), wrong1.begin(), wrong1.end());
    x2.insert(x2.end(), wrong2.begin(), wrong2.end());

    const Kernel kernel(camera, camera, x1, x2);
    std::vector<std::size_t> inliers;
    robustEstimation::Mat3Model model;
    const double precision = maxPixels > 0.0 ? camera.pixelToAngle(maxPixels) : std::numeric_limits<double>::infinity();
    robustEstimation::NACRANSAC(kernel, generator, inliers, 2000, &model, precision);

    RobustResult result;
    result.nbInliers = inliers.size();
    result.nbWrongInliers = std::count_if(inliers.begin(), inliers.end(), [&](std::size_t id) { return id >= nbCorrect; });
    return result;
}

}  // namespace

// The NFA is only valid if alpha is the probability of a random match to be under the error
BOOST_AUTO_TEST_CASE(RelativePoseNFA_essentialProbability)
{
    for (const auto& [name, camera] : createCameras())
    {
        for (const double pixels : {4.0, 20.0, 60.0})
        {
            const double ratio = measuredOverExpected<RelativeSphericalKernel>(*camera, pixels, randomEssential);
            BOOST_TEST_MESSAGE("essential, " << name << ", " << pixels << " px: measured / expected = " << ratio);
            // Upper bound: most of the epipolar lines are shorter than the longest arc of the image
            BOOST_CHECK_GT(ratio, 1.0 / 3.0);
            BOOST_CHECK_LT(ratio, 1.1);
        }
    }
}

BOOST_AUTO_TEST_CASE(RelativePoseNFA_rotationProbability)
{
    for (const auto& [name, camera] : createCameras())
    {
        for (const double pixels : {20.0, 60.0, 120.0})
        {
            const double ratio = measuredOverExpected<RotationSphericalKernel>(
              *camera, pixels, [](std::mt19937& generator) { return randomRotation(generator, 0.02); });
            BOOST_TEST_MESSAGE("rotation, " << name << ", " << pixels << " px: measured / expected = " << ratio);
            BOOST_CHECK_GT(ratio, 0.8);
            BOOST_CHECK_LT(ratio, 1.25);
        }
    }
}

// Without an upper bound of the precision, the threshold must still separate the correct matches from the random ones
BOOST_AUTO_TEST_CASE(RelativePoseNFA_automaticThreshold)
{
    const std::size_t nbCorrect = 120;
    for (const auto& [name, camera] : createCameras())
    {
        for (int seed = 0; seed < 3; ++seed)
        {
            BOOST_TEST_CONTEXT(name << ", seed " << seed)
            {
                const RobustResult essential = estimate<RelativeSphericalKernel>(*camera, Vec3(1.5, 0.5, 0.5), nbCorrect, 0.0, seed);
                BOOST_CHECK_GT(essential.nbInliers, 100);
                BOOST_CHECK_LT(essential.nbWrongInliers, 10);

                const RobustResult rotation = estimate<RotationSphericalKernel>(*camera, Vec3::Zero(), nbCorrect, 0.0, seed);
                BOOST_CHECK_GT(rotation.nbInliers, 100);
                BOOST_CHECK_LT(rotation.nbWrongInliers, 10);
            }
        }
    }
}

// Random matches must not be reported as a valid model
BOOST_AUTO_TEST_CASE(RelativePoseNFA_randomMatches)
{
    for (const auto& [name, camera] : createCameras())
    {
        for (int seed = 0; seed < 3; ++seed)
        {
            for (const double maxPixels : {0.0, 4.0})
            {
                BOOST_TEST_CONTEXT(name << ", seed " << seed << ", precision " << maxPixels)
                {
                    BOOST_CHECK_EQUAL(estimate<RelativeSphericalKernel>(*camera, Vec3::Zero(), 0, maxPixels, seed).nbInliers, 0);
                    BOOST_CHECK_EQUAL(estimate<RotationSphericalKernel>(*camera, Vec3::Zero(), 0, maxPixels, seed).nbInliers, 0);
                }
            }
        }
    }
}

// The dot product of two identical unit vectors may be slightly above 1
BOOST_AUTO_TEST_CASE(RelativePoseNFA_rotationErrorIsFinite)
{
    std::mt19937 generator(0);
    const auto camera = createCameras().at("pinhole 35mm");
    const std::vector<Vec2> pixels = randomPixels(*camera, 1000, generator);
    const RotationSphericalKernel kernel(*camera, *camera, pixels, pixels);
    std::vector<double> errors(pixels.size());
    kernel.errors(robustEstimation::Mat3Model(Mat3::Identity()), errors);
    BOOST_CHECK_EQUAL(std::count_if(errors.begin(), errors.end(), [](double error) { return !(error >= 0.0 && error < 1e-6); }), 0);
}
