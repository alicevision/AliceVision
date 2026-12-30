// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/multiview/resection/P3PLambdaTwistSolver.hpp>
#include <aliceVision/multiview/resection/P3PSolver.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

#define BOOST_TEST_MODULE P3PLambdaTwistSolver

#include <boost/test/unit_test.hpp>

using namespace aliceVision;
using namespace aliceVision::multiview::resection;

namespace {

struct Problem
{
    Mat3 lifted;
    Mat3 structure;
    Mat3 R;
    Vec3 t;
    /// largest distance from the camera to the points
    double size = 1.0;
};

// The standard distributions depend on the library implementation, contrary to the values of std::mt19937.
// The values are drawn one by one, as the evaluation order of function arguments is not specified.

/// Uniform value in [0, 1)
double randomUniform(std::mt19937& gen)
{
    return gen() / 4294967296.0;
}

/// Uniform value in [min, max)
double randomUniform(std::mt19937& gen, double min, double max)
{
    return min + (max - min) * randomUniform(gen);
}

/// Direction in a cone of maxAngle around the optical axis
Vec3 randomDirection(std::mt19937& gen, double maxAngle)
{
    const double z = 1.0 - randomUniform(gen) * (1.0 - std::cos(maxAngle));
    const double phi = 2.0 * M_PI * randomUniform(gen);
    const double r = std::sqrt(std::max(0.0, 1.0 - z * z));
    return Vec3(r * std::cos(phi), r * std::sin(phi), z);
}

/// Vector with coordinates in [-1, 1)
Vec3 randomVector(std::mt19937& gen)
{
    Vec3 vector;
    for (int i = 0; i < 3; ++i)
    {
        vector(i) = randomUniform(gen, -1.0, 1.0);
    }
    return vector;
}

Mat3 randomRotation(std::mt19937& gen)
{
    const Vec3 axis = randomDirection(gen, M_PI);
    const double angle = randomUniform(gen, 0.0, 2.0 * M_PI);
    return Eigen::AngleAxisd(angle, axis).toRotationMatrix();
}

/// Build the problem from the 3 points in the camera frame and the pose
Problem createProblem(const Mat3& cameraPoints, const Mat3& R, const Vec3& t)
{
    Problem problem;
    problem.R = R;
    problem.t = t;
    problem.size = cameraPoints.colwise().norm().maxCoeff();
    for (int i = 0; i < 3; ++i)
    {
        problem.lifted.col(i) = cameraPoints.col(i).normalized();
        problem.structure.col(i) = R.transpose() * (cameraPoints.col(i) - t);
    }
    return problem;
}

/// Build the problem from the 3 points in the camera frame, with a random pose
Problem createProblem(std::mt19937& gen, const Mat3& cameraPoints, double scale)
{
    const Mat3 R = randomRotation(gen);
    const Vec3 t = scale * randomVector(gen);
    return createProblem(cameraPoints, R, t);
}

/// Random points seen in a cone of maxAngle around the optical axis
Problem randomProblem(std::mt19937& gen, double maxAngle, double scale)
{
    Mat3 cameraPoints;
    for (int i = 0; i < 3; ++i)
    {
        const double depth = scale * randomUniform(gen, 1.0, 10.0);
        cameraPoints.col(i) = depth * randomDirection(gen, maxAngle);
    }
    return createProblem(gen, cameraPoints, scale);
}

/// Largest distance between the input directions and the ones given by the pose
double directionError(const Problem& problem, const Eigen::Matrix4d& model)
{
    double error = 0.0;
    for (int i = 0; i < 3; ++i)
    {
        const Vec3 point = model.block<3, 3>(0, 0) * problem.structure.col(i) + model.block<3, 1>(0, 3);
        const double distance = (point.normalized() - problem.lifted.col(i)).norm();
        if (!std::isfinite(distance))
        {
            return std::numeric_limits<double>::infinity();
        }
        error = std::max(error, distance);
    }
    return error;
}

/// Error of the best model, both in rotation and in translation (relative to the size of the scene)
double poseError(const Problem& problem, const std::vector<Eigen::Matrix4d>& models)
{
    double error = std::numeric_limits<double>::infinity();
    for (const Eigen::Matrix4d& model : models)
    {
        const double rotationError = (model.block<3, 3>(0, 0) - problem.R).norm();
        const double translationError = (model.block<3, 1>(0, 3) - problem.t).norm() / problem.size;
        const double modelError = std::max(rotationError, translationError);
        if (modelError < error)
        {
            error = modelError;
        }
    }
    return error;
}

struct Statistics
{
    double foundRate = 0.0;
    double modelsPerSample = 0.0;
    double wrongModelsPerSample = 0.0;
};

template<typename SolverT>
Statistics evaluate(double maxAngle, double scale, int nbTrials)
{
    std::mt19937 gen(42);
    const SolverT solver;
    std::vector<Eigen::Matrix4d> models;
    std::size_t found = 0;
    std::size_t total = 0;
    std::size_t wrong = 0;
    for (int trial = 0; trial < nbTrials; ++trial)
    {
        const Problem problem = randomProblem(gen, maxAngle, scale);
        solver.solve(problem.lifted, problem.structure, models);
        if (poseError(problem, models) < 1e-4)
        {
            ++found;
        }
        total += models.size();
        for (const Eigen::Matrix4d& model : models)
        {
            if (!(directionError(problem, model) < 1e-3))
            {
                ++wrong;
            }
        }
    }

    Statistics statistics;
    statistics.foundRate = double(found) / nbTrials;
    statistics.modelsPerSample = double(total) / nbTrials;
    statistics.wrongModelsPerSample = double(wrong) / nbTrials;
    return statistics;
}

}  // namespace

// every returned pose must be a rotation that explains the 3 directions, whatever the scale and the field of view
BOOST_AUTO_TEST_CASE(P3PLambdaTwist_ReturnedPosesAreValid)
{
    std::mt19937 gen(1);
    const P3PLambdaTwistSolver solver;
    std::vector<Eigen::Matrix4d> models;

    for (const double maxAngle : {0.1, 0.6, 2.0})
    {
        for (const double scale : {1e-3, 1.0, 1e6})
        {
            double maxDirectionError = 0.0;
            double maxOrthogonalityError = 0.0;
            double minDeterminant = 1.0;
            std::size_t maxModels = 0;
            for (int trial = 0; trial < 20000; ++trial)
            {
                const Problem problem = randomProblem(gen, maxAngle, scale);
                solver.solve(problem.lifted, problem.structure, models);
                maxModels = std::max(maxModels, models.size());
                for (const Eigen::Matrix4d& model : models)
                {
                    const Mat3 R = model.block<3, 3>(0, 0);
                    maxDirectionError = std::max(maxDirectionError, directionError(problem, model));
                    maxOrthogonalityError = std::max(maxOrthogonalityError, (R * R.transpose() - Mat3::Identity()).norm());
                    minDeterminant = std::min(minDeterminant, R.determinant());
                }
            }
            BOOST_TEST_CONTEXT("maxAngle " << maxAngle << " scale " << scale)
            {
                BOOST_CHECK_LE(maxModels, 4);
                BOOST_CHECK_LT(maxDirectionError, 1e-5);
                BOOST_CHECK_LT(maxOrthogonalityError, 1e-10);
                BOOST_CHECK_GT(minDeterminant, 0.0);
            }
        }
    }
}

// the true pose must be found, about as often as with P3PSolver or more
BOOST_AUTO_TEST_CASE(P3PLambdaTwist_FindsTruePose)
{
    for (const double maxAngle : {0.1, 0.6, 2.0})
    {
        for (const double scale : {1e-3, 1.0, 1e6})
        {
            const Statistics lambdaTwist = evaluate<P3PLambdaTwistSolver>(maxAngle, scale, 50000);
            const Statistics kneip = evaluate<P3PSolver>(maxAngle, scale, 50000);
            BOOST_TEST_MESSAGE("maxAngle " << maxAngle << " scale " << scale << " | lambda twist: found " << lambdaTwist.foundRate << ", models "
                                           << lambdaTwist.modelsPerSample << ", wrong " << lambdaTwist.wrongModelsPerSample << " | kneip: found "
                                           << kneip.foundRate << ", models " << kneip.modelsPerSample << ", wrong "
                                           << kneip.wrongModelsPerSample);
            BOOST_TEST_CONTEXT("maxAngle " << maxAngle << " scale " << scale)
            {
                BOOST_CHECK_GT(lambdaTwist.foundRate, 0.999);
                BOOST_CHECK_GE(lambdaTwist.foundRate, kneip.foundRate - 1e-4);
                BOOST_CHECK_EQUAL(lambdaTwist.wrongModelsPerSample, 0.0);
            }
        }
    }
}

// thin triangles and points far away relative to their distances
BOOST_AUTO_TEST_CASE(P3PLambdaTwist_DifficultConfigurations)
{
    std::mt19937 gen(3);
    const P3PLambdaTwistSolver solver;
    std::vector<Eigen::Matrix4d> models;
    const int nbTrials = 20000;

    // {offset from the line, distance to the camera}, for points spread over a unit length
    const std::vector<std::pair<double, double>> configurations = {{1e-2, 5.0}, {1.0, 100.0}};
    for (const auto& [offset, distance] : configurations)
    {
        int found = 0;
        for (int trial = 0; trial < nbTrials; ++trial)
        {
            const Vec3 direction = randomDirection(gen, M_PI);
            const Vec3 center = distance * randomDirection(gen, 0.5);
            Mat3 cameraPoints;
            for (int i = 0; i < 3; ++i)
            {
                cameraPoints.col(i) = center + (i - 1.0) * direction + offset * randomVector(gen);
            }
            const Problem problem = createProblem(gen, cameraPoints, 1.0);
            solver.solve(problem.lifted, problem.structure, models);
            if (poseError(problem, models) < 1e-2)
            {
                ++found;
            }
        }
        BOOST_TEST_MESSAGE("offset " << offset << " distance " << distance << " found " << double(found) / nbTrials);
        BOOST_CHECK_GT(found, 0.99 * nbTrials);
    }
}

// two points much closer to each other than to the third one, whatever the order of the points
BOOST_AUTO_TEST_CASE(P3PLambdaTwist_ShortEdge)
{
    const P3PLambdaTwistSolver solver;
    std::vector<Eigen::Matrix4d> models;
    const int nbTrials = 5000;

    for (const double length : {1e-1, 1e-2, 1e-3, 1e-4})
    {
        for (int first = 0; first < 3; ++first)
        {
            std::mt19937 gen(7);
            int found = 0;
            for (int trial = 0; trial < nbTrials; ++trial)
            {
                const Vec3 point = 5.0 * randomDirection(gen, 0.5);
                Mat3 cameraPoints;
                cameraPoints.col(first) = point;
                cameraPoints.col((first + 1) % 3) = point + length * randomDirection(gen, M_PI);
                cameraPoints.col((first + 2) % 3) = point + randomDirection(gen, M_PI);
                const Problem problem = createProblem(gen, cameraPoints, 1.0);
                solver.solve(problem.lifted, problem.structure, models);
                if (poseError(problem, models) < 1e-2)
                {
                    ++found;
                }
            }
            BOOST_TEST_MESSAGE("length " << length << " first point " << first << " found " << double(found) / nbTrials);
            BOOST_TEST_CONTEXT("length " << length << " first point " << first)
            {
                BOOST_CHECK_GT(found, 0.995 * nbTrials);
            }
        }
    }
}

// equilateral triangle facing the camera: both cones are degenerate, up to the rounding errors
BOOST_AUTO_TEST_CASE(P3PLambdaTwist_SymmetricConfiguration)
{
    const P3PLambdaTwistSolver solver;
    std::vector<Eigen::Matrix4d> models;

    const Vec3 axis = Vec3(1.0, 2.0, 3.0).normalized();
    const Vec3 t(0.5, -1.0, 2.0);

    // fixed cases, as every one of them must succeed
    double maxError = 0.0;
    for (int idDepth = 0; idDepth <= 32; ++idDepth)
    {
        for (int idAngle = 0; idAngle < 20; ++idAngle)
        {
            Mat3 cameraPoints;
            for (int i = 0; i < 3; ++i)
            {
                const double angle = 2.0 * M_PI * i / 3.0;
                cameraPoints.col(i) = Vec3(std::cos(angle), std::sin(angle), 2.0 + 0.25 * idDepth);
            }
            const Mat3 R = Eigen::AngleAxisd(0.3 * idAngle, axis).toRotationMatrix();
            const Problem problem = createProblem(cameraPoints, R, t);
            solver.solve(problem.lifted, problem.structure, models);
            maxError = std::max(maxError, poseError(problem, models));
        }
    }
    BOOST_CHECK_LT(maxError, 1e-3);
}

// collinear or coincident points do not define a pose
BOOST_AUTO_TEST_CASE(P3PLambdaTwist_DegenerateStructure)
{
    std::mt19937 gen(4);
    const P3PLambdaTwistSolver solver;

    for (int trial = 0; trial < 1000; ++trial)
    {
        const Vec3 A = 5.0 * randomDirection(gen, 0.5);
        const Vec3 B = 7.0 * randomDirection(gen, 0.5);

        Mat3 collinear;
        collinear << A, 0.5 * (A + B), B;
        Mat3 twoCoincident;
        twoCoincident << A, B, B;
        Mat3 allCoincident;
        allCoincident << A, A, A;

        for (const Mat3& cameraPoints : {collinear, twoCoincident, allCoincident})
        {
            const Problem problem = createProblem(gen, cameraPoints, 1.0);
            // the output must be cleared
            std::vector<Eigen::Matrix4d> models(2, Eigen::Matrix4d::Identity());
            solver.solve(problem.lifted, problem.structure, models);
            BOOST_CHECK(models.empty());
        }
    }
}

// directions that do not match the points must never give invalid values
BOOST_AUTO_TEST_CASE(P3PLambdaTwist_RandomDirections)
{
    std::mt19937 gen(5);
    const P3PLambdaTwistSolver solver;
    std::vector<Eigen::Matrix4d> models;
    double maxDirectionError = 0.0;

    for (int trial = 0; trial < 50000; ++trial)
    {
        Problem problem = randomProblem(gen, 0.6, 1.0);
        for (int i = 0; i < 3; ++i)
        {
            problem.lifted.col(i) = randomDirection(gen, 0.6);
        }
        solver.solve(problem.lifted, problem.structure, models);
        for (const Eigen::Matrix4d& model : models)
        {
            maxDirectionError = std::max(maxDirectionError, directionError(problem, model));
        }
    }
    BOOST_CHECK_LT(maxDirectionError, 1e-5);
}
