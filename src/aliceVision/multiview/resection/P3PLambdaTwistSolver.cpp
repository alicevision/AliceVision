// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "P3PLambdaTwistSolver.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

namespace aliceVision {
namespace multiview {
namespace resection {

namespace {

/**
 * @brief Adjugate of a symmetric matrix.
 */
Mat3 symmetricAdjugate(const Mat3& M)
{
    Mat3 adjugate;
    adjugate.col(0) = M.col(1).cross(M.col(2));
    adjugate.col(1) = M.col(2).cross(M.col(0));
    adjugate.col(2) = M.col(0).cross(M.col(1));
    return adjugate;
}

/**
 * @brief Find a real root of x^3 + a x^2 + b x + c.
 * If there are 3 real roots, the most isolated one is returned, as it is the best conditioned.
 */
double solveCubic(double a, double b, double c)
{
    // depressed cubic y^3 + p y + q, with x = y - a / 3
    const double shift = a / 3.0;
    const double p = b - a * shift;
    const double q = shift * (2.0 * shift * shift - b) + c;
    const double discriminant = q * q / 4.0 + p * p * p / 27.0;

    double y;
    if (discriminant >= 0.0)
    {
        // add the terms of same sign to avoid any cancellation
        const double u = std::cbrt(-q / 2.0 - std::copysign(std::sqrt(discriminant), q));
        y = (u == 0.0) ? 0.0 : u - p / (3.0 * u);
    }
    else
    {
        // p is negative here. The most isolated root has the sign of -q
        const double radius = std::sqrt(-p / 3.0);
        const double cosine = std::min(1.0, std::abs(q) / (2.0 * radius * radius * radius));
        y = std::copysign(2.0 * radius * std::cos(std::acos(cosine) / 3.0), -q);
    }

    double x = y - shift;
    for (int iteration = 0; iteration < 2; ++iteration)
    {
        const double value = ((x + a) * x + b) * x + c;
        const double derivative = (3.0 * x + 2.0 * a) * x + b;
        if (derivative == 0.0)
        {
            break;
        }
        x -= value / derivative;
    }
    return x;
}

/**
 * @brief Find the directions (x, y) such that A x^2 + 2 B x y + C y^2 = 0.
 * @param[out] roots the directions, up to a scale factor
 * @return the number of real directions, 0 or 2 (a double root is returned twice)
 */
int solveHomogeneousQuadratic(double A, double B, double C, std::array<Vec2, 2>& roots)
{
    // tolerance on the discriminant, to keep the double roots despite the rounding errors
    const double relativeTolerance = 1e-12;

    const double discriminant = B * B - A * C;
    if (!(discriminant >= -relativeTolerance * (B * B + std::abs(A * C))))
    {
        return 0;
    }

    const double q = -(B + std::copysign(std::sqrt(std::max(0.0, discriminant)), B));
    roots[0] = Vec2(q, A);
    roots[1] = Vec2(C, q);
    return 2;
}

/**
 * @brief Directions (x, y) such that x u + y v belongs to the cone of matrix M.
 */
int intersectConeWithPlane(const Mat3& M, const Vec3& u, const Vec3& v, std::array<Vec2, 2>& roots)
{
    return solveHomogeneousQuadratic(u.dot(M * u), u.dot(M * v), v.dot(M * v), roots);
}

/**
 * @brief Refine the depths with a few Newton iterations on the 3 distances between the points.
 * @param[in] squaredDistances squared distances between the 3d points (0,1), (0,2) and (1,2)
 * @param[in] squaredChords squared distances between the directions (0,1), (0,2) and (1,2)
 * @param[in,out] depths depths of the 3 points
 * @return false if the depths do not match the distances
 */
bool refineDepths(const Vec3& squaredDistances, const Vec3& squaredChords, Vec3& depths)
{
    const int maxIterations = 5;
    // errors relative to each distance, so that a short edge is as accurate as the others
    const double tolerance = 1e-14;
    const double acceptedError = 1e-6;

    // |li yi - lj yj|^2 = (li - lj)^2 + li lj |yi - yj|^2 is accurate even if the directions are almost identical
    const auto computeResiduals = [&](const Vec3& l) {
        const double d01 = l(0) - l(1);
        const double d02 = l(0) - l(2);
        const double d12 = l(1) - l(2);
        return Vec3(d01 * d01 + l(0) * l(1) * squaredChords(0) - squaredDistances(0),
                    d02 * d02 + l(0) * l(2) * squaredChords(1) - squaredDistances(1),
                    d12 * d12 + l(1) * l(2) * squaredChords(2) - squaredDistances(2));
    };

    Vec3 residuals = computeResiduals(depths);
    double error = residuals.cwiseQuotient(squaredDistances).lpNorm<Eigen::Infinity>();
    for (int iteration = 0; iteration < maxIterations && error > tolerance; ++iteration)
    {
        const double d01 = depths(0) - depths(1);
        const double d02 = depths(0) - depths(2);
        const double d12 = depths(1) - depths(2);

        Mat3 jacobian;
        jacobian << 2.0 * d01 + depths(1) * squaredChords(0), -2.0 * d01 + depths(0) * squaredChords(0), 0.0,
                    2.0 * d02 + depths(2) * squaredChords(1), 0.0, -2.0 * d02 + depths(0) * squaredChords(1),
                    0.0, 2.0 * d12 + depths(2) * squaredChords(2), -2.0 * d12 + depths(1) * squaredChords(2);

        const Vec3 candidate = depths - jacobian.inverse() * residuals;
        const Vec3 candidateResiduals = computeResiduals(candidate);
        const double candidateError = candidateResiduals.cwiseQuotient(squaredDistances).lpNorm<Eigen::Infinity>();
        if (!(candidateError < error))
        {
            break;
        }
        depths = candidate;
        residuals = candidateResiduals;
        error = candidateError;
    }

    return error < acceptedError && depths.minCoeff() > 0.0;
}

/**
 * @brief Orthonormal frame attached to a triangle.
 * The edge (A, B) should be the longest one, for a better accuracy.
 */
Mat3 triangleFrame(const Vec3& A, const Vec3& B, const Vec3& C)
{
    Mat3 frame;
    frame.col(0) = (B - A).normalized();
    frame.col(2) = frame.col(0).cross(C - A).normalized();
    frame.col(1) = frame.col(2).cross(frame.col(0));
    return frame;
}

}  // namespace

void P3PLambdaTwistSolver::solve(const Mat3& inputLifted, const Mat3& inputStructure, std::vector<Eigen::Matrix4d>& models) const
{
    // smallest accepted ratio between the area of the triangle and its squared size
    const double minRelativeArea = 1e-7;

    models.clear();

    // Reorder the points so that the longest edge is (1, 2): it is the reference of the two cones and of the frames.
    // Using a short edge instead would cancel most of the significant digits.
    const Vec3 oppositeEdges((inputStructure.col(1) - inputStructure.col(2)).squaredNorm(),
                             (inputStructure.col(2) - inputStructure.col(0)).squaredNorm(),
                             (inputStructure.col(0) - inputStructure.col(1)).squaredNorm());
    Eigen::Index first = 0;
    oppositeEdges.maxCoeff(&first);
    Mat3 lifted;
    Mat3 structure;
    for (Eigen::Index i = 0; i < 3; ++i)
    {
        lifted.col(i) = inputLifted.col((first + i) % 3);
        structure.col(i) = inputStructure.col((first + i) % 3);
    }

    Vec3 squaredDistances((structure.col(0) - structure.col(1)).squaredNorm(),
                          (structure.col(0) - structure.col(2)).squaredNorm(),
                          (structure.col(1) - structure.col(2)).squaredNorm());
    const double squaredScale = squaredDistances.maxCoeff();
    const double area = (structure.col(1) - structure.col(0)).cross(structure.col(2) - structure.col(0)).norm();
    if (!(area > minRelativeArea * squaredScale))
    {
        // collinear, coincident or invalid points
        return;
    }

    // Work on a triangle of unit size, so the tolerances do not depend on the unit of the scene
    const double scale = std::sqrt(squaredScale);
    squaredDistances /= squaredScale;

    const Vec3 squaredChords((lifted.col(0) - lifted.col(1)).squaredNorm(),
                             (lifted.col(0) - lifted.col(2)).squaredNorm(),
                             (lifted.col(1) - lifted.col(2)).squaredNorm());

    // The depths L verify L' Mij L = aij, for each pair of points
    const double a01 = squaredDistances(0);
    const double a02 = squaredDistances(1);
    const double a12 = squaredDistances(2);
    const double b01 = 1.0 - 0.5 * squaredChords(0);
    const double b02 = 1.0 - 0.5 * squaredChords(1);
    const double b12 = 1.0 - 0.5 * squaredChords(2);

    // Two cones containing the depths: D1 = a12 M01 - a01 M12 and D2 = a12 M02 - a02 M12
    Mat3 D1;
    D1 << a12, -a12 * b01, 0.0,
          -a12 * b01, a12 - a01, a01 * b12,
          0.0, a01 * b12, -a01;
    Mat3 D2;
    D2 << a12, 0.0, -a12 * b02,
          0.0, -a02, a02 * b12,
          -a12 * b02, a02 * b12, a12 - a02;

    // Find a degenerate cone D0 = D1 + gamma D2 (a pair of planes), from det(D0) = 0
    Mat3 adjugate1 = symmetricAdjugate(D1);
    Mat3 adjugate2 = symmetricAdjugate(D2);
    double determinant1 = D1.col(0).dot(adjugate1.col(0));
    double determinant2 = D2.col(0).dot(adjugate2.col(0));
    if (std::abs(determinant1) > std::abs(determinant2))
    {
        std::swap(D1, D2);
        std::swap(adjugate1, adjugate2);
        std::swap(determinant1, determinant2);
    }

    // If both determinants are negligible, D1 is already a pair of planes
    const double negligible = 1e-12;
    const double trace12 = D1.cwiseProduct(adjugate2).sum();
    const double trace21 = D2.cwiseProduct(adjugate1).sum();
    double gamma = 0.0;
    if (std::abs(determinant2) > negligible * std::max(std::abs(trace12), std::abs(trace21)))
    {
        gamma = solveCubic(trace12 / determinant2, trace21 / determinant2, determinant1 / determinant2);
    }
    const Mat3 D0 = D1 + gamma * D2;

    // The intersection of the 2 planes is the null space of D0
    const Mat3 adjugate0 = symmetricAdjugate(D0);
    Eigen::Index largestColumn = 0;
    adjugate0.colwise().squaredNorm().maxCoeff(&largestColumn);
    const Vec3 axis = adjugate0.col(largestColumn).normalized();
    const Vec3 u = axis.unitOrthogonal();
    const Vec3 v = axis.cross(u);

    std::array<Vec2, 2> planes;
    const int nbPlanes = intersectConeWithPlane(D0, u, v, planes);

    const Mat3 structureFrame = triangleFrame(structure.col(1), structure.col(2), structure.col(0));

    for (int idPlane = 0; idPlane < nbPlanes; ++idPlane)
    {
        const Vec3 w = (planes[idPlane](0) * u + planes[idPlane](1) * v).normalized();

        // Intersect the plane with another cone of the pencil.
        // D1 = -gamma D2 on this plane: use the largest one, as the other may only contain rounding errors
        std::array<Vec2, 2> lines;
        const int nbLines = intersectConeWithPlane(std::abs(gamma) > 1.0 ? D1 : D2, axis, w, lines);
        for (int idLine = 0; idLine < nbLines; ++idLine)
        {
            Vec3 depths = (lines[idLine](0) * axis + lines[idLine](1) * w).normalized();
            if (depths.sum() < 0.0)
            {
                depths = -depths;
            }
            // Points behind the camera (this also rejects the invalid values)
            if (!(depths.minCoeff() > 0.0))
            {
                continue;
            }

            // Set the scale from the perimeter of the triangle
            const double d01 = depths(0) - depths(1);
            const double d02 = depths(0) - depths(2);
            const double d12 = depths(1) - depths(2);
            const double unscaled = d01 * d01 + depths(0) * depths(1) * squaredChords(0) +
                                    d02 * d02 + depths(0) * depths(2) * squaredChords(1) +
                                    d12 * d12 + depths(1) * depths(2) * squaredChords(2);
            depths *= std::sqrt(squaredDistances.sum() / unscaled);

            if (!refineDepths(squaredDistances, squaredChords, depths))
            {
                continue;
            }

            const Mat3 cameraPoints = scale * lifted * depths.asDiagonal();
            const Mat3 R = triangleFrame(cameraPoints.col(1), cameraPoints.col(2), cameraPoints.col(0)) * structureFrame.transpose();

            Eigen::Matrix4d model = Eigen::Matrix4d::Identity();
            model.block<3, 3>(0, 0) = R;
            model.block<3, 1>(0, 3) = (cameraPoints - R * structure).rowwise().mean();
            if (model.allFinite())
            {
                models.push_back(model);
            }
        }
    }
}

}  // namespace resection
}  // namespace multiview
}  // namespace aliceVision
