// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/numeric/numeric.hpp>

#include <vector>

namespace aliceVision {
namespace multiview {
namespace resection {

/**
 * @brief Absolute pose of a calibrated camera from three 3D-to-2D correspondences.
 *
 * The depths of the 3 points are found by intersecting two quadratic cones, using a degenerate member of their pencil.
 * Contrary to P3PSolver, only the poses built from real solutions with positive depths are returned.
 *
 * @ref [1] Lambda Twist: An Accurate Fast Robust Perspective Three Point (P3P) Solver.
 *          Mikael Persson and Klas Nordberg. ECCV 2018.
 */
class P3PLambdaTwistSolver
{
  public:
    /**
     * @brief Solve the problem of camera pose.
     *
     * @param[in] lifted 2d points lifted on the unit sphere. One per column.
     * @param[in] structure Corresponding 3d points. One per column.
     * @param[out] models A list of at most 4 candidate solutions (world to camera transformations).
     *                    It is empty if there is no valid pose, or if the 3d points are collinear or coincident.
     */
    void solve(const Mat3& lifted, const Mat3& structure, std::vector<Eigen::Matrix4d>& models) const;
};

}  // namespace resection
}  // namespace multiview
}  // namespace aliceVision
