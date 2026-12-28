// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/camera/cameraCommon.hpp>
#include <aliceVision/numeric/numeric.hpp>
#include <aliceVision/sfmDataIO/formatVersion.hpp>

#include <string>
#include <vector>

namespace aliceVision {
namespace sfmDataIO {

/**
 * @brief Values of an intrinsic, as stored in the properties of an Alembic camera.
 */
struct AlembicIntrinsic
{
    unsigned int width = 0;
    unsigned int height = 0;

    std::string type = camera::EINTRINSIC_enumToString(camera::EINTRINSIC::PINHOLE_CAMERA);
    std::string distortionType = camera::EDISTORTION_enumToString(camera::EDISTORTION::DISTORTION_NONE);
    std::string undistortionType = camera::EUNDISTORTION_enumToString(camera::EUNDISTORTION::UNDISTORTION_NONE);

    /// Focal length along x and y, principal point along x and y, in pixels
    std::vector<double> params;

    std::vector<double> distortionParams;
    bool distortionLocked = false;

    std::vector<double> undistortionParams;
    Vec2 undistortionOffset = {0.0, 0.0};
    double undistortionDiagonal = 0.0;
    double undistortionPixelAspectRatio = 1.0;
    bool undistortionDesqueezed = false;
    bool undistortionLocked = false;
};

/// Steps upgrading an intrinsic to the current layout
const MigrationChain<AlembicIntrinsic>& alembicIntrinsicMigrations();

/// Steps upgrading the world transform of a camera to the current layout
const MigrationChain<Mat4>& alembicCameraTransformMigrations();

/// Steps upgrading the world transform of a rig to the current layout
const MigrationChain<Mat4>& alembicRigTransformMigrations();

/// Steps upgrading the position of a point to the current layout
const MigrationChain<Vec3>& alembicPointMigrations();

}  // namespace sfmDataIO
}  // namespace aliceVision
