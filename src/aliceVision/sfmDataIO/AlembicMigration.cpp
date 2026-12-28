// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "AlembicMigration.hpp"

#include <cmath>

namespace aliceVision {
namespace sfmDataIO {

namespace {

/// Change of axes between computer vision and computer graphics (opengl-like) conventions. It is its own inverse.
Mat4 getAxesFlip()
{
    return Vec4(1.0, -1.0, -1.0, 1.0).asDiagonal();
}

/// 1.2.0: the focal length is split into x and y
class SplitFocalLength : public IMigration<AlembicIntrinsic>
{
  public:
    Version target() const override
    {
        return Version(1, 2, 0);
    }

    void apply(AlembicIntrinsic& intrinsic) const override
    {
        if (!intrinsic.params.empty())
        {
            const double focalLength = intrinsic.params.front();
            intrinsic.params.insert(intrinsic.params.begin(), focalLength);
        }
    }
};

/// 1.2.1: the principal point is relative to the image center, no more to the top-left corner
class CenterPrincipalPoint : public IMigration<AlembicIntrinsic>
{
  public:
    Version target() const override
    {
        return Version(1, 2, 1);
    }

    void apply(AlembicIntrinsic& intrinsic) const override
    {
        if (intrinsic.params.size() >= 4)
        {
            intrinsic.params[2] -= static_cast<double>(intrinsic.width) / 2.0;
            intrinsic.params[3] -= static_cast<double>(intrinsic.height) / 2.0;
        }
    }
};

/// 1.2.3: the camera world is in computer graphics convention, as the camera itself
class FlipCameraWorldAxes : public IMigration<Mat4>
{
  public:
    Version target() const override
    {
        return Version(1, 2, 3);
    }

    void apply(Mat4& transform) const override
    {
        transform = getAxesFlip() * transform;
    }
};

/// 1.2.3: both the rig and its world are in computer graphics convention
class FlipRigAxes : public IMigration<Mat4>
{
  public:
    Version target() const override
    {
        return Version(1, 2, 3);
    }

    void apply(Mat4& transform) const override
    {
        transform = getAxesFlip() * transform * getAxesFlip();
    }
};

/// 1.2.3: the points are in computer graphics convention
class FlipPointAxes : public IMigration<Vec3>
{
  public:
    Version target() const override
    {
        return Version(1, 2, 3);
    }

    void apply(Vec3& point) const override
    {
        point.y() = -point.y();
        point.z() = -point.z();
    }
};

/// 1.2.7: the undistortion diagonal is stored, no more deduced from the image size
class AddUndistortionDiagonal : public IMigration<AlembicIntrinsic>
{
  public:
    Version target() const override
    {
        return Version(1, 2, 7);
    }

    void apply(AlembicIntrinsic& intrinsic) const override
    {
        intrinsic.undistortionDiagonal = 0.5 * std::hypot(static_cast<double>(intrinsic.width), static_cast<double>(intrinsic.height));
    }
};

/// 1.2.8: the distortion and undistortion types are separated from the camera type
class SplitIntrinsicType : public IMigration<AlembicIntrinsic>
{
  public:
    Version target() const override
    {
        return Version(1, 2, 8);
    }

    void apply(AlembicIntrinsic& intrinsic) const override
    {
        camera::EINTRINSIC intrinsicType;
        camera::EDISTORTION distortionType;
        camera::EUNDISTORTION undistortionType;
        camera::compatibilityStringToEnums(intrinsic.type, intrinsicType, distortionType, undistortionType);

        intrinsic.type = camera::EINTRINSIC_enumToString(intrinsicType);
        intrinsic.distortionType = camera::EDISTORTION_enumToString(distortionType);
        intrinsic.undistortionType = camera::EUNDISTORTION_enumToString(undistortionType);
    }
};

/// 1.2.9: the undistortion has a pixel aspect ratio
class AddUndistortionPixelAspectRatio : public IMigration<AlembicIntrinsic>
{
  public:
    Version target() const override
    {
        return Version(1, 2, 9);
    }

    void apply(AlembicIntrinsic& intrinsic) const override
    {
        intrinsic.undistortionPixelAspectRatio = 1.0;
        intrinsic.undistortionDesqueezed = false;
    }
};

/// 1.2.10: the distortion can be locked separately
class AddDistortionLock : public IMigration<AlembicIntrinsic>
{
  public:
    Version target() const override
    {
        return Version(1, 2, 10);
    }

    void apply(AlembicIntrinsic& intrinsic) const override
    {
        intrinsic.distortionLocked = false;
    }
};

}  // namespace

const MigrationChain<AlembicIntrinsic>& alembicIntrinsicMigrations()
{
    static const MigrationChain<AlembicIntrinsic> chain = []() {
        MigrationChain<AlembicIntrinsic> steps;
        steps.add<SplitFocalLength>();
        steps.add<CenterPrincipalPoint>();
        steps.add<AddUndistortionDiagonal>();
        steps.add<SplitIntrinsicType>();
        steps.add<AddUndistortionPixelAspectRatio>();
        steps.add<AddDistortionLock>();
        return steps;
    }();

    return chain;
}

const MigrationChain<Mat4>& alembicCameraTransformMigrations()
{
    static const MigrationChain<Mat4> chain = []() {
        MigrationChain<Mat4> steps;
        steps.add<FlipCameraWorldAxes>();
        return steps;
    }();

    return chain;
}

const MigrationChain<Mat4>& alembicRigTransformMigrations()
{
    static const MigrationChain<Mat4> chain = []() {
        MigrationChain<Mat4> steps;
        steps.add<FlipRigAxes>();
        return steps;
    }();

    return chain;
}

const MigrationChain<Vec3>& alembicPointMigrations()
{
    static const MigrationChain<Vec3> chain = []() {
        MigrationChain<Vec3> steps;
        steps.add<FlipPointAxes>();
        return steps;
    }();

    return chain;
}

}  // namespace sfmDataIO
}  // namespace aliceVision
