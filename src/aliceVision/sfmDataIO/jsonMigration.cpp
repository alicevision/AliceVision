// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "jsonMigration.hpp"

#include <aliceVision/camera/cameraCommon.hpp>
#include <aliceVision/sfmDataIO/jsonIO.hpp>

#include <algorithm>
#include <cmath>
#include <string>

namespace aliceVision {
namespace sfmDataIO {

namespace {

/// Migration converting each intrinsic of the file separately
class IntrinsicMigration : public IMigration<bpt::ptree>
{
  public:
    void apply(bpt::ptree& fileTree) const override
    {
        const auto intrinsics = fileTree.get_child_optional("intrinsics");
        if (!intrinsics)
        {
            return;
        }

        for (bpt::ptree::value_type& intrinsicNode : *intrinsics)
        {
            applyToIntrinsic(intrinsicNode.second);
        }
    }

  protected:
    virtual void applyToIntrinsic(bpt::ptree& intrinsic) const = 0;
};

// The focal lengths are divided by the image size: a null size must not produce values which cannot be read back

double getImageWidth(const bpt::ptree& intrinsic)
{
    return std::max(1.0, intrinsic.get<double>("width"));
}

double getMaxImageSize(const bpt::ptree& intrinsic)
{
    return std::max(getImageWidth(intrinsic), intrinsic.get<double>("height"));
}

/// 1.2.0: the focal length is split into x and y
class SplitFocalLength : public IntrinsicMigration
{
  public:
    Version target() const override
    {
        return Version(1, 2, 0);
    }

  protected:
    void applyToIntrinsic(bpt::ptree& intrinsic) const override
    {
        const double focalLength = intrinsic.get<double>("pxFocalLength", -1.0);

        intrinsic.erase("pxFocalLength");
        saveMatrix("pxFocalLength", Vec2(focalLength, focalLength), intrinsic);
    }
};

/// 1.2.1: the principal point is relative to the image center, no more to the top-left corner
class CenterPrincipalPoint : public IntrinsicMigration
{
  public:
    Version target() const override
    {
        return Version(1, 2, 1);
    }

  protected:
    void applyToIntrinsic(bpt::ptree& intrinsic) const override
    {
        Vec2 principalPoint;
        loadMatrix("principalPoint", principalPoint, intrinsic);

        principalPoint(0) -= intrinsic.get<double>("width") / 2.0;
        principalPoint(1) -= intrinsic.get<double>("height") / 2.0;

        intrinsic.erase("principalPoint");
        saveMatrix("principalPoint", principalPoint, intrinsic);
    }
};

/// 1.2.2: focal lengths are in millimeters, and the y focal length is replaced by the ratio fx / fy
class ConvertFocalLengthsToMillimeters : public IntrinsicMigration
{
  public:
    Version target() const override
    {
        return Version(1, 2, 2);
    }

  protected:
    void applyToIntrinsic(bpt::ptree& intrinsic) const override
    {
        Vec2 pxFocalLength;
        loadMatrix("pxFocalLength", pxFocalLength, intrinsic);
        const double pxInitialFocalLength = intrinsic.get<double>("pxInitialFocalLength");
        const bool hasFocalLength = (pxFocalLength(0) != 0.0 && pxFocalLength(1) != 0.0);

        // The focal lengths in pixels were valid without a sensor width: they need one to be expressed in millimeters
        double sensorWidth = intrinsic.get<double>("sensorWidth", 36.0);
        if (sensorWidth <= 0.0)
        {
            sensorWidth = 36.0;
            intrinsic.put("sensorWidth", sensorWidth);
        }

        // In this version, the focal length was relative to the image width,
        // while the initial focal length was relative to the largest image side.
        intrinsic.put("focalLength", pxFocalLength(0) * sensorWidth / getImageWidth(intrinsic));
        intrinsic.put("initialFocalLength", (pxInitialFocalLength > 0.0) ? pxInitialFocalLength * sensorWidth / getMaxImageSize(intrinsic) : -1.0);
        intrinsic.put("pixelRatio", hasFocalLength ? pxFocalLength(0) / pxFocalLength(1) : 1.0);
        intrinsic.put("pixelRatioLocked", true);

        intrinsic.erase("pxFocalLength");
        intrinsic.erase("pxInitialFocalLength");
    }
};

/// 1.2.5: the pixel ratio is fy / fx, no more fx / fy, and the focal length is relative to the largest image side
class InvertPixelRatio : public IntrinsicMigration
{
  public:
    Version target() const override
    {
        return Version(1, 2, 5);
    }

  protected:
    void applyToIntrinsic(bpt::ptree& intrinsic) const override
    {
        const double focalLength = intrinsic.get<double>("focalLength", 1.0);

        intrinsic.put("focalLength", focalLength * getImageWidth(intrinsic) / getMaxImageSize(intrinsic));
        intrinsic.put("pixelRatio", 1.0 / intrinsic.get<double>("pixelRatio", 1.0));
    }
};

/// 1.2.7: the undistortion diagonal is stored, no more deduced from the image size
class AddUndistortionDiagonal : public IntrinsicMigration
{
  public:
    Version target() const override
    {
        return Version(1, 2, 7);
    }

  protected:
    void applyToIntrinsic(bpt::ptree& intrinsic) const override
    {
        intrinsic.put("undistortionDiagonal", 0.5 * std::hypot(intrinsic.get<double>("width"), intrinsic.get<double>("height")));
    }
};

/// 1.2.8: the distortion and undistortion types are separated from the camera type
class SplitIntrinsicType : public IntrinsicMigration
{
  public:
    Version target() const override
    {
        return Version(1, 2, 8);
    }

  protected:
    void applyToIntrinsic(bpt::ptree& intrinsic) const override
    {
        camera::EINTRINSIC intrinsicType;
        camera::EDISTORTION distortionType;
        camera::EUNDISTORTION undistortionType;
        camera::compatibilityStringToEnums(intrinsic.get<std::string>("type"), intrinsicType, distortionType, undistortionType);

        intrinsic.put("type", camera::EINTRINSIC_enumToString(intrinsicType));
        intrinsic.put("distortionType", camera::EDISTORTION_enumToString(distortionType));
        intrinsic.put("undistortionType", camera::EUNDISTORTION_enumToString(undistortionType));
    }
};

/// 1.2.9: the undistortion has a pixel aspect ratio
class AddUndistortionPixelAspectRatio : public IntrinsicMigration
{
  public:
    Version target() const override
    {
        return Version(1, 2, 9);
    }

  protected:
    void applyToIntrinsic(bpt::ptree& intrinsic) const override
    {
        intrinsic.put("pixelAspectRatio", 1.0);
        intrinsic.put("isDesqueezed", false);
    }
};

/// 1.2.10: the offset, the scale and the distortion can be locked separately
class AddParameterLocks : public IntrinsicMigration
{
  public:
    Version target() const override
    {
        return Version(1, 2, 10);
    }

  protected:
    void applyToIntrinsic(bpt::ptree& intrinsic) const override
    {
        intrinsic.put("offsetLocked", false);
        intrinsic.put("scaleLocked", false);
        intrinsic.put("distortionLocked", false);
    }
};

/// 1.2.11: the focal lengths are the ones along y, no more along x
class UseFocalLengthAlongY : public IntrinsicMigration
{
  public:
    Version target() const override
    {
        return Version(1, 2, 11);
    }

  protected:
    void applyToIntrinsic(bpt::ptree& intrinsic) const override
    {
        const double pixelRatio = intrinsic.get<double>("pixelRatio", 1.0);
        const double initialFocalLength = intrinsic.get<double>("initialFocalLength");

        intrinsic.put("focalLength", intrinsic.get<double>("focalLength", 1.0) * pixelRatio);

        // A negative value means that there is no initial focal length
        if (initialFocalLength > 0.0)
        {
            intrinsic.put("initialFocalLength", initialFocalLength * pixelRatio);
        }
    }
};

}  // namespace

const MigrationChain<bpt::ptree>& jsonMigrations()
{
    static const MigrationChain<bpt::ptree> chain = []() {
        MigrationChain<bpt::ptree> steps;
        steps.add<SplitFocalLength>();
        steps.add<CenterPrincipalPoint>();
        steps.add<ConvertFocalLengthsToMillimeters>();
        steps.add<InvertPixelRatio>();
        steps.add<AddUndistortionDiagonal>();
        steps.add<SplitIntrinsicType>();
        steps.add<AddUndistortionPixelAspectRatio>();
        steps.add<AddParameterLocks>();
        steps.add<UseFocalLengthAlongY>();
        return steps;
    }();

    return chain;
}

}  // namespace sfmDataIO
}  // namespace aliceVision
