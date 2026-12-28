// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "usdMigration.hpp"

#include <pxr/base/gf/vec2d.h>
#include <pxr/usd/sdf/types.h>
#include <pxr/usd/usd/attribute.h>
#include <pxr/usd/usd/editContext.h>
#include <pxr/usd/usd/prim.h>

#include <algorithm>
#include <cstdint>

namespace aliceVision {
namespace sfmDataIO {

PXR_NAMESPACE_USING_DIRECTIVE

namespace {

template<class T>
T getAttribute(const UsdPrim& prim, const char* name, const T& defaultValue)
{
    T value = defaultValue;
    const UsdAttribute attribute = prim.GetAttribute(TfToken(name));
    if (attribute)
    {
        attribute.Get(&value);
    }

    return value;
}

void setAttribute(const UsdPrim& prim, const char* name, double value)
{
    prim.CreateAttribute(TfToken(name), SdfValueTypeNames->Double).Set(value);
}

/// 1.2.15: focal lengths are in millimeters, and the x focal length is replaced by the ratio fy / fx
class ConvertFocalLengthsToMillimeters : public IMigration<UsdStageRefPtr>
{
  public:
    Version target() const override
    {
        return Version(1, 2, 15);
    }

    void apply(UsdStageRefPtr& stage) const override
    {
        const UsdPrim intrinsics = stage->GetPrimAtPath(SdfPath("/SfM/Intrinsics"));
        if (!intrinsics)
        {
            return;
        }

        for (const UsdPrim& intrinsic : intrinsics.GetChildren())
        {
            // Some models have no focal length
            if (intrinsic.HasAttribute(TfToken("av:focalLengthPix")))
            {
                applyToIntrinsic(intrinsic);
            }
        }
    }

  private:
    void applyToIntrinsic(const UsdPrim& intrinsic) const
    {
        const GfVec2d focalLengthPix = getAttribute(intrinsic, "av:focalLengthPix", GfVec2d(1.0, 1.0));
        const GfVec2d initialScale = getAttribute(intrinsic, "av:initialScale", GfVec2d(-1.0, -1.0));

        // The focal lengths in pixels were valid without a sensor width: they need one to be expressed in millimeters
        double sensorWidth = getAttribute(intrinsic, "av:sensorWidth", 0.0);
        if (sensorWidth <= 0.0)
        {
            sensorWidth = 36.0;
            setAttribute(intrinsic, "av:sensorWidth", sensorWidth);
        }

        const std::uint32_t width = getAttribute<std::uint32_t>(intrinsic, "av:imageWidth", 0);
        const std::uint32_t height = getAttribute<std::uint32_t>(intrinsic, "av:imageHeight", 0);
        const double pixelsToMillimeters = sensorWidth / static_cast<double>(std::max({width, height, 1u}));
        const double pixelRatio = (focalLengthPix[0] != 0.0) ? focalLengthPix[1] / focalLengthPix[0] : 1.0;

        setAttribute(intrinsic, "av:pixelRatio", pixelRatio);
        setAttribute(intrinsic, "av:focalLength", focalLengthPix[1] * pixelsToMillimeters);
        setAttribute(intrinsic, "av:initialFocalLength", (initialScale[0] < 0.0) ? -1.0 : initialScale[0] * pixelRatio * pixelsToMillimeters);
    }
};

}  // namespace

const MigrationChain<UsdStageRefPtr>& usdMigrations()
{
    // The first version written in USD is 1.2.14
    static const MigrationChain<UsdStageRefPtr> chain = []() {
        MigrationChain<UsdStageRefPtr> migrations;
        migrations.add<ConvertFocalLengthsToMillimeters>();
        return migrations;
    }();

    return chain;
}

void migrateUsdStage(const MigrationChain<UsdStageRefPtr>& chain, const Version& from, UsdStageRefPtr& stage)
{
    const UsdEditContext context(stage, stage->GetSessionLayer());
    chain.apply(from, stage);
}

}  // namespace sfmDataIO
}  // namespace aliceVision
