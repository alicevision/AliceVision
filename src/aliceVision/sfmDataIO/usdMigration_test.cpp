// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/camera/camera.hpp>
#include <aliceVision/camera/IntrinsicScaleOffset.hpp>
#include <aliceVision/camera/Pinhole.hpp>
#include <aliceVision/sfmData/SfMData.hpp>
#include <aliceVision/sfmDataIO/sceneSample.hpp>
#include <aliceVision/sfmDataIO/usdIO.hpp>
#include <aliceVision/sfmDataIO/usdMigration.hpp>

#include <pxr/base/gf/vec2d.h>
#include <pxr/base/gf/vec3i.h>
#include <pxr/usd/sdf/types.h>
#include <pxr/usd/usd/attribute.h>
#include <pxr/usd/usd/prim.h>
#include <pxr/usd/usd/stage.h>

#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#define BOOST_TEST_MODULE sfmDataIO_usdMigration

#include <boost/test/unit_test.hpp>

using namespace aliceVision;
using namespace aliceVision::sfmDataIO;

PXR_NAMESPACE_USING_DIRECTIVE

namespace {

const TfToken versionName("av:version");
const SdfPath sfmPath("/SfM");

void saveScene(const std::string& filename)
{
    sfmData::SfMData sfmData;
    generateSampleScene(sfmData);
    BOOST_REQUIRE(saveUSD(sfmData, filename, filename, ALL));
}

void setFileVersion(const std::string& filename, const GfVec3i& version)
{
    const UsdStageRefPtr stage = UsdStage::Open(filename);
    BOOST_REQUIRE(stage);
    BOOST_REQUIRE(stage->GetPrimAtPath(sfmPath).GetAttribute(versionName).Set(version));
    stage->GetRootLayer()->Save();
}

std::string readFile(const std::string& filename)
{
    std::ifstream file(filename);
    return std::string(std::istreambuf_iterator<char>(file), {});
}

const SdfPath intrinsicPath("/SfM/Intrinsics/intrinsic_000000");

std::shared_ptr<camera::IntrinsicScaleOffset> createIntrinsic(unsigned int width, unsigned int height, const Vec2& scale, const Vec2& initialScale)
{
    const auto intrinsic = camera::createPinhole(
      camera::DISTORTION_NONE, camera::UNDISTORTION_NONE, width, height, scale.x(), scale.y(), 12.5, -7.25);
    intrinsic->setSensorWidth(23.5);
    intrinsic->setSensorHeight(15.6);
    intrinsic->setInitialScale(initialScale);
    return intrinsic;
}

void saveIntrinsic(const std::string& filename, const std::shared_ptr<camera::IntrinsicScaleOffset>& intrinsic)
{
    sfmData::SfMData sfmData;
    sfmData.getIntrinsics().emplace(0, intrinsic);
    BOOST_REQUIRE(saveUSD(sfmData, filename, filename, ALL));
}

std::shared_ptr<camera::IntrinsicScaleOffset> loadIntrinsic(const std::string& filename)
{
    sfmData::SfMData sfmData;
    BOOST_REQUIRE(loadUSD(sfmData, filename, ALL));
    BOOST_REQUIRE_EQUAL(sfmData.getIntrinsics().size(), 1);
    const auto intrinsic = camera::IntrinsicScaleOffset::cast(sfmData.getIntrinsics().at(0));
    BOOST_REQUIRE(intrinsic);
    return intrinsic;
}

double getDouble(const UsdPrim& prim, const char* name)
{
    double value = 0.0;
    BOOST_REQUIRE(prim.GetAttribute(TfToken(name)).Get(&value));
    return value;
}

/// Rewrite the intrinsic of a file with the layout of the version 1.2.14
void convertTo_1_2_14(const std::string& filename, const Vec2& scale, const Vec2& initialScale, double sensorWidth)
{
    {
        const UsdStageRefPtr stage = UsdStage::Open(filename);
        BOOST_REQUIRE(stage);
        UsdPrim prim = stage->GetPrimAtPath(intrinsicPath);
        BOOST_REQUIRE(prim);
        for (const char* name : {"av:focalLength", "av:initialFocalLength", "av:pixelRatio"})
        {
            BOOST_REQUIRE(prim.RemoveProperty(TfToken(name)));
        }
        prim.CreateAttribute(TfToken("av:focalLengthPix"), SdfValueTypeNames->Double2).Set(GfVec2d(scale.x(), scale.y()));
        prim.CreateAttribute(TfToken("av:initialScale"), SdfValueTypeNames->Double2).Set(GfVec2d(initialScale.x(), initialScale.y()));
        prim.GetAttribute(TfToken("av:sensorWidth")).Set(sensorWidth);
        stage->GetRootLayer()->Save();
    }
    setFileVersion(filename, GfVec3i(1, 2, 14));
}

struct FocalLengthCase
{
    unsigned int width;
    unsigned int height;
    Vec2 scale;
    Vec2 initialScale;
};

/// Landscape and portrait, square and anamorphic pixels, with and without initial focal length
const std::vector<FocalLengthCase> focalLengthCases = {
  {4000, 3000, Vec2(3200.5, 3200.5), Vec2(-1.0, -1.0)},
  {3000, 4000, Vec2(3200.5, 3200.5), Vec2(3100.0, 3100.0)},
  {4096, 2160, Vec2(1500.0, 3000.0), Vec2(1400.0, 2800.0)},
  {2160, 4096, Vec2(3000.0, 1500.0), Vec2(2800.0, 1400.0)},
};

class RenameFeaturesFolder : public IMigration<UsdStageRefPtr>
{
  public:
    Version target() const override
    {
        return Version(1, 2, 14);
    }

    void apply(UsdStageRefPtr& stage) const override
    {
        stage->GetPrimAtPath(sfmPath).GetAttribute(TfToken("av:featuresFolders")).Set(VtArray<std::string>{"migrated"});
    }
};

}  // namespace

BOOST_AUTO_TEST_CASE(loadUSD_current_version)
{
    const std::string filename = "usdMigration_current.usda";
    saveScene(filename);

    sfmData::SfMData expected;
    generateSampleScene(expected);

    sfmData::SfMData sfmData;
    BOOST_REQUIRE(loadUSD(sfmData, filename, ALL));
    BOOST_CHECK_EQUAL(sfmData.getViews().size(), expected.getViews().size());
    BOOST_CHECK_EQUAL(sfmData.getLandmarks().size(), expected.getLandmarks().size());
}

BOOST_AUTO_TEST_CASE(loadUSD_rejects_newer_version)
{
    const std::string filename = "usdMigration_newer.usda";
    saveScene(filename);
    setFileVersion(filename,
                   GfVec3i(ALICEVISION_SFMDATAIO_VERSION_MAJOR, ALICEVISION_SFMDATAIO_VERSION_MINOR, ALICEVISION_SFMDATAIO_VERSION_REVISION + 1));

    // The output must not be modified on failure
    sfmData::SfMData sfmData;
    sfmData.getLandmarks().emplace(42, sfmData::Landmark());
    BOOST_CHECK(!loadUSD(sfmData, filename, ALL));
    BOOST_CHECK_EQUAL(sfmData.getLandmarks().size(), 1);
    BOOST_CHECK(sfmData.getViews().empty());
}

BOOST_AUTO_TEST_CASE(loadUSD_rejects_missing_version)
{
    const std::string filename = "usdMigration_noVersion.usda";
    saveScene(filename);
    {
        const UsdStageRefPtr stage = UsdStage::Open(filename);
        BOOST_REQUIRE(stage->GetPrimAtPath(sfmPath).RemoveProperty(versionName));
        stage->GetRootLayer()->Save();
    }

    // The output must not be modified on failure
    sfmData::SfMData sfmData;
    sfmData.getLandmarks().emplace(42, sfmData::Landmark());
    BOOST_CHECK(!loadUSD(sfmData, filename, ALL));
    BOOST_CHECK_EQUAL(sfmData.getLandmarks().size(), 1);
    BOOST_CHECK(sfmData.getViews().empty());
}

BOOST_AUTO_TEST_CASE(migrateUsdStage_does_not_modify_the_file)
{
    const std::string filename = "usdMigration_session.usda";
    saveScene(filename);
    const std::string content = readFile(filename);

    MigrationChain<UsdStageRefPtr> chain;
    chain.add<RenameFeaturesFolder>();
    const TfToken foldersName("av:featuresFolders");

    UsdStageRefPtr stage = UsdStage::Open(filename);
    BOOST_REQUIRE(stage);

    migrateUsdStage(chain, Version(1, 2, 14), stage);
    VtArray<std::string> folders;
    BOOST_REQUIRE(stage->GetPrimAtPath(sfmPath).GetAttribute(foldersName).Get(&folders));
    BOOST_CHECK(folders.empty());

    migrateUsdStage(chain, Version(1, 2, 13), stage);
    BOOST_REQUIRE(stage->GetPrimAtPath(sfmPath).GetAttribute(foldersName).Get(&folders));
    BOOST_REQUIRE_EQUAL(folders.size(), 1);
    BOOST_CHECK_EQUAL(folders[0], "migrated");

    // The edits are in the session layer only, and the edit target is restored
    BOOST_CHECK(!stage->GetRootLayer()->IsDirty());
    BOOST_CHECK(stage->GetEditTarget().GetLayer() == stage->GetRootLayer());
    BOOST_CHECK(stage->GetRootLayer()->Save());
    BOOST_CHECK(readFile(filename) == content);
}

BOOST_AUTO_TEST_CASE(saveUSD_focal_length_in_millimeters)
{
    const std::string filename = "usdMigration_millimeters.usda";
    saveIntrinsic(filename, createIntrinsic(4000, 2000, Vec2(1000.0, 2000.0), Vec2(500.0, 1000.0)));

    const UsdStageRefPtr stage = UsdStage::Open(filename);
    BOOST_REQUIRE(stage);
    const UsdPrim prim = stage->GetPrimAtPath(intrinsicPath);
    BOOST_REQUIRE(prim);
    BOOST_CHECK_CLOSE(getDouble(prim, "av:focalLength"), 11.75, 1e-9);
    BOOST_CHECK_CLOSE(getDouble(prim, "av:initialFocalLength"), 5.875, 1e-9);
    BOOST_CHECK_CLOSE(getDouble(prim, "av:pixelRatio"), 2.0, 1e-9);
}

BOOST_AUTO_TEST_CASE(saveUSD_keeps_focal_length_in_pixels_for_older_versions)
{
    const std::string filename = "usdMigration_deprecated.usda";
    const auto expected = createIntrinsic(4000, 2000, Vec2(1000.0, 2000.0), Vec2(500.0, 1000.0));
    saveIntrinsic(filename, expected);

    {
        const UsdStageRefPtr stage = UsdStage::Open(filename);
        BOOST_REQUIRE(stage);
        const UsdPrim prim = stage->GetPrimAtPath(intrinsicPath);
        BOOST_REQUIRE(prim);

        const UsdAttribute focalLengthPix = prim.GetAttribute(TfToken("av:focalLengthPix"));
        const UsdAttribute initialScale = prim.GetAttribute(TfToken("av:initialScale"));
        GfVec2d value;
        BOOST_REQUIRE(focalLengthPix.Get(&value));
        BOOST_CHECK_EQUAL(value, GfVec2d(1000.0, 2000.0));
        BOOST_REQUIRE(initialScale.Get(&value));
        BOOST_CHECK_EQUAL(value, GfVec2d(500.0, 1000.0));

        // The current reader must ignore them
        focalLengthPix.Set(GfVec2d(1.0, 1.0));
        initialScale.Set(GfVec2d(1.0, 1.0));
        stage->GetRootLayer()->Save();
    }

    BOOST_CHECK(*loadIntrinsic(filename) == *expected);
}

BOOST_AUTO_TEST_CASE(focal_length_round_trip)
{
    const std::string filename = "usdMigration_roundTrip.usda";
    for (const FocalLengthCase& c : focalLengthCases)
    {
        const auto expected = createIntrinsic(c.width, c.height, c.scale, c.initialScale);
        saveIntrinsic(filename, expected);
        BOOST_CHECK(*loadIntrinsic(filename) == *expected);
    }
}

BOOST_AUTO_TEST_CASE(usdMigration_from_1_2_14)
{
    const std::string filename = "usdMigration_1_2_14.usda";
    for (const FocalLengthCase& c : focalLengthCases)
    {
        const auto expected = createIntrinsic(c.width, c.height, c.scale, c.initialScale);
        saveIntrinsic(filename, expected);
        convertTo_1_2_14(filename, c.scale, c.initialScale, expected->sensorWidth());
        BOOST_CHECK(*loadIntrinsic(filename) == *expected);
    }
}

BOOST_AUTO_TEST_CASE(usdMigration_from_1_2_14_without_sensor_width)
{
    const std::string filename = "usdMigration_noSensor.usda";
    const Vec2 scale(1500.0, 3000.0);
    const Vec2 initialScale(1400.0, 2800.0);
    saveIntrinsic(filename, createIntrinsic(4096, 2160, scale, initialScale));
    convertTo_1_2_14(filename, scale, initialScale, 0.0);

    const auto loaded = loadIntrinsic(filename);
    BOOST_CHECK(loaded->getScale().isApprox(scale));
    BOOST_CHECK(loaded->getInitialScale().isApprox(initialScale));
    BOOST_CHECK_EQUAL(loaded->sensorWidth(), 36.0);
}
