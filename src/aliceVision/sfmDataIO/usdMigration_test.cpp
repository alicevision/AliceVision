// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/sfmData/SfMData.hpp>
#include <aliceVision/sfmDataIO/sceneSample.hpp>
#include <aliceVision/sfmDataIO/usdIO.hpp>
#include <aliceVision/sfmDataIO/usdMigration.hpp>

#include <pxr/base/gf/vec3i.h>
#include <pxr/usd/usd/attribute.h>
#include <pxr/usd/usd/prim.h>
#include <pxr/usd/usd/stage.h>

#include <fstream>
#include <iterator>
#include <string>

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
