// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/camera/IntrinsicScaleOffset.hpp>
#include <aliceVision/sfmData/SfMData.hpp>
#include <aliceVision/sfmDataIO/jsonIO.hpp>
#include <aliceVision/sfmDataIO/jsonMigration.hpp>

#include <boost/property_tree/json_parser.hpp>

#include <memory>
#include <string>
#include <utility>

#define BOOST_TEST_MODULE sfmDataIO_jsonMigration

#include <boost/test/unit_test.hpp>

using namespace aliceVision;
using namespace aliceVision::sfmDataIO;

namespace {

constexpr double tolerance = 1e-9;

/// Append a letter to a string, for the version 1.2.revision
template<int revision, char letter>
class Append : public IMigration<std::string>
{
  public:
    Version target() const override
    {
        return Version(1, 2, revision);
    }

    void apply(std::string& record) const override
    {
        record += letter;
    }
};

/// Tree of a file with a single intrinsic
bpt::ptree createFile(const bpt::ptree& intrinsic)
{
    bpt::ptree intrinsics;
    intrinsics.push_back(std::make_pair("", intrinsic));

    bpt::ptree file;
    file.add_child("intrinsics", intrinsics);
    return file;
}

bpt::ptree migrate(const Version& from, const bpt::ptree& intrinsic)
{
    bpt::ptree file = createFile(intrinsic);
    jsonMigrations().apply(from, file);
    return file.get_child("intrinsics").front().second;
}

/// Fields shared by all the versions
bpt::ptree createIntrinsic(int width, int height, const Vec2& principalPoint)
{
    bpt::ptree intrinsic;
    intrinsic.put("intrinsicId", 0);
    intrinsic.put("width", width);
    intrinsic.put("height", height);
    intrinsic.put("sensorWidth", 36.0);
    intrinsic.put("sensorHeight", 24.0);
    intrinsic.put("serialNumber", "");
    intrinsic.put("type", "radial3");
    saveMatrix("principalPoint", principalPoint, intrinsic);
    saveMatrix("distortionParams", Vec3(0.1, 0.2, 0.3), intrinsic);
    return intrinsic;
}

/// Layout of 1.2.0 and 1.2.1
bpt::ptree createPixelIntrinsic(int width, int height, const Vec2& focalLength, double initialFocalLength, const Vec2& principalPoint)
{
    bpt::ptree intrinsic = createIntrinsic(width, height, principalPoint);
    saveMatrix("pxFocalLength", focalLength, intrinsic);
    intrinsic.put("pxInitialFocalLength", initialFocalLength);
    return intrinsic;
}

/// Layout from 1.2.2 to 1.2.10
bpt::ptree createMillimeterIntrinsic(int width, int height, double focalLength, double pixelRatio, double initialFocalLength)
{
    bpt::ptree intrinsic = createIntrinsic(width, height, Vec2(10.0, -20.0));
    intrinsic.put("focalLength", focalLength);
    intrinsic.put("pixelRatio", pixelRatio);
    intrinsic.put("pixelRatioLocked", false);
    intrinsic.put("initialFocalLength", initialFocalLength);
    return intrinsic;
}

std::shared_ptr<camera::IntrinsicScaleOffset> load(const Version& from, const bpt::ptree& intrinsicTree)
{
    bpt::ptree migrated = migrate(from, intrinsicTree);

    IndexT intrinsicId;
    std::shared_ptr<camera::IntrinsicBase> intrinsic;
    loadIntrinsic(intrinsicId, intrinsic, migrated);

    auto scaleOffset = std::dynamic_pointer_cast<camera::IntrinsicScaleOffset>(intrinsic);
    BOOST_REQUIRE(scaleOffset);
    return scaleOffset;
}

void checkVec2(const Vec2& value, const Vec2& expected)
{
    BOOST_CHECK_SMALL((value - expected).norm(), tolerance);
}

}  // namespace

BOOST_AUTO_TEST_CASE(MigrationChain_runs_only_newer_steps_in_order)
{
    MigrationChain<std::string> chain;
    chain.add<Append<3, 'a'>>().add<Append<5, 'b'>>();

    const auto run = [&chain](const Version& from) {
        std::string record;
        chain.apply(from, record);
        return record;
    };

    BOOST_CHECK_EQUAL(run(Version(1, 1, 0)), "ab");
    BOOST_CHECK_EQUAL(run(Version(1, 2, 2)), "ab");
    BOOST_CHECK_EQUAL(run(Version(1, 2, 3)), "b");
    BOOST_CHECK_EQUAL(run(Version(1, 2, 4)), "b");
    BOOST_CHECK_EQUAL(run(Version(1, 2, 5)), "");
    BOOST_CHECK_EQUAL(run(currentFormatVersion()), "");
}

BOOST_AUTO_TEST_CASE(MigrationChain_rejects_invalid_steps)
{
    constexpr int current = ALICEVISION_SFMDATAIO_VERSION_REVISION;

    MigrationChain<std::string> chain;
    BOOST_CHECK_NO_THROW((chain.add<Append<5, 'a'>>()));
    BOOST_CHECK_THROW((chain.add<Append<3, 'b'>>()), std::logic_error);
    BOOST_CHECK_THROW((chain.add<Append<5, 'b'>>()), std::logic_error);
    BOOST_CHECK_THROW((chain.add<Append<current + 1, 'b'>>()), std::logic_error);
    BOOST_CHECK_NO_THROW((chain.add<Append<current, 'c'>>()));

    // The rejected migrations are not part of the chain
    std::string record;
    chain.apply(Version(1, 1, 0), record);
    BOOST_CHECK_EQUAL(record, "ac");
}

BOOST_AUTO_TEST_CASE(jsonMigration_from_1_1_0)
{
    bpt::ptree intrinsic = createIntrinsic(4000, 2000, Vec2(2010.0, 980.0));
    intrinsic.put("pxFocalLength", 1500.0);
    intrinsic.put("pxInitialFocalLength", 1200.0);

    const auto loaded = load(Version(1, 1, 0), intrinsic);
    checkVec2(loaded->getScale(), Vec2(1500.0, 1500.0));
    checkVec2(loaded->getOffset(), Vec2(10.0, -20.0));
    checkVec2(loaded->getInitialScale(), Vec2(1200.0, 1200.0));
    BOOST_CHECK(loaded->isRatioLocked());
    BOOST_CHECK(!loaded->isOffsetLocked());
    BOOST_CHECK(!loaded->isScaleLocked());
}

BOOST_AUTO_TEST_CASE(jsonMigration_from_1_2_0)
{
    const auto loaded = load(Version(1, 2, 0), createPixelIntrinsic(4000, 2000, Vec2(1000.0, 2000.0), 1500.0, Vec2(2010.0, 980.0)));
    checkVec2(loaded->getScale(), Vec2(1000.0, 2000.0));
    checkVec2(loaded->getOffset(), Vec2(10.0, -20.0));
    checkVec2(loaded->getInitialScale(), Vec2(1500.0, 3000.0));
}

BOOST_AUTO_TEST_CASE(jsonMigration_from_1_2_1)
{
    // both orientations: the focal lengths in millimeters are not relative to the same image side in all the versions
    for (const auto& [width, height] : {std::pair<int, int>{4000, 2000}, {2000, 3000}})
    {
        const auto loaded = load(Version(1, 2, 1), createPixelIntrinsic(width, height, Vec2(1000.0, 2000.0), 1500.0, Vec2(10.0, -20.0)));
        checkVec2(loaded->getScale(), Vec2(1000.0, 2000.0));
        checkVec2(loaded->getOffset(), Vec2(10.0, -20.0));
        checkVec2(loaded->getInitialScale(), Vec2(1500.0, 3000.0));
    }
}

BOOST_AUTO_TEST_CASE(jsonMigration_from_1_2_1_without_initial_focal_length)
{
    for (const double initialFocalLength : {-1.0, 0.0})
    {
        const auto loaded = load(Version(1, 2, 1), createPixelIntrinsic(4000, 2000, Vec2(1000.0, 2000.0), initialFocalLength, Vec2(0.0, 0.0)));
        checkVec2(loaded->getInitialScale(), Vec2(-1.0, -1.0));
    }
}

BOOST_AUTO_TEST_CASE(jsonMigration_from_1_2_1_without_sensor_width)
{
    for (const double sensorWidth : {0.0, -1.0})
    {
        bpt::ptree intrinsic = createPixelIntrinsic(4000, 2000, Vec2(1000.0, 2000.0), 1500.0, Vec2(0.0, 0.0));
        intrinsic.put("sensorWidth", sensorWidth);

        const auto loaded = load(Version(1, 2, 1), intrinsic);
        BOOST_CHECK_EQUAL(loaded->sensorWidth(), 36.0);
        checkVec2(loaded->getScale(), Vec2(1000.0, 2000.0));
        checkVec2(loaded->getInitialScale(), Vec2(1500.0, 3000.0));
    }
}

BOOST_AUTO_TEST_CASE(jsonMigration_from_1_2_1_with_null_focal_length)
{
    const auto loaded = load(Version(1, 2, 1), createPixelIntrinsic(4000, 2000, Vec2(0.0, 0.0), -1.0, Vec2(0.0, 0.0)));
    checkVec2(loaded->getScale(), Vec2(0.0, 0.0));
}

BOOST_AUTO_TEST_CASE(jsonMigration_without_image_size)
{
    // The focal length cannot be expressed in millimeters without an image size, but the file must still be readable
    BOOST_CHECK_NO_THROW(load(Version(1, 2, 1), createPixelIntrinsic(0, 0, Vec2(1000.0, 2000.0), 1500.0, Vec2(0.0, 0.0))));
    BOOST_CHECK_NO_THROW(load(Version(1, 2, 4), createMillimeterIntrinsic(0, 0, 9.0, 0.5, 13.5)));

    // One known side is enough
    const auto loaded = load(Version(1, 2, 1), createPixelIntrinsic(0, 2000, Vec2(1000.0, 2000.0), 1500.0, Vec2(0.0, 0.0)));
    checkVec2(loaded->getScale(), Vec2(1000.0, 2000.0));
    checkVec2(loaded->getInitialScale(), Vec2(1500.0, 3000.0));
}

BOOST_AUTO_TEST_CASE(jsonMigration_from_1_2_4)
{
    // fx = 1000, fy = 2000: the ratio is fx / fy, and the initial focal length is the one along x.
    // It used to be scaled by the wrong ratio.
    {
        const auto loaded = load(Version(1, 2, 4), createMillimeterIntrinsic(4000, 2000, 9.0, 0.5, 13.5));
        checkVec2(loaded->getScale(), Vec2(1000.0, 2000.0));
        checkVec2(loaded->getInitialScale(), Vec2(1500.0, 3000.0));
        BOOST_CHECK(!loaded->isRatioLocked());
    }

    // Portrait: the focal length is relative to the width (2000), the initial one to the largest side (3000)
    {
        const auto loaded = load(Version(1, 2, 4), createMillimeterIntrinsic(2000, 3000, 18.0, 0.5, 18.0));
        checkVec2(loaded->getScale(), Vec2(1000.0, 2000.0));
        checkVec2(loaded->getInitialScale(), Vec2(1500.0, 3000.0));
    }
}

BOOST_AUTO_TEST_CASE(jsonMigration_from_1_2_5)
{
    // the ratio is fy / fx, and all the focal lengths are relative to the largest side
    const auto loaded = load(Version(1, 2, 5), createMillimeterIntrinsic(2000, 3000, 12.0, 2.0, 18.0));
    checkVec2(loaded->getScale(), Vec2(1000.0, 2000.0));
    checkVec2(loaded->getInitialScale(), Vec2(1500.0, 3000.0));

    const auto withoutInitial = load(Version(1, 2, 5), createMillimeterIntrinsic(2000, 3000, 12.0, 2.0, -1.0));
    checkVec2(withoutInitial->getInitialScale(), Vec2(-1.0, -1.0));
}

BOOST_AUTO_TEST_CASE(jsonMigration_added_fields)
{
    const bpt::ptree old = createMillimeterIntrinsic(3000, 4000, 12.0, 1.0, -1.0);

    const bpt::ptree from6 = migrate(Version(1, 2, 6), old);
    BOOST_CHECK_CLOSE(from6.get<double>("undistortionDiagonal"), 2500.0, tolerance);
    BOOST_CHECK_EQUAL(from6.get<std::string>("type"), "pinhole");
    BOOST_CHECK_EQUAL(from6.get<std::string>("distortionType"), "radialk3");
    BOOST_CHECK_EQUAL(from6.get<std::string>("undistortionType"), "none");
    BOOST_CHECK_EQUAL(from6.get<double>("pixelAspectRatio"), 1.0);
    BOOST_CHECK(!from6.get<bool>("isDesqueezed"));
    BOOST_CHECK(!from6.get<bool>("offsetLocked"));
    BOOST_CHECK(!from6.get<bool>("scaleLocked"));
    BOOST_CHECK(!from6.get<bool>("distortionLocked"));

    // Values of the file must be kept as soon as its version knows them
    bpt::ptree recent = old;
    recent.put("undistortionDiagonal", 12.0);
    recent.put("type", "pinhole");
    recent.put("distortionType", "brown");
    recent.put("undistortionType", "none");
    recent.put("pixelAspectRatio", 2.0);
    recent.put("isDesqueezed", true);
    recent.put("offsetLocked", true);

    const bpt::ptree from10 = migrate(Version(1, 2, 10), recent);
    BOOST_CHECK_EQUAL(from10.get<double>("undistortionDiagonal"), 12.0);
    BOOST_CHECK_EQUAL(from10.get<std::string>("distortionType"), "brown");
    BOOST_CHECK_EQUAL(from10.get<double>("pixelAspectRatio"), 2.0);
    BOOST_CHECK(from10.get<bool>("isDesqueezed"));
    BOOST_CHECK(from10.get<bool>("offsetLocked"));
}

BOOST_AUTO_TEST_CASE(jsonMigration_current_version_is_unchanged)
{
    const bpt::ptree file = createFile(createMillimeterIntrinsic(4000, 2000, 18.0, 2.0, 27.0));

    bpt::ptree migrated = file;
    jsonMigrations().apply(currentFormatVersion(), migrated);
    BOOST_CHECK(migrated == file);
}

BOOST_AUTO_TEST_CASE(jsonMigration_without_intrinsics)
{
    bpt::ptree file;
    BOOST_CHECK_NO_THROW(jsonMigrations().apply(Version(1, 1, 0), file));
}

BOOST_AUTO_TEST_CASE(loadJSON_ignores_unrequested_intrinsics)
{
    bpt::ptree intrinsic = createPixelIntrinsic(4000, 2000, Vec2(1000.0, 1000.0), -1.0, Vec2(0.0, 0.0));
    intrinsic.put("type", "unknown");

    bpt::ptree file = createFile(intrinsic);
    saveMatrix("version", Vec3i(1, 2, 1), file);

    const std::string filename = "jsonMigration_unknownIntrinsic.json";
    bpt::write_json(filename, file);

    sfmData::SfMData views;
    BOOST_CHECK(loadJSON(views, filename, VIEWS));
    BOOST_CHECK(views.getIntrinsics().empty());

    sfmData::SfMData intrinsics;
    BOOST_CHECK_THROW(loadJSON(intrinsics, filename, INTRINSICS), std::out_of_range);
}

BOOST_AUTO_TEST_CASE(loadJSON_rejects_newer_version)
{
    bpt::ptree file;
    saveMatrix("version", Vec3i(ALICEVISION_SFMDATAIO_VERSION_MAJOR, ALICEVISION_SFMDATAIO_VERSION_MINOR, ALICEVISION_SFMDATAIO_VERSION_REVISION + 1), file);

    const std::string filename = "jsonMigration_newer.json";
    bpt::write_json(filename, file);

    sfmData::SfMData sfmData;
    BOOST_CHECK(!loadJSON(sfmData, filename, ALL));
}
