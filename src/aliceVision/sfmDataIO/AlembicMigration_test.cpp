// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/sfmDataIO/AlembicMigration.hpp>

#include <vector>

#define BOOST_TEST_MODULE sfmDataIO_alembicMigration

#include <boost/test/unit_test.hpp>

using namespace aliceVision;
using namespace aliceVision::sfmDataIO;

namespace {

AlembicIntrinsic createIntrinsic(const std::vector<double>& params)
{
    AlembicIntrinsic intrinsic;
    intrinsic.width = 1000;
    intrinsic.height = 800;
    intrinsic.type = "radial3";
    intrinsic.params = params;
    return intrinsic;
}

std::vector<double> migrateParams(const Version& from, const std::vector<double>& params)
{
    AlembicIntrinsic intrinsic = createIntrinsic(params);
    alembicIntrinsicMigrations().apply(from, intrinsic);
    return intrinsic.params;
}

Mat4 createTransform()
{
    Mat4 transform = Mat4::Identity();
    transform.block<3, 3>(0, 0) = Eigen::AngleAxisd(0.7, Vec3(1.0, 2.0, 3.0).normalized()).toRotationMatrix();
    transform.block<3, 1>(0, 3) = Vec3(4.0, 5.0, 6.0);
    return transform;
}

/// Conversion done by the importer on the current layout
Mat4 readTransform(const Mat4& transform)
{
    const Mat4 M = Vec4(1.0, -1.0, -1.0, 1.0).asDiagonal();
    return (M * transform * M).inverse();
}

}  // namespace

BOOST_AUTO_TEST_CASE(alembicMigration_params)
{
    const std::vector<double> expected = {900.0, 950.0, 10.0, -5.0};

    // Before 1.2.0: a single focal length, and the principal point in absolute pixel coordinates.
    // Additional parameters are kept.
    BOOST_CHECK(migrateParams(Version(1, 1, 0), {900.0, 510.0, 395.0, 0.05}) == std::vector<double>({900.0, 900.0, 10.0, -5.0, 0.05}));

    // 1.2.0: focal x and y, principal point still absolute.
    BOOST_CHECK(migrateParams(Version(1, 2, 0), {900.0, 950.0, 510.0, 395.0}) == expected);

    // Since 1.2.1: offset relative to the image center.
    BOOST_CHECK(migrateParams(Version(1, 2, 1), expected) == expected);

    // Incomplete parameters
    BOOST_CHECK(migrateParams(Version(1, 1, 0), {}).empty());
    BOOST_CHECK(migrateParams(Version(1, 2, 0), {900.0, 950.0}) == std::vector<double>({900.0, 950.0}));
}

BOOST_AUTO_TEST_CASE(alembicMigration_added_fields)
{
    AlembicIntrinsic source = createIntrinsic({900.0, 950.0, 10.0, -5.0});
    source.width = 3000;
    source.height = 4000;
    source.undistortionDiagonal = 12.0;
    source.undistortionPixelAspectRatio = 2.0;
    source.undistortionDesqueezed = true;
    source.distortionLocked = true;

    AlembicIntrinsic from6 = source;
    alembicIntrinsicMigrations().apply(Version(1, 2, 6), from6);
    BOOST_CHECK_CLOSE(from6.undistortionDiagonal, 2500.0, 1e-9);
    BOOST_CHECK_EQUAL(from6.type, "pinhole");
    BOOST_CHECK_EQUAL(from6.distortionType, "radialk3");
    BOOST_CHECK_EQUAL(from6.undistortionType, "none");
    BOOST_CHECK_EQUAL(from6.undistortionPixelAspectRatio, 1.0);
    BOOST_CHECK(!from6.undistortionDesqueezed);
    BOOST_CHECK(!from6.distortionLocked);

    // Values of the file must be kept as soon as its version knows them
    AlembicIntrinsic from7 = source;
    alembicIntrinsicMigrations().apply(Version(1, 2, 7), from7);
    BOOST_CHECK_EQUAL(from7.undistortionDiagonal, 12.0);

    AlembicIntrinsic from9 = source;
    alembicIntrinsicMigrations().apply(Version(1, 2, 9), from9);
    BOOST_CHECK_EQUAL(from9.type, "radial3");
    BOOST_CHECK_EQUAL(from9.undistortionPixelAspectRatio, 2.0);
    BOOST_CHECK(from9.undistortionDesqueezed);
    BOOST_CHECK(!from9.distortionLocked);

    AlembicIntrinsic from10 = source;
    alembicIntrinsicMigrations().apply(Version(1, 2, 10), from10);
    BOOST_CHECK(from10.distortionLocked);
}

BOOST_AUTO_TEST_CASE(alembicMigration_unknown_type)
{
    AlembicIntrinsic intrinsic = createIntrinsic({});
    intrinsic.type = "unknown";
    BOOST_CHECK_THROW(alembicIntrinsicMigrations().apply(Version(1, 2, 7), intrinsic), std::out_of_range);
}

BOOST_AUTO_TEST_CASE(alembicMigration_transforms)
{
    const Mat4 source = createTransform();
    const Mat4 M = Vec4(1.0, -1.0, -1.0, 1.0).asDiagonal();

    // Before 1.2.3, only the camera axes were in computer graphics convention
    Mat4 camera = source;
    alembicCameraTransformMigrations().apply(Version(1, 2, 2), camera);
    BOOST_CHECK_SMALL((readTransform(camera) - (source * M).inverse()).norm(), 1e-12);

    // Before 1.2.3, the rigs were in computer vision convention
    Mat4 rig = source;
    alembicRigTransformMigrations().apply(Version(1, 2, 2), rig);
    BOOST_CHECK_SMALL((readTransform(rig) - source.inverse()).norm(), 1e-12);

    camera = source;
    alembicCameraTransformMigrations().apply(Version(1, 2, 3), camera);
    BOOST_CHECK(camera == source);

    rig = source;
    alembicRigTransformMigrations().apply(Version(1, 2, 3), rig);
    BOOST_CHECK(rig == source);
}

BOOST_AUTO_TEST_CASE(alembicMigration_point)
{
    Vec3 point(1.0, 2.0, -3.0);

    alembicPointMigrations().apply(Version(1, 2, 3), point);
    BOOST_CHECK(point == Vec3(1.0, 2.0, -3.0));

    alembicPointMigrations().apply(Version(1, 2, 2), point);
    BOOST_CHECK(point == Vec3(1.0, -2.0, 3.0));
}
