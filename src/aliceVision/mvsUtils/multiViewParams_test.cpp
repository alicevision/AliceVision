// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/camera/camera.hpp>
#include <aliceVision/image/io.hpp>
#include <aliceVision/mvsUtils/fileIO.hpp>
#include <aliceVision/mvsUtils/mapIO.hpp>
#include <aliceVision/mvsUtils/MultiViewParams.hpp>
#include <aliceVision/numeric/numeric.hpp>
#include <aliceVision/sfmData/SfMData.hpp>
#include <aliceVision/utils/filesIO.hpp>

#include <filesystem>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#define BOOST_TEST_MODULE multiViewParams

#include <boost/test/unit_test.hpp>

using namespace aliceVision;

// These tests pin the camera matrices of the MVS modules against values computed independently with Eigen,
// with a special attention to the element order in the raw buffers and in the image metadata.

namespace {

constexpr unsigned int imageWidth = 1000;
constexpr unsigned int imageHeight = 800;

/// Expected matrices of one view, at a given downscale
struct ExpectedCamera
{
    Mat3 K;
    Mat3 R;
    Vec3 C;

    ExpectedCamera(int viewIndex, double downscale)
    {
        K << 1100.0 / downscale, 0.0, 512.0 / downscale, 0.0, 1050.0 / downscale, 392.0 / downscale, 0.0, 0.0, 1.0;

        // no symmetry, so that a transposition cannot go unnoticed
        R = (Eigen::AngleAxisd(0.1 + 0.2 * viewIndex, Vec3::UnitZ()) * Eigen::AngleAxisd(-0.15, Vec3::UnitY()) *
             Eigen::AngleAxisd(0.25, Vec3::UnitX()))
              .toRotationMatrix();
        C = Vec3(0.5 + viewIndex, -0.25, -10.0);
    }

    Mat34 P() const
    {
        Mat34 p;
        p << K * R, -K * R * C;
        return p;
    }

    Mat3 iCam() const { return R.transpose() * K.inverse(); }
};

sfmData::SfMData makeSfmData()
{
    sfmData::SfMData sfmData;
    sfmData.getIntrinsics().emplace(0,
                                    camera::createIntrinsic(camera::EINTRINSIC::PINHOLE_CAMERA,
                                                            camera::EDISTORTION::DISTORTION_NONE,
                                                            camera::EUNDISTORTION::UNDISTORTION_NONE,
                                                            imageWidth,
                                                            imageHeight,
                                                            1100.0,
                                                            1050.0,
                                                            12.0,
                                                            -8.0));

    for (int i = 0; i < 2; ++i)
    {
        const ExpectedCamera expected(i, 1.0);
        sfmData.getViews().emplace(i, std::make_shared<sfmData::View>("", i, 0, i, imageWidth, imageHeight));
        sfmData.setPose(*sfmData.getViews().at(i), sfmData::CameraPose(geometry::Pose3(expected.R, expected.C)));
    }
    return sfmData;
}

template<class MatrixA, class MatrixB>
void checkClose(const MatrixA& actual, const MatrixB& expected, double tolerance)
{
    BOOST_CHECK_SMALL((actual - expected).cwiseAbs().maxCoeff(), tolerance);
}

/// Directory removed at the end of the test, even on failure
struct TemporaryDirectory
{
    std::filesystem::path path;

    TemporaryDirectory()
      : path(std::filesystem::temp_directory_path() / ("aliceVision_mvsUtils_" + utils::generateUniqueFilename()))
    {
        std::filesystem::create_directories(path);
    }

    ~TemporaryDirectory()
    {
        std::error_code error;
        std::filesystem::remove_all(path, error);
    }
};

}  // namespace

BOOST_AUTO_TEST_CASE(multiViewParams_cameraMatrices)
{
    const sfmData::SfMData sfmData = makeSfmData();

    for (const int downscale : {1, 2})
    {
        const mvsUtils::MultiViewParams mp(sfmData, "", "", "", mvsUtils::EFileType::none, downscale);
        BOOST_REQUIRE_EQUAL(mp.getNbCameras(), 2);

        for (int i = 0; i < mp.getNbCameras(); ++i)
        {
            const ExpectedCamera expected(mp.getViewId(i), downscale);
            checkClose(mp.camArr[i], expected.P(), 1e-8);
            checkClose(mp.KArr[i], expected.K, 1e-8);
            checkClose(mp.iKArr[i], expected.K.inverse(), 1e-10);
            checkClose(mp.RArr[i], expected.R, 1e-10);
            checkClose(mp.iRArr[i], expected.R.transpose(), 1e-10);
            checkClose(mp.CArr[i], expected.C, 1e-9);
            checkClose(mp.iCamArr[i], expected.iCam(), 1e-10);
        }
    }
}

BOOST_AUTO_TEST_CASE(multiViewParams_originalProjectionMatrix)
{
    const sfmData::SfMData sfmData = makeSfmData();
    const mvsUtils::MultiViewParams mp(sfmData, "", "", "", mvsUtils::EFileType::none, 2);

    for (int i = 0; i < mp.getNbCameras(); ++i)
    {
        // 4x4 row-major matrix, at full resolution
        const std::vector<double> p44 = mp.getOriginalP(i);
        BOOST_REQUIRE_EQUAL(p44.size(), 16);

        Mat4 expected = Mat4::Identity();
        expected.topRows<3>() = ExpectedCamera(mp.getViewId(i), 1.0).P();
        for (int row = 0; row < 4; ++row)
        {
            for (int col = 0; col < 4; ++col)
            {
                BOOST_CHECK_SMALL(p44[row * 4 + col] - expected(row, col), 1e-8);
            }
        }
    }
}

BOOST_AUTO_TEST_CASE(multiViewParams_projection)
{
    const sfmData::SfMData sfmData = makeSfmData();
    const mvsUtils::MultiViewParams mp(sfmData);

    for (int i = 0; i < mp.getNbCameras(); ++i)
    {
        const ExpectedCamera expected(mp.getViewId(i), 1.0);
        const Vec2 pix(320.25, 610.75);
        const double depth = 12.5;

        // the depth is the distance to the camera center, not the Z coordinate
        const Vec3 point = mp.backproject(i, pix, depth);
        const Vec3 ray = (expected.R.transpose() * expected.K.inverse() * Vec3(pix.x(), pix.y(), 1.0)).normalized();
        checkClose(point, expected.C + ray * depth, 1e-9);
        BOOST_CHECK_SMALL((point - mp.CArr[i]).norm() - depth, 1e-9);
        BOOST_CHECK(mp.is3DPointInFrontOfCam(&point, i));

        Vec2 reprojected;
        mp.getPixelFor3DPoint(&reprojected, point, i);
        BOOST_CHECK_SMALL(reprojected.x() - pix.x(), 1e-8);
        BOOST_CHECK_SMALL(reprojected.y() - pix.y(), 1e-8);

        Pixel rounded;
        mp.getPixelFor3DPoint(&rounded, point, i);
        BOOST_CHECK_EQUAL(rounded.x, 320);
        BOOST_CHECK_EQUAL(rounded.y, 611);

        // size of one pixel along X: distance from the point to the ray of the next pixel
        const Vec3 nextRay = (expected.R.transpose() * expected.K.inverse() * Vec3(pix.x() + 1.0, pix.y(), 1.0)).normalized();
        const double pixelSize = nextRay.cross(expected.C - point).norm();
        BOOST_CHECK_SMALL(mp.getCamPixelSize(point, i) - pixelSize, 1e-9);

        // behind the camera
        const Vec3 behind = mp.CArr[i] - (point - mp.CArr[i]);
        BOOST_CHECK(!mp.is3DPointInFrontOfCam(&behind, i));
        mp.getPixelFor3DPoint(&reprojected, behind, i);
        BOOST_CHECK_EQUAL(reprojected.x(), -1.0);
        BOOST_CHECK_EQUAL(reprojected.y(), -1.0);
    }
}

BOOST_AUTO_TEST_CASE(multiViewParams_loadMatrixFromText)
{
    std::istringstream stream("1 2 3 4\n5 6 7 8\n9 10 11 12\n");
    Mat34 expected;
    expected << 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12;
    checkClose(mvsUtils::load3x4MatrixFromFile(stream), expected, 1e-12);
}

BOOST_AUTO_TEST_CASE(multiViewParams_mapMetadata)
{
    const TemporaryDirectory directory;
    const sfmData::SfMData sfmData = makeSfmData();
    const mvsUtils::MultiViewParams mp(sfmData, "", directory.path.string());

    const int rc = 1;
    const ExpectedCamera fullSize(mp.getViewId(rc), 1.0);

    // with a scale, the matrices are recomputed from the scaled projection matrix
    for (const int scale : {1, 2})
    {
        const ExpectedCamera expected(mp.getViewId(rc), scale);
        const std::string suffix = "_scale" + std::to_string(scale);
        const image::Image<float> depthMap(imageWidth / scale, imageHeight / scale, true, 1.0f);
        mvsUtils::writeMap(rc, mp, mvsUtils::EFileType::depthMap, depthMap, scale, 1, suffix);

        const std::string path = mvsUtils::getFileNameFromIndex(mp, rc, mvsUtils::EFileType::depthMap, suffix);
        BOOST_REQUIRE(std::filesystem::exists(path));
        const oiio::ParamValueList metadata = image::readImageMetadata(path);

        const auto pIt = metadata.find("AliceVision:P");
        const auto cIt = metadata.find("AliceVision:CArr");
        const auto iCamIt = metadata.find("AliceVision:iCamArr");
        BOOST_REQUIRE(pIt != metadata.end());
        BOOST_REQUIRE(cIt != metadata.end());
        BOOST_REQUIRE(iCamIt != metadata.end());
        BOOST_REQUIRE(pIt->type() == oiio::TypeDesc(oiio::TypeDesc::DOUBLE, oiio::TypeDesc::MATRIX44));
        BOOST_REQUIRE(cIt->type() == oiio::TypeDesc(oiio::TypeDesc::DOUBLE, oiio::TypeDesc::VEC3, oiio::TypeDesc::VECTOR));
        BOOST_REQUIRE(iCamIt->type() == oiio::TypeDesc(oiio::TypeDesc::DOUBLE, oiio::TypeDesc::MATRIX33));

        // matrices are stored row by row
        const Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::RowMajor>> p(static_cast<const double*>(pIt->data()));
        const Eigen::Map<const Vec3> c(static_cast<const double*>(cIt->data()));
        const Eigen::Map<const RMat3> iCam(static_cast<const double*>(iCamIt->data()));
        checkClose(p.topRows<3>(), fullSize.P(), 1e-8);
        checkClose(c, expected.C, 1e-9);
        checkClose(iCam, expected.iCam(), 1e-10);
    }
}
