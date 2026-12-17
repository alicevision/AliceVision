// This file is part of the AliceVision project.
// Copyright (c) 2021 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/sfm/utils/alignment.hpp>
#include <aliceVision/system/Logger.hpp>
#include <aliceVision/multiview/NViewDataSet.hpp>
#include <aliceVision/feature/regionsFactory.hpp>
#include <aliceVision/feature/RegionsPerView.hpp>
#include <aliceVision/config.hpp>

#include <cmath>
#include <cstdio>
#include <iostream>
#include <map>
#include <sstream>
#include <vector>

#define BOOST_TEST_MODULE alignment

#include <boost/test/unit_test.hpp>
#include <boost/test/tools/floating_point_comparison.hpp>
#include <aliceVision/unitTest.hpp>

using namespace aliceVision;
using namespace aliceVision::camera;
using namespace aliceVision::geometry;
using namespace aliceVision::sfm;
using namespace aliceVision::sfmData;

SfMData getInputScene(const NViewDataSet& d, const NViewDatasetConfigurator& config, EINTRINSIC eintrinsic, EDISTORTION edistortion);

BOOST_AUTO_TEST_CASE(ALIGMENT_CamerasXAxis_noCamera)
{
    SfMData sfmData;
    double bS = 1.0;
    Mat3 bR = Mat3::Identity();
    Vec3 bt = Vec3::Zero();
    computeNewCoordinateSystemFromCamerasXAxis(sfmData, bS, bR, bt);

    ALICEVISION_LOG_INFO("bS: " << bS);
    ALICEVISION_LOG_INFO("bR: " << bR);
    ALICEVISION_LOG_INFO("bt: " << bt);

    BOOST_CHECK_EQUAL(bS, 1.0);
    BOOST_CHECK_EQUAL(bR, Mat3::Identity());
    BOOST_CHECK_EQUAL(bt, Vec3::Zero());
}

BOOST_AUTO_TEST_CASE(ALIGMENT_CamerasXAxis_alreadyAligned)
{
    const int nviews = 12;
    const int npoints = 6;
    const NViewDatasetConfigurator config;
    const NViewDataSet d = NRealisticCamerasRing(nviews, npoints, config);

    // Translate the input dataset to a SfMData scene
    SfMData sfmData = getInputScene(d, config, EINTRINSIC::PINHOLE_CAMERA, EDISTORTION::DISTORTION_NONE);

    double bS = 1.0;
    Mat3 bR = Mat3::Identity();
    Vec3 bt = Vec3::Zero();
    computeNewCoordinateSystemFromCamerasXAxis(sfmData, bS, bR, bt);

    ALICEVISION_LOG_INFO("bR: " << bR);

    BOOST_CHECK_EQUAL(bR, Mat3::Identity());
}

// Test summary:
// - Create a SfMData scene from a synthetic dataset with a ring of cameras
// - Apply a rotation to the scene
// - Estimate the transformation to align the X axis of all cameras
// - Check that the rotation matches the one applied
BOOST_AUTO_TEST_CASE(ALIGMENT_CamerasXAxis_checkRotation)
{
    const int nviews = 16;
    const int npoints = 6;
    const NViewDatasetConfigurator config;
    const NViewDataSet d = NRealisticCamerasRing(nviews, npoints, config);

    // Translate the input dataset to a SfMData scene
    SfMData sfmDataOrig = getInputScene(d, config, EINTRINSIC::PINHOLE_CAMERA, EDISTORTION::DISTORTION_NONE);
    SfMData sfmData = sfmDataOrig;
    double aS = 1.0;

    const Vec3 rAngles = Vec3::Random() * M_PI;
    const Mat3 aR(Eigen::AngleAxisd(rAngles(0), Vec3::UnitX()) * Eigen::AngleAxisd(rAngles(1), Vec3::UnitY()) *
                  Eigen::AngleAxisd(rAngles(2), Vec3::UnitZ()));
    const Vec3 at = Vec3::Zero();
    applyTransform(sfmData, aS, aR, at);

    // Compute Transformation a first time
    double bS = 1.0;
    Mat3 bR = Mat3::Identity();
    Vec3 bt = Vec3::Zero();
    {
        computeNewCoordinateSystemFromCamerasXAxis(sfmData, bS, bR, bt);

        SfMData sfmDataCorrected = sfmData;
        applyTransform(sfmDataCorrected, 1.0, bR, bt);
        ALICEVISION_LOG_INFO("aR: " << aR);
        ALICEVISION_LOG_INFO("bR: " << bR);
        for (const auto& [_, pose] : sfmDataCorrected.getPoses().valueRange())
        {
            Vec3 camY(pose.getTransform().rotation() * Vec3::UnitY());
            // EXPECT_MATRIX_NEAR(camY, -Vec3::UnitY(), 1e-3);
            ALICEVISION_LOG_INFO("camY: " << camY);
        }
        // Mat3 res = bR * aR;
        // ALICEVISION_LOG_INFO("res: " << res);
        // EXPECT_MATRIX_NEAR(res, Mat3::Identity(), 1e-3);
    }
    {
        // Check repeatability: if we estimate the transformation a 2nd time, we should find the same result
        double cS = 1.0;
        Mat3 cR = Mat3::Identity();
        Vec3 ct = Vec3::Zero();
        computeNewCoordinateSystemFromCamerasXAxis(sfmData, cS, cR, ct);

        ALICEVISION_LOG_INFO("cR: " << cR);

        EXPECT_MATRIX_NEAR(bR, cR, 1e-5);
    }

    // apply the estimated transformation
    applyTransform(sfmData, bS, bR, bt);

    // Check repeatability:
    // We have estimated and apply the transformation.
    // If we estimate the transformation again, the result should be identity.
    {
        double cS = 1.0;
        Mat3 cR = Mat3::Identity();
        Vec3 ct = Vec3::Zero();
        computeNewCoordinateSystemFromCamerasXAxis(sfmData, cS, cR, ct);

        ALICEVISION_LOG_INFO("cR: " << cR);

        EXPECT_MATRIX_NEAR(cR, Mat3::Identity(), 1e-5);
    }
}

// Translation a synthetic scene into a valid SfMData scene.
// => A synthetic scene is used:
//    a random noise between [-.5,.5] is added on observed data points
namespace {

/**
 * @brief Add the 5 points of an AprilTag of the tag16h5 family: the center, with the ID of the tag, and the 4 corners,
 * with the ID "tagId + 30 * cornerIndex" (see ImageDescriber_APRILTAG).
 */
void addAprilTag(std::map<int, Vec3>& markersPositions, int tagId, const Vec3& center, const Mat3& R, double size)
{
    const double h = size / 2.0;
    const std::vector<Vec3> corners = {Vec3(-h, h, 0.0), Vec3(-h, -h, 0.0), Vec3(h, -h, 0.0), Vec3(h, h, 0.0)};

    markersPositions[tagId] = center;
    for (int i = 0; i < 4; ++i)
    {
        markersPositions[tagId + 30 * (i + 1)] = center + R * corners[i];
    }
}

/**
 * @brief Create a scene with AprilTags of the given real size, reconstructed with an arbitrary scale:
 * the scene must be multiplied by "scale" to get its real size.
 */
std::map<int, Vec3> createAprilTagsScene(const std::vector<int>& tagIds, double size, double scale)
{
    std::map<int, Vec3> markersPositions;
    for (std::size_t i = 0; i < tagIds.size(); ++i)
    {
        const double angle = 0.7 * static_cast<double>(i + 1);
        const Mat3 R = (Eigen::AngleAxisd(angle, Vec3::UnitZ()) * Eigen::AngleAxisd(0.3 * angle, Vec3::UnitX())).toRotationMatrix();
        const Vec3 center(std::cos(angle), std::sin(angle), 0.1 * static_cast<double>(i));
        addAprilTag(markersPositions, tagIds[i], center, R, size);
    }

    // The reconstruction is defined up to a similarity
    const Mat3 sceneR = Eigen::AngleAxisd(1.2, Vec3(1.0, 2.0, 3.0).normalized()).toRotationMatrix();
    const Vec3 sceneT(4.0, -2.0, 7.0);
    for (auto& [markerId, X] : markersPositions)
    {
        X = (sceneR * X + sceneT) / scale;
    }
    return markersPositions;
}

}  // namespace

#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_APRILTAG)
BOOST_AUTO_TEST_CASE(ALIGNMENT_MarkersScale_sizeFromSfMData)
{
    const double markerSize = 0.04;
    const double expectedScale = 0.125;
    const auto descType = feature::EImageDescriberType::APRILTAG16H5;
    const std::map<int, Vec3> expectedPositions = createAprilTagsScene({3, 7, 12}, markerSize, expectedScale);

    // The markers are observed in 2 views, the ID of a marker is only available in its descriptor
    SfMData sfmData;
    auto* regions0 = new feature::APRILTAG_Regions();
    auto* regions1 = new feature::APRILTAG_Regions();
    feature::RegionsPerView regionsPerView;
    regionsPerView.addRegions(0, descType, regions0);
    regionsPerView.addRegions(1, descType, regions1);

    const IndexT nbMarkers = static_cast<IndexT>(expectedPositions.size());
    regions1->Features().resize(nbMarkers);
    regions1->Descriptors().resize(nbMarkers);

    IndexT landmarkId = 0;
    for (const auto& [markerId, X] : expectedPositions)
    {
        feature::APRILTAG_Regions::DescriptorT descriptor(static_cast<unsigned char>(0));
        descriptor[markerId] = 255;

        // The features are not stored in the same order in the 2 views
        const IndexT featureId0 = landmarkId;
        const IndexT featureId1 = nbMarkers - 1 - landmarkId;
        regions0->Features().emplace_back(0.f, 0.f, 1.f, 0.f);
        regions0->Descriptors().push_back(descriptor);
        regions1->Features()[featureId1] = feature::PointFeature(0.f, 0.f, 1.f, 0.f);
        regions1->Descriptors()[featureId1] = descriptor;

        Landmark landmark(X, descType);
        landmark.getObservations()[0] = Observation(Vec2::Zero(), featureId0, 1.0);
        landmark.getObservations()[1] = Observation(Vec2::Zero(), featureId1, 1.0);
        sfmData.getLandmarks()[landmarkId++] = landmark;
    }

    // The center of the tag 3 is reconstructed a second time: the whole tag is ambiguous and must be ignored
    {
        Landmark landmark(Vec3(100.0, 100.0, 100.0), descType);
        landmark.getObservations()[0] = Observation(Vec2::Zero(), 0, 1.0);
        sfmData.getLandmarks()[landmarkId++] = landmark;
    }
    // A landmark which is not a marker must be ignored
    {
        Landmark landmark(Vec3(-100.0, 100.0, 100.0), feature::EImageDescriberType::SIFT);
        landmark.getObservations()[0] = Observation(Vec2::Zero(), 1, 1.0);
        sfmData.getLandmarks()[landmarkId++] = landmark;
    }

    const std::map<int, Vec3> markersPositions = getMarkersPositions(sfmData, regionsPerView, descType);
    BOOST_REQUIRE_EQUAL(markersPositions.size(), expectedPositions.size() - 5);
    for (const auto& [markerId, X] : expectedPositions)
    {
        if (markerId % 30 == 3)
        {
            BOOST_CHECK(markersPositions.count(markerId) == 0);
            continue;
        }
        BOOST_REQUIRE(markersPositions.count(markerId) == 1);
        BOOST_CHECK_SMALL((markersPositions.at(markerId) - X).norm(), 1e-12);
    }

    double S = 1.0;
    BOOST_REQUIRE(computeScaleFromMarkersSize(markersPositions, markerSize, S));
    BOOST_CHECK_CLOSE(S, expectedScale, 1e-8);

    // Once the scale is applied, the sides of the markers have their real size
    applyTransform(sfmData, S, Mat3::Identity(), Vec3::Zero());
    const std::map<int, Vec3> scaledPositions = getMarkersPositions(sfmData, regionsPerView, descType);
    for (const int tagId : {7, 12})
    {
        for (int i = 0; i < 4; ++i)
        {
            const Vec3& cornerA = scaledPositions.at(tagId + 30 * (i + 1));
            const Vec3& cornerB = scaledPositions.at(tagId + 30 * ((i + 1) % 4 + 1));
            BOOST_CHECK_CLOSE((cornerB - cornerA).norm(), markerSize, 1e-8);
        }
    }
}
#endif

BOOST_AUTO_TEST_CASE(ALIGNMENT_MarkersScale_sizeWithOutlier)
{
    const double markerSize = 25.0;
    const double expectedScale = 320.0;
    std::map<int, Vec3> markersPositions = createAprilTagsScene({0, 1, 2, 3, 29}, markerSize, expectedScale);

    // A badly reconstructed corner must not change the scale
    markersPositions.at(2 + 30 * 3) += Vec3(0.05, -0.02, 0.03);

    double S = 1.0;
    BOOST_REQUIRE(computeScaleFromMarkersSize(markersPositions, markerSize, S));
    BOOST_CHECK_CLOSE(S, expectedScale, 1e-8);
}

BOOST_AUTO_TEST_CASE(ALIGNMENT_MarkersScale_sizeWithoutCompleteMarker)
{
    const double markerSize = 0.04;
    std::map<int, Vec3> markersPositions = createAprilTagsScene({4, 5}, markerSize, 2.0);

    // The 4 corners of a marker are required: its center and 3 corners are not enough
    markersPositions.erase(4 + 30 * 1);
    markersPositions.erase(5 + 30 * 4);

    double S = 1.0;
    BOOST_CHECK(!computeScaleFromMarkersSize(markersPositions, markerSize, S));
    BOOST_CHECK(!computeScaleFromMarkersSize(std::map<int, Vec3>(), markerSize, S));

    // The size of the markers must be valid
    BOOST_CHECK(!computeScaleFromMarkersSize(createAprilTagsScene({4, 5}, markerSize, 2.0), 0.0, S));
}

BOOST_AUTO_TEST_CASE(ALIGNMENT_MarkersScale_distances)
{
    const double expectedScale = 2.5;
    const std::map<int, Vec3> realPositions = {
      {0, Vec3(0.0, 0.0, 0.0)}, {1, Vec3(0.3, 0.0, 0.0)}, {2, Vec3(0.3, 0.4, 0.0)}, {8, Vec3(0.0, 0.4, 1.2)}};
    std::map<int, Vec3> markersPositions;
    for (const auto& [markerId, X] : realPositions)
    {
        markersPositions[markerId] = X / expectedScale + Vec3(1.0, 2.0, 3.0);
    }

    // Distances are given as 'idA:idB:distance'
    std::vector<MarkerDistance> markersDistances;
    for (const std::string& token : {"0:1:0.3", "0:2:0.5", "8:0:1.2649110640673518"})
    {
        std::stringstream ss(token);
        MarkerDistance markerDistance;
        ss >> markerDistance;
        markersDistances.push_back(markerDistance);
    }
    BOOST_CHECK_EQUAL(markersDistances[1].idA, 0);
    BOOST_CHECK_EQUAL(markersDistances[1].idB, 2);
    BOOST_CHECK_CLOSE(markersDistances[1].distance, 0.5, 1e-12);

    double S = 1.0;
    BOOST_REQUIRE(computeScaleFromMarkersDistances(markersPositions, markersDistances, S));
    BOOST_CHECK_CLOSE(S, expectedScale, 1e-8);

    // A distance with a marker which is not reconstructed is ignored
    markersDistances.push_back({1, 5, 10.0});
    BOOST_REQUIRE(computeScaleFromMarkersDistances(markersPositions, markersDistances, S));
    BOOST_CHECK_CLOSE(S, expectedScale, 1e-8);

    // No distance can be measured
    BOOST_CHECK(!computeScaleFromMarkersDistances(markersPositions, {{1, 5, 10.0}, {6, 7, 1.0}}, S));
    BOOST_CHECK(!computeScaleFromMarkersDistances(markersPositions, {}, S));
}

SfMData getInputScene(const NViewDataSet& d, const NViewDatasetConfigurator& config, EINTRINSIC eintrinsic, EDISTORTION edistortion)
{
    // Translate the input dataset to a SfMData scene
    SfMData sfm_data;

    // 1. Views
    // 2. Poses
    // 3. Intrinsic data (shared, so only one camera intrinsic is defined)
    // 4. Landmarks

    const int nviews = d._C.size();
    const int npoints = d._X.cols();

    // 1. Views
    for (int i = 0; i < nviews; ++i)
    {
        const IndexT id_view = i, id_pose = i, id_intrinsic = 0;  //(shared intrinsics)
        sfm_data.getViews().emplace(i, std::make_shared<View>("", id_view, id_intrinsic, id_pose, config._cx * 2, config._cy * 2));
    }

    // 2. Poses
    for (int i = 0; i < nviews; ++i)
    {
        Pose3 pose(d._R[i], d._C[i]);
        sfm_data.setPose(*sfm_data.getViews().at(i), CameraPose(pose));
    }

    // 3. Intrinsic data (shared, so only one camera intrinsic is defined)
    {
        const unsigned int w = config._cx * 2;
        const unsigned int h = config._cy * 2;
        sfm_data.getIntrinsics().emplace(0, createIntrinsic(eintrinsic, edistortion, EUNDISTORTION::UNDISTORTION_NONE, w, h, config._fx, config._cx, config._cy));
    }

    // 4. Landmarks
    const double unknownScale = 0.0;
    for (int i = 0; i < npoints; ++i)
    {
        // Collect the image of point i in each frame.
        Landmark landmark;
        landmark.setX(d._X.col(i));
        for (int j = 0; j < nviews; ++j)
        {
            Vec2 pt = d._x[j].col(i);
            // => random noise between [-.5,.5] is added
            pt(0) += rand() / RAND_MAX - .5;
            pt(1) += rand() / RAND_MAX - .5;

            landmark.getObservations()[j] = Observation(pt, i, unknownScale);
        }
        sfm_data.getLandmarks()[i] = landmark;
    }

    return sfm_data;
}
