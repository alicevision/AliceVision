// This file is part of the AliceVision project.
// Copyright (c) 2020 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/sfm/sfm.hpp>
#include <aliceVision/multiview/NViewDataSet.hpp>
#include <aliceVision/fuseCut/Fuser.hpp>
#include <aliceVision/mvsData/geometry.hpp>
#include <aliceVision/fuseCut/PointCloud.hpp>
#include <aliceVision/fuseCut/GraphFiller.hpp>
#include <aliceVision/fuseCut/Intersections.hpp>
#include <aliceVision/numeric/projection.hpp>
#include <boost/math/constants/constants.hpp>

#include <algorithm>
#include <string>
#include <vector>

#define BOOST_TEST_MODULE fuseCut

#include <boost/test/unit_test.hpp>
#include <boost/test/tools/floating_point_comparison.hpp>

#include <filesystem>

using namespace aliceVision;
using namespace aliceVision::fuseCut;
using namespace aliceVision::sfmData;

BOOST_AUTO_TEST_CASE(fuseCut_solidAngle)
{
    using namespace boost::math;

    const Vec3 O = {0.0, 0.0, 0.0};
    const Vec3 A = {5.0, 0.0, 0.0};
    const Vec3 B = {0.0, 1.8, 0.0};
    const Vec3 C = {0.0, 0.0, 2.1};

    {
        const double s = tetrahedronSolidAngle(A - O, B - O, C - O);
        ALICEVISION_LOG_TRACE("tetrahedronSolidAngle: " << s);
        BOOST_CHECK_CLOSE(s, 0.5 * constants::pi<double>(), 0.0001);
    }

    {
        const double s = tetrahedronSolidAngle(B - O, C - O, A - O);
        ALICEVISION_LOG_TRACE("tetrahedronSolidAngle: " << s);
        BOOST_CHECK_CLOSE(s, 0.5 * constants::pi<double>(), 0.0001);
    }

    {
        const double s = tetrahedronSolidAngle(B - O, A - O, C - O);
        ALICEVISION_LOG_TRACE("tetrahedronSolidAngle: " << s);
        BOOST_CHECK_CLOSE(s, 0.5 * constants::pi<double>(), 0.0001);
    }
}

BOOST_AUTO_TEST_CASE(fuseCut_rayMarchingZeroDisplacement)
{
    // Two tetrahedra sharing the facet (A, B, C), crossed by the segment from the origin to the destination.
    // The coordinates are integers and not null, for the intersections at the origin to be exact.
    const Vec3 origin(1.0, 1.0, 1.0);
    const Vec3 destination(9.0, 9.0, 9.0);
    const std::vector<Vec3> points = {origin, Vec3(5.0, 1.0, 1.0), Vec3(1.0, 5.0, 1.0), Vec3(1.0, 1.0, 5.0), destination};

    // the order of the vertices changes the order in which the facets are tested
    for (std::size_t shift = 0; shift < points.size(); ++shift)
    {
        std::vector<Vec3> vertices(points);
        std::rotate(vertices.begin(), vertices.begin() + shift, vertices.end());
        const VertexIndex originId = (points.size() - shift) % points.size();
        const VertexIndex destinationId = points.size() - 1 - shift;

        const Tetrahedralization tetrahedralization(vertices);

        int nbTestedFacets = 0;
        for (CellIndex ci = 0; ci < tetrahedralization.nb_cells(); ++ci)
        {
            if (tetrahedralization.isInvalidOrInfiniteCell(ci))
            {
                continue;
            }

            for (VertexIndex lvi = 0; lvi < 4; ++lvi)
            {
                // only keep the facets touching the origin, in the cell that contains it
                const VertexIndex lviOrigin = tetrahedralization.index(ci, originId);
                if (lviOrigin >= 4 || lvi == lviOrigin)
                {
                    continue;
                }

                // enter the cell from its origin: the other facets touching the origin are intersected without any displacement.
                // They must be ignored, to find the intersection with the shared facet.
                TetrahedronsRayMarching marching(tetrahedralization, originId, destinationId, false);
                marching.updateIntersection(GeometryIntersection(Facet(ci, lvi)));

                const GeometryIntersection result = marching.intersectNextGeom();
                BOOST_CHECK_EQUAL(result.type, EGeometryType::Facet);
                BOOST_CHECK_SMALL((marching.getIntersectionPoint() - Vec3::Constant(7.0 / 3.0)).norm(), 1e-9);
                ++nbTestedFacets;
            }
        }
        BOOST_CHECK_EQUAL(nbTestedFacets, 3);
    }
}

SfMData generateSfm(const NViewDatasetConfigurator& config,
                    const size_t size = 3,
                    camera::EINTRINSIC eintrinsic = camera::EINTRINSIC::PINHOLE_CAMERA,
                    camera::EDISTORTION edistortion = camera::EDISTORTION::DISTORTION_RADIALK3);

BOOST_AUTO_TEST_CASE(fuseCut_delaunayGraphCut)
{
    makeRandomOperationsReproducible();

    system::Logger::get()->setLogLevel(system::EVerboseLevel::Trace);

    const NViewDatasetConfigurator config(1000, 1000, 500, 500, 1, 0);
    SfMData sfmData = generateSfm(config, 6);

    mvsUtils::MultiViewParams mp(sfmData, "", "", "");

    mp.userParams.put("LargeScale.universePercentile", 0.999);
    mp.userParams.put("delaunaycut.seed", 1);

    std::array<Vec3, 8> hexah;

    Fuser fs(mp);
    const size_t minObservations = 2;
    const float minObservationsAngle = 0.01f;
    fs.divideSpaceFromSfM(sfmData, &hexah[0], minObservations, minObservationsAngle);

    StaticVector<int> cams;
    cams.resize(mp.getNbCameras());
    for (int i = 0; i < cams.size(); ++i)
        cams[i] = i;

    const std::string tempDirPath = std::filesystem::temp_directory_path().generic_string();

    
    ALICEVISION_LOG_TRACE("Creating dense point cloud without support pts.");

    // delaunayGC.createDensePointCloud(&hexah[0], cams, &sfmData, nullptr);
    const float minDist = (hexah[0] - hexah[1]).norm() / 1000.0f;
    // add points for cam centers
    
    fuseCut::PointCloud pointcloud(mp);
    pointcloud.addPointsFromCameraCenters(cams, minDist);
    // add points from sfm
    pointcloud.addPointsFromSfM(&hexah[0], cams, sfmData);

    fuseCut::Tetrahedralization tetrahedralization(pointcloud.getVertices());
    fuseCut::GraphFiller gfiller(mp, pointcloud, tetrahedralization);
    gfiller.build(cams);
    gfiller.binarize();

    ALICEVISION_LOG_TRACE("Generated pts:");
    for (size_t i = 0; i < pointcloud.getVertices().size(); i++)
    {
        ALICEVISION_LOG_TRACE("[" << i << "]: " 
                << pointcloud.getVertices()[i].x() << ", "
                << pointcloud.getVertices()[i].y() << ", "
                << pointcloud.getVertices()[i].z());
    }

    ALICEVISION_LOG_TRACE("CreateGraphCut Done.");
}

/**
 * @brief Generate synthesized dataset with succession of n(size) aligned regular thetraedron and two camera on the last tetrahedron.
 *
 * @param size
 * @param eintrinsic
 * @return
 */
SfMData generateSfm(const NViewDatasetConfigurator& config, const size_t size, camera::EINTRINSIC eintrinsic, camera::EDISTORTION distortion)
{
    assert(size > 0);

    SfMData sfm_data;

    const double heightT = std::sqrt(0.75);
    const double centerMinT = 0.5 / (2.0 * heightT);

    // Y axis UP
    std::vector<Vec3> camsPts;
    camsPts.push_back({static_cast<double>(size) + 10.0, 0.0, 0.0});
    camsPts.push_back({static_cast<double>(size) - 0.5 + 10.0, 0.0, heightT - 0.0});

    const size_t ptsSize = 5 * size - 3;
    // Construct our pts (Y axis UP)
    Mat3X matPts(3, ptsSize);

    // Bottom down
    for (size_t i = 0; i < size; i++)
        matPts.col(i) << i, 0.0, 0.0;

    // Bottom up
    for (size_t i = 0; i < size - 1; i++)
        matPts.col(size + i) << (i + 0.5), 0.0, heightT;

    // Top
    for (size_t i = 0; i < 2 * size - 1; i++)
        matPts.col(2 * size - 1 + i) << (i / 2.0 + 0.5), heightT, (i % 2 == 0 ? centerMinT : heightT - centerMinT);

    // Center
    for (size_t i = 0; i < size - 1; i++)
        matPts.col(4 * size - 2 + i) << (i + (1 + (i % 2)) * 0.5), centerMinT + (i % 2) * 0.1,
          (i % 2 == 0 ? centerMinT : heightT - centerMinT);  // center

    // jitters all pts
    matPts += Mat3X::Random(3, ptsSize) * 0.05;

    // Same internals parameters for all cams
    Mat3 internalParams;
    internalParams << config._fx, 0, config._cx, 0, config._fy, config._cy, 0, 0, 1;

    // 1. Views
    for (int i = 0; i < camsPts.size(); ++i)
    {
        const IndexT id_view = i, id_pose = i, id_intrinsic = 0;  // shared intrinsics
        sfm_data.getViews().emplace(i, std::make_shared<View>("", id_view, id_intrinsic, id_pose, config._cx * 2, config._cy * 2));
    }

    // 2. Poses
    // and compute projected pts for cam
    std::vector<Mat2X> projectedPtsPerCam;
    for (size_t i = 0; i < camsPts.size(); i++)
    {
        Mat34 P;
        // All cam look to the first thetraherdron center
        const Vec3 camCenter = camsPts[i];
        const Mat3 rotationMat = LookAt(matPts.col(0) - camCenter);
        const Vec3 translation = -rotationMat * camCenter;
        P_from_KRt(internalParams, rotationMat, translation, P);
        projectedPtsPerCam.push_back(project(P, matPts));

        geometry::Pose3 pose(rotationMat, camCenter);
        sfm_data.setPose(*sfm_data.getViews().at(i), CameraPose(pose));
    }

    // 3. Intrinsic data (shared, so only one camera intrinsic is defined)
    {
        const unsigned int w = config._cx * 2;
        const unsigned int h = config._cy * 2;
        sfm_data.getIntrinsics().emplace(0, createIntrinsic(eintrinsic, distortion, camera::EUNDISTORTION::UNDISTORTION_NONE, w, h, config._fx, config._cx, config._cy));
    }

    // 4. Landmarks
    const double unknownScale = 0.0;
    for (size_t i = 0; i < ptsSize; ++i)
    {
        Landmark landmark;
        landmark.setX(matPts.col(i));
        for (int j = 0; j < camsPts.size(); ++j)
        {
            const Vec2 pt = projectedPtsPerCam[j].col(i);
            landmark.getObservations()[j] = Observation(pt, i, unknownScale);
        }
        sfm_data.getLandmarks()[i] = landmark;
    }

    return sfm_data;
}
