// This file is part of the AliceVision project.
// Copyright (c) 2016 AliceVision contributors.
// Copyright (c) 2012 openMVG contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/sfm/sfm.hpp>
#include <aliceVision/camera/cameraCommon.hpp>
#include <aliceVision/multiview/NViewDataSet.hpp>

#include <cmath>
#include <cstdio>
#include <iostream>

#define BOOST_TEST_MODULE bundleAdjustment

#include <boost/test/unit_test.hpp>
#include <boost/test/tools/floating_point_comparison.hpp>

using namespace aliceVision;
using namespace aliceVision::camera;
using namespace aliceVision::geometry;
using namespace aliceVision::sfm;
using namespace aliceVision::sfmData;

double RMSE(const SfMData& sfmData);

SfMData getInputScene(const NViewDataSet& d, const NViewDatasetConfigurator& config, EINTRINSIC eintrinsic, EDISTORTION edistortion);

// Test summary:
// - Create a SfMData scene from a synthetic dataset
//   - since random noise have been added on 2d data point (initial residual is not small)
// - Check that residual is small once the generic Bundle Adjustment framework have been called.
// - Perform the test for all the plausible intrinsic camera models

BOOST_AUTO_TEST_CASE(BUNDLE_ADJUSTMENT_EffectiveMinimization_Pinhole)
{
    const int nviews = 3;
    const int npoints = 6;
    const NViewDatasetConfigurator config;
    const NViewDataSet d = NRealisticCamerasRing(nviews, npoints, config);

    // Translate the input dataset to a SfMData scene
    SfMData sfmData = getInputScene(d, config, EINTRINSIC::PINHOLE_CAMERA, EDISTORTION::DISTORTION_NONE);

    const double dResidual_before = RMSE(sfmData);

    // Call the BA interface and let it refine (Structure and Camera parameters [Intrinsics|Motion])
    std::shared_ptr<BundleAdjustment> ba_object = std::make_shared<BundleAdjustmentCeres>();
    BOOST_CHECK(ba_object->adjust(sfmData));

    const double dResidual_after = RMSE(sfmData);
    BOOST_CHECK_LT(dResidual_after, dResidual_before);
}

// BOOST_AUTO_TEST_CASE(BUNDLE_ADJUSTMENT_EffectiveMinimization_Relative_Pinhole)
// {
//     const int nviews = 3;
//     const int npoints = 6;
//     NViewDatasetConfigurator config;
//     config._useRelative = true;
//     const NViewDataSet d = NRealisticCamerasRing(nviews, npoints, config);

//     // Translate the input dataset to a SfMData scene
//     SfMData sfmData = getInputScene(d, config, EINTRINSIC::PINHOLE_CAMERA, EDISTORTION::DISTORTION_NONE);

//     const double dResidual_before = RMSE(sfmData);

//     // Call the BA interface and let it refine (Structure and Camera parameters [Intrinsics|Motion])
//     std::shared_ptr<BundleAdjustment> ba_object = std::make_shared<BundleAdjustmentCeres>();
//     BOOST_CHECK(ba_object->adjust(sfmData));

//     const double dResidual_after = RMSE(sfmData);
//     BOOST_CHECK_LT(dResidual_after, dResidual_before);
// }

BOOST_AUTO_TEST_CASE(BUNDLE_ADJUSTMENT_EffectiveMinimization_PinholeRadialK1)
{
    const int nviews = 3;
    const int npoints = 6;
    const NViewDatasetConfigurator config;
    const NViewDataSet d = NRealisticCamerasRing(nviews, npoints, config);

    // Translate the input dataset to a SfMData scene
    SfMData sfmData = getInputScene(d, config, EINTRINSIC::PINHOLE_CAMERA, EDISTORTION::DISTORTION_RADIALK1);

    const double dResidual_before = RMSE(sfmData);

    // Call the BA interface and let it refine (Structure and Camera parameters [Intrinsics|Motion])
    std::shared_ptr<BundleAdjustment> ba_object = std::make_shared<BundleAdjustmentCeres>();
    BOOST_CHECK(ba_object->adjust(sfmData));

    const double dResidual_after = RMSE(sfmData);
    BOOST_CHECK_LT(dResidual_after, dResidual_before);
}

BOOST_AUTO_TEST_CASE(BUNDLE_ADJUSTMENT_EffectiveMinimization_PinholeRadialK3)
{
    const int nviews = 3;
    const int npoints = 6;
    const NViewDatasetConfigurator config;
    const NViewDataSet d = NRealisticCamerasRing(nviews, npoints, config);

    // Translate the input dataset to a SfMData scene
    SfMData sfmData = getInputScene(d, config, EINTRINSIC::PINHOLE_CAMERA, EDISTORTION::DISTORTION_RADIALK3);

    const double dResidual_before = RMSE(sfmData);

    // Call the BA interface and let it refine (Structure and Camera parameters [Intrinsics|Motion])
    std::shared_ptr<BundleAdjustment> ba_object = std::make_shared<BundleAdjustmentCeres>();
    BOOST_CHECK(ba_object->adjust(sfmData));

    const double dResidual_after = RMSE(sfmData);
    BOOST_CHECK_LT(dResidual_after, dResidual_before);
}

BOOST_AUTO_TEST_CASE(BUNDLE_ADJUSTMENT_EffectiveMinimization_PinholeBrownT2)
{
    const int nviews = 3;
    const int npoints = 6;
    const NViewDatasetConfigurator config;
    const NViewDataSet d = NRealisticCamerasRing(nviews, npoints, config);

    // Translate the input dataset to a SfMData scene
    SfMData sfmData = getInputScene(d, config, EINTRINSIC::PINHOLE_CAMERA, EDISTORTION::DISTORTION_BROWN);

    const double dResidual_before = RMSE(sfmData);

    // Call the BA interface and let it refine (Structure and Camera parameters [Intrinsics|Motion])
    std::shared_ptr<BundleAdjustment> ba_object = std::make_shared<BundleAdjustmentCeres>();
    BOOST_CHECK(ba_object->adjust(sfmData));

    const double dResidual_after = RMSE(sfmData);
    BOOST_CHECK_LT(dResidual_after, dResidual_before);
}

BOOST_AUTO_TEST_CASE(BUNDLE_ADJUSTMENT_EffectiveMinimization_PinholeFisheye)
{
    const int nviews = 3;
    const int npoints = 6;
    const NViewDatasetConfigurator config;
    const NViewDataSet d = NRealisticCamerasRing(nviews, npoints, config);

    // Translate the input dataset to a SfMData scene
    SfMData sfmData = getInputScene(d, config, EINTRINSIC::PINHOLE_CAMERA, EDISTORTION::DISTORTION_FISHEYE);

    const double dResidual_before = RMSE(sfmData);

    // Call the BA interface and let it refine (Structure and Camera parameters [Intrinsics|Motion])
    std::shared_ptr<BundleAdjustment> ba_object = std::make_shared<BundleAdjustmentCeres>();
    BOOST_CHECK(ba_object->adjust(sfmData));

    const double dResidual_after = RMSE(sfmData);
    BOOST_CHECK_LT(dResidual_after, dResidual_before);
}

BOOST_AUTO_TEST_CASE(LOCAL_BUNDLE_ADJUSTMENT_EffectiveMinimization_Pinhole_CamerasRing)
{
    const int nviews = 4;
    const int npoints = 3;
    const NViewDatasetConfigurator config;
    const NViewDataSet d = NRealisticCamerasRing(nviews, npoints, config);

    // Translate the input dataset to a SfMData scene
    SfMData sfmData = getInputScene(d, config, EINTRINSIC::PINHOLE_CAMERA, EDISTORTION::DISTORTION_NONE);
    SfMData sfmData_notRefined = getInputScene(d, config, EINTRINSIC::PINHOLE_CAMERA, EDISTORTION::DISTORTION_NONE);  // used to compate which parameters are refined.

    // Transform the views scheme
    //          v0 - v3
    //  from    |  X  |     =>  where each view sees all the 3D points p0, p1 and p2
    //          v1 - v2
    //
    //  to      v0   v3             p0   p1   p2
    //          |     |     =>     /  \ /  \ /  \
  //          v1 - v2           v0   v1   v2   v3
    // removing adequate observations:
    sfmData.getLandmarks().at(0).getObservations().erase(2);
    sfmData.getLandmarks().at(0).getObservations().erase(3);
    sfmData.getLandmarks().at(1).getObservations().erase(0);
    sfmData.getLandmarks().at(1).getObservations().erase(3);
    sfmData.getLandmarks().at(2).getObservations().erase(0);
    sfmData.getLandmarks().at(2).getObservations().erase(1);

    // keep the common intrinsic constant
    sfmData.getIntrinsics().begin()->second->lock();

    const double dResidual_before = RMSE(sfmData);

    // Call the Local BA interface and let it refine
    BundleAdjustmentCeres::CeresOptions options;
    options.setDenseBA();

    // Assign the refinement state of the poses and landmarks, as a local BA strategy would do around the view v0:
    // - v0 & v1 are refined, v2 is constant and v3 is ignored
    // - p0 & p1 are refined (seen by at least one refined view), p2 is ignored
    sfmData.getAbsolutePose(0).setState(EEstimatorParameterState::REFINED);
    sfmData.getAbsolutePose(1).setState(EEstimatorParameterState::REFINED);
    sfmData.getAbsolutePose(2).setState(EEstimatorParameterState::CONSTANT);
    sfmData.getAbsolutePose(3).setState(EEstimatorParameterState::IGNORED);
    sfmData.getLandmarks().at(0).setState(EEstimatorParameterState::REFINED);
    sfmData.getLandmarks().at(1).setState(EEstimatorParameterState::REFINED);
    sfmData.getLandmarks().at(2).setState(EEstimatorParameterState::IGNORED);

    std::shared_ptr<BundleAdjustmentCeres> BA = std::make_shared<BundleAdjustmentCeres>(options);
    BOOST_CHECK(BA->adjust(sfmData));

    // Check views:
    BOOST_CHECK(
      !(sfmData.getPose(*sfmData.getViews().at(0).get()) == sfmData_notRefined.getPose(*sfmData_notRefined.getViews().at(0).get())));  // v0 refined
    BOOST_CHECK(
      !(sfmData.getPose(*sfmData.getViews().at(1).get()) == sfmData_notRefined.getPose(*sfmData_notRefined.getViews().at(1).get())));  // v1 refined
    BOOST_CHECK(sfmData.getPose(*sfmData.getViews().at(2).get()) ==
                sfmData_notRefined.getPose(*sfmData_notRefined.getViews().at(2).get()));  // v2 constant
    BOOST_CHECK(sfmData.getPose(*sfmData.getViews().at(2).get()) ==
                sfmData_notRefined.getPose(*sfmData_notRefined.getViews().at(2).get()));  // v2 ignored

    // Check 3D points
    BOOST_CHECK(sfmData.getLandmarks()[0].getX() != sfmData_notRefined.getLandmarks()[0].getX());      // p0 refined
    BOOST_CHECK(sfmData.getLandmarks()[1].getX() != sfmData_notRefined.getLandmarks()[1].getX());      // p1 refined
    BOOST_CHECK_EQUAL(sfmData.getLandmarks()[2].getX(), sfmData_notRefined.getLandmarks()[2].getX());  // p2 ignored

    // Not refined parameters:
    BOOST_CHECK(sfmData.getLandmarks()[2].getX() == sfmData_notRefined.getLandmarks()[2].getX());

    const double dResidual_after = RMSE(sfmData);
    BOOST_CHECK_LT(dResidual_after, dResidual_before);
}

/// Compute the Root Mean Square Error of the residuals
double RMSE(const SfMData& sfm_data)
{
    // Compute residuals for each observation
    std::vector<double> vec;
    for (const auto & [lid, landmark]: sfm_data.getLandmarks())
    {
        const Observations& observations = landmark.getObservations();

        
        Pose3 world_T_reference;
        if (landmark.getReferenceViewIndex() != UndefinedIndexT)
        {
            const View & refView = sfm_data.getView(landmark.getReferenceViewIndex());
            world_T_reference = sfm_data.getPose(refView).getTransform().inverse();
        }

        for (const auto [idView, observation] : observations)
        {
            const View & view = sfm_data.getView(idView);
            const Pose3 camera_T_world = sfm_data.getPose(view).getTransform();
            const Pose3 camera_T_reference = camera_T_world * world_T_reference;
            const IntrinsicBase & intrinsic = sfm_data.getIntrinsic(view.getIntrinsicId());
            const Vec2 residual = intrinsic.residual(camera_T_reference, landmark.getX().homogeneous(), observation.getCoordinates());
            
            vec.push_back(residual(0));
            vec.push_back(residual(1));
        }
    }
    const Eigen::Map<Eigen::RowVectorXd> residuals(&vec[0], vec.size());
    const double RMSE = std::sqrt(residuals.squaredNorm() / vec.size());
    return RMSE;
}

// Translation a synthetic scene into a valid SfMData scene.
// => A synthetic scene is used:
//    a random noise between [-.5,.5] is added on observed data points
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
        sfm_data.getIntrinsics().emplace(0, createIntrinsic(eintrinsic, edistortion, EUNDISTORTION::UNDISTORTION_NONE, w, h, config._fx, config._fx, 0, 0));
    }

    // 4. Landmarks
    const double unknownScale = 0.0;
    for (int i = 0; i < npoints; ++i)
    {
        // Collect the image of point i in each frame.
        Landmark landmark;
        landmark.setX(d._X.col(i));

        if (config._useRelative)
        {
            sfmData::View::sptr refView = sfm_data.getViews().at(nviews / 2);
            landmark.setReferenceView(refView);
            geometry::Pose3 p = sfm_data.getAbsolutePose(landmark.getReferenceViewIndex()).getTransform();
            landmark.setX(p(landmark.getX()));
        }

        for (int j = 0; j < nviews; ++j)
        {
            Vec2 pt = d._x[j].col(i);
            // => random noise between [-.5,.5] is added
            pt(0) += double(rand()) / double(RAND_MAX) - .5;
            pt(1) += double(rand()) / double(RAND_MAX) - .5;

            landmark.getObservations()[j] = Observation(pt, i, unknownScale);
        }

        sfm_data.getLandmarks()[i] = landmark;
    }

    return sfm_data;
}
