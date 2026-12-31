// This file is part of the AliceVision project.
// Copyright (c) 2016 AliceVision contributors.
// Copyright (c) 2012 openMVG contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "syntheticScene.hpp"
#include <aliceVision/sfm/sfm.hpp>
#include <aliceVision/camera/Pinhole.hpp>
#include <aliceVision/numeric/projection.hpp>

#include <random>

namespace aliceVision {
namespace sfm {

void generateSyntheticMatches(matching::PairwiseMatches& outPairwiseMatches, const sfmData::SfMData& sfmData, feature::EImageDescriberType descType)
{
    for (const auto& it : sfmData.getLandmarks())
    {
        const sfmData::Landmark& landmark = it.second;
        const std::size_t limitMatches = std::min(std::size_t(3), landmark.getObservations().size());

        for (auto obsItI = landmark.getObservations().begin(); obsItI != landmark.getObservations().end(); ++obsItI)
        {
            const sfmData::Observation& obsI = obsItI->second;
            // We don't need matches between all observations.
            // We will limit to matches between 3 observations of the same landmark.
            // At the end of the reconstruction process, they should be be fused again into one landmark.
            auto obsItJ = obsItI;
            for (std::size_t j = 1; j < limitMatches; ++j)
            {
                ++obsItJ;
                if (obsItJ == landmark.getObservations().end())
                    obsItJ = landmark.getObservations().begin();

                const sfmData::Observation& obsJ = obsItJ->second;

                outPairwiseMatches[Pair(obsItI->first, obsItJ->first)][descType].emplace_back(obsItI->second.getFeatureId(),
                                                                                              obsItJ->second.getFeatureId());
            }
        }
    }
}

sfmData::SfMData getInputScene(const NViewDataSet& d, const NViewDatasetConfigurator& config, camera::EINTRINSIC eintrinsic, camera::EDISTORTION edistortion)
{
    // Translate the input dataset to a SfMData scene
    sfmData::SfMData sfmData;

    // 1. Views
    // 2. Poses
    // 3. Intrinsic data (shared, so only one camera intrinsic is defined)
    // 4. Landmarks

    const int nviews = d._C.size();
    const int npoints = d._X.cols();

    // 1. Views
    for (int i = 0; i < nviews; ++i)
    {
        const IndexT viewId = i, poseId = i, intrinsicId = 0;  //(shared intrinsics)
        sfmData.getViews().emplace(i, std::make_shared<sfmData::View>("", viewId, intrinsicId, poseId, config._cx * 2, config._cy * 2));
    }

    // 2. Poses
    for (int i = 0; i < nviews; ++i)
    {
        sfmData.setPose(*sfmData.getViews().at(i), sfmData::CameraPose(geometry::Pose3(d._R[i], d._C[i])));
    }

    // 3. Intrinsic data (shared, so only one camera intrinsic is defined)
    {
        const unsigned int w = config._cx * 2;
        const unsigned int h = config._cy * 2;
        sfmData.getIntrinsics().emplace(0, camera::createIntrinsic(eintrinsic, edistortion, camera::EUNDISTORTION::UNDISTORTION_NONE, w, h, config._fx, config._fx));
    }

    // 4. Landmarks
    const double unknownScale = 0.0;
    for (int i = 0; i < npoints; ++i)
    {
        // Collect the image of point i in each frame.
        sfmData::Landmark landmark;
        landmark.setX(d._X.col(i));
        for (int j = 0; j < nviews; ++j)
        {
            const Vec2 pt = d._x[j].col(i);
            landmark.getObservations()[j] = sfmData::Observation(pt, i, unknownScale);
        }
        sfmData.getLandmarks()[i] = landmark;
    }

    return sfmData;
}

}  // namespace sfm
}  // namespace aliceVision
