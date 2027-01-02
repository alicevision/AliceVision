// This file is part of the AliceVision project.
// Copyright (c) 2020 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "sfmStatistics.hpp"

#include <aliceVision/numeric/BoxStats.hpp>

namespace aliceVision {
namespace sfm {

void computeResidualsMeanMedian(const sfmData::SfMData& sfmData,
                            double & mean,
                            double & median,
                            const std::set<IndexT>& specificViews)
{
    mean = 0;
    median = 0;

    if (sfmData.getLandmarks().empty())
    {
        return;
    }

    // Collect residuals for each observation
    std::vector<double> vecResiduals;
    vecResiduals.reserve(sfmData.getLandmarks().size());

    for (const auto& track : sfmData.getLandmarks())
    {
        const aliceVision::sfmData::Observations& observations = track.second.getObservations();
        for (const auto& obs : observations)
        {
            if (!specificViews.empty() && specificViews.count(obs.first) == 0)
            {
                continue;
            }

            const sfmData::View& view = sfmData.getView(obs.first);
            const aliceVision::geometry::Pose3 pose = sfmData.getPose(view).getTransform();
            const aliceVision::camera::IntrinsicBase& intrinsic = sfmData.getIntrinsic(view.getIntrinsicId());
            const Vec2 residual = intrinsic.residual(pose, track.second.getX().homogeneous(), obs.second.getCoordinates());
            vecResiduals.push_back(residual.norm());
        }
    }

    if (vecResiduals.empty())
    {
        return;
    }

    BoxStats<double> stats(vecResiduals.begin(), vecResiduals.end());
    mean = stats.mean;
    median = stats.median;
}

}  // namespace sfm
}  // namespace aliceVision
