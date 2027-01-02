// This file is part of the AliceVision project.
// Copyright (c) 2020 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/sfmData/SfMData.hpp>
#include <aliceVision/types.hpp>

#include <set>

namespace aliceVision {
namespace sfm {

/**
 * @brief Compute histogram of residual values between landmarks and features in all the views specified
 * @param[in] sfmData : scene containing the features and the landmarks
 * @param[in] specificViews: Limit stats to specific views. If empty, compute stats for all views.
 * @param[out] mean : mean of residuals
 * @param[out] median : median of residuals
 */
void computeResidualsMeanMedian(const sfmData::SfMData& sfmData,
                            double & mean,
                            double & median,
                            const std::set<IndexT>& specificViews = std::set<IndexT>());

}  // namespace sfm
}  // namespace aliceVision
