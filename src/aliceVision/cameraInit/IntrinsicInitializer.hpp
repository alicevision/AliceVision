// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/cameraInit/IntrinsicPipeline.hpp>
#include <aliceVision/cameraInit/PipelineFactory.hpp>
#include <aliceVision/sfmData/SfMData.hpp>
#include <aliceVision/sfmData/View.hpp>

#include <vector>

namespace aliceVision {
namespace cameraInit {

/**
 * @brief Per-view entry point of the intrinsic initialization of cameraInit.
 */
class IntrinsicInitializer
{
  public:
    IntrinsicInitializer(const Options& options, const Databases& databases);

    /**
     * @brief Initialize the intrinsic of a view. Does not modify the SfMData.
     * Keeps an existing intrinsic with a focal length > 0 untouched (existingKept). Otherwise builds one with the pipeline,
     * adds the sensor width and the LCP vignetting / chromatic aberration metadata to the view and sets the view intrinsic id
     * (the existing one if defined, else the grouping key).
     * Thread-safe: called from cameraInit's OMP loop; the SfMData intrinsics are only read during that loop.
     */
    IntrinsicResult initialize(sfmData::View& view, const sfmData::SfMData& sfmData) const;

    /**
     * @brief Insert the rebuilt intrinsics in the SfMData. Called once, serially, after all the views are initialized.
     * Index i of the views and of the results is the same view; the views are processed in that order.
     * For each id targeted by a non-kept result (the view intrinsic id), the first view in that order sets the stored intrinsic:
     * - no intrinsic under that id: it is inserted;
     * - an input intrinsic without focal length (focal <= 0): it is replaced;
     * - an input intrinsic with a focal length: it is never replaced, the view adopts it
     *   (a rebuilt key colliding with an id loaded from the sfm, as the former hashValue behaviour).
     * Later views targeting the same id share the stored intrinsic.
     */
    static void insertIntrinsics(sfmData::SfMData& sfmData,
                                 const std::vector<const sfmData::View*>& views,
                                 const std::vector<IntrinsicResult>& results);

  private:
    IntrinsicPipeline _pipeline;
};

}  // namespace cameraInit
}  // namespace aliceVision
