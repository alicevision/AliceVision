// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/cameraInit/IntrinsicBuilder.hpp>
#include <aliceVision/cameraInit/GroupingKey.hpp>
#include <aliceVision/cameraInit/sensor/SensorSources.hpp>
#include <aliceVision/cameraInit/focal/FocalSources.hpp>
#include <aliceVision/cameraInit/lens/LensSources.hpp>
#include <aliceVision/cameraInit/model/ModelSources.hpp>
#include <aliceVision/cameraInit/distortion/DistortionSources.hpp>
#include <aliceVision/cameraInit/serial/SerialSources.hpp>
#include <aliceVision/camera/IntrinsicBase.hpp>
#include <aliceVision/sfmData/View.hpp>
#include <aliceVision/types.hpp>

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace aliceVision {
namespace cameraInit {

/**
 * @brief Result of the intrinsic initialization of one view.
 */
struct IntrinsicResult
{
    std::shared_ptr<camera::IntrinsicBase> intrinsic;
    IndexT key = UndefinedIndexT;
    ESensorOrigin sensorOrigin = ESensorOrigin::Default;
    std::optional<EFocalOrigin> focalOrigin;
    std::optional<LensParam> lensProfile;
    ESerialOrigin serialOrigin = ESerialOrigin::Fallback;
    bool existingKept = false;
};

/**
 * @brief Runs the resolvers of each value in a fixed order and builds the intrinsic of a view.
 * Created by PipelineFactory.
 */
class IntrinsicPipeline
{
  public:
    IntrinsicPipeline(IntrinsicPipeline&&) = default;
    IntrinsicPipeline& operator=(IntrinsicPipeline&&) = default;

    IntrinsicResult run(const sfmData::View& view) const;

    /// One line per resolver: "Sensor: [SensorFromDatabase, ...]"
    std::vector<std::string> describe() const;

  private:
    friend class PipelineFactory;

    IntrinsicPipeline() = default;

    SensorResolver _sensor;
    FocalResolver _focal;
    std::unique_ptr<LcpProvider> _lcpProvider;  // outlives the LCP sources
    std::unique_ptr<LensResolver> _lens;        // null without LCP database
    ModelResolver _model;
    DistortionResolver _distortion;
    SerialResolver _serial;
    BuilderDefaults _defaults;
};

}  // namespace cameraInit
}  // namespace aliceVision
