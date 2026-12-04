// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/cameraInit/PipelineFactory.hpp>

namespace aliceVision {
namespace cameraInit {

IntrinsicPipeline PipelineFactory::createIntrinsicPipeline(const Options& options, const Databases& databases)
{
    IntrinsicPipeline p;
    const bool hasLcp = databases.lcp != nullptr && !databases.lcp->empty();

    // Sensor
    if (options.providedSensorWidth > 0)
    {
        p._sensor.add(std::make_unique<SensorProvided>(options.providedSensorWidth));
    }
    if (databases.sensors != nullptr && !databases.sensors->empty())
    {
        p._sensor.add(std::make_unique<SensorFromDatabase>(*databases.sensors));
    }
    p._sensor.add(std::make_unique<SensorSonyEffective>());
    p._sensor.add(std::make_unique<SensorFrom35mmWithFocal>());
    p._sensor.add(std::make_unique<SensorFullFrameGuess>());
    p._sensor.add(std::make_unique<SensorDefault36>());

    // Focal
    if (options.providedFocalMm > 0)
    {
        p._focal.add(std::make_unique<FocalProvided>(options.providedFocalMm));
    }
    p._focal.add(std::make_unique<FocalFromExif>());
    p._focal.add(std::make_unique<FocalFrom35mm>());
    if (options.defaultFieldOfView > 0)
    {
        p._focal.add(std::make_unique<FocalFromUserFov>(options.defaultFieldOfView));
    }
    if (options.defaultFocalLength > 0)
    {
        p._focal.add(std::make_unique<FocalFromUserFocal>(options.defaultFocalLength));
    }

    // Lens
    if (hasLcp)
    {
        p._lcpProvider = std::make_unique<LcpProvider>(*databases.lcp);
        p._lens = std::make_unique<LensResolver>();
        p._lens->add(std::make_unique<LensFromLcp>(*p._lcpProvider));
    }

    // Model
    if (hasLcp)
    {
        p._model.add(std::make_unique<ModelFromLcp>());
    }
    if (options.defaultCameraModel != camera::EINTRINSIC::UNKNOWN)
    {
        p._model.add(std::make_unique<ModelUserDefault>(options.defaultCameraModel, options.defaultDistortionModel));
    }
    p._model.add(std::make_unique<ModelGoPro>());
    if (options.defaultFieldOfView > 100.0)
    {
        p._model.add(std::make_unique<ModelFisheyeFov>(options.defaultFieldOfView));
    }
    p._model.add(std::make_unique<ModelPinholeRadialK3>());

    // Distortion (GoPro first, as in the former viewIO)
    p._distortion.add(std::make_unique<DistortionGoPro>());
    if (hasLcp)
    {
        p._distortion.add(std::make_unique<DistortionFromLcp>());
    }
    p._distortion.add(std::make_unique<DistortionZero>());

    // Serial
    p._serial.add(std::make_unique<SerialBodyLens>());
    p._serial.add(std::make_unique<SerialFallback>(options.groupCameraFallback));

    p._defaults.focalRatio = options.defaultFocalRatio;
    p._defaults.offsetX = options.defaultOffsetX;
    p._defaults.offsetY = options.defaultOffsetY;
    p._defaults.providedInitMode = options.providedInitMode;
    return p;
}

}  // namespace cameraInit
}  // namespace aliceVision
