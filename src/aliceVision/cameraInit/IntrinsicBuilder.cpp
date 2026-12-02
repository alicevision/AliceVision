// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/cameraInit/IntrinsicBuilder.hpp>
#include <aliceVision/camera/camera.hpp>
#include <aliceVision/camera/IntrinsicScaleOffsetDisto.hpp>

#include <algorithm>

namespace aliceVision {
namespace cameraInit {

double pixelAspectRatio(const sfmData::View& view, const BuilderDefaults& defaults)
{
    const double metadataPar = view.getImage().getMetadataPixelAspectRatio();
    return (metadataPar > 0.0) ? metadataPar : 1.0 / defaults.focalRatio;
}

camera::EInitMode initMode(ESensorOrigin sensorOrigin, const std::optional<Resolved<double, EFocalOrigin>>& focal, const BuilderDefaults& defaults)
{
    if (!focal.has_value())
    {
        return camera::EInitMode::UNKNOWN;
    }

    if (sensorOrigin == ESensorOrigin::Provided && focal->origin == EFocalOrigin::Provided)
    {
        return defaults.providedInitMode;
    }

    const bool focalFromExif = focal->origin == EFocalOrigin::Exif || focal->origin == EFocalOrigin::Exif35mm;
    const bool sensorTrusted = sensorOrigin != ESensorOrigin::Default;
    if (focalFromExif && sensorTrusted)
    {
        return camera::EInitMode::ESTIMATED;
    }

    return camera::EInitMode::UNKNOWN;
}

std::shared_ptr<camera::IntrinsicBase> buildIntrinsic(const sfmData::View& view,
                                                      const SensorSize& sensor,
                                                      camera::EInitMode initMode,
                                                      const std::optional<Resolved<double, EFocalOrigin>>& focalMm,
                                                      const ModelChoice& model,
                                                      const Resolved<std::vector<double>, EDistortionOrigin>& distortion,
                                                      const std::string& serial,
                                                      const BuilderDefaults& defaults)
{
    const sfmData::ImageInfo& image = view.getImage();
    const unsigned int w = static_cast<unsigned int>(image.getWidth());
    const unsigned int h = static_cast<unsigned int>(image.getHeight());

    // The pixel aspect ratio is the vertical size of a pixel over the horizontal one.
    // The focal is given for the vertical dimension, so the horizontal scale is divided by it.
    const double par = pixelAspectRatio(view, defaults);

    double fy = -1.0;
    double fx = -1.0;
    if (focalMm.has_value())
    {
        fy = focalMm->value / sensor.width * static_cast<double>(std::max(w, h));
        fx = fy / par;
    }

    std::shared_ptr<camera::IntrinsicBase> intrinsic = camera::createIntrinsic(
      model.type, model.distortion, camera::EUNDISTORTION::UNDISTORTION_NONE, w, h, fx, fy, defaults.offsetX, defaults.offsetY);

    if (!distortion.value.empty())
    {
        const auto disto = std::dynamic_pointer_cast<camera::IntrinsicScaleOffsetDisto>(intrinsic);
        if (disto)
        {
            disto->setDistortionParams(distortion.value);
        }
    }

    if (focalMm.has_value() && (initMode == camera::EInitMode::ESTIMATED || initMode == camera::EInitMode::CALIBRATED))
    {
        const auto scaleOffset = std::dynamic_pointer_cast<camera::IntrinsicScaleOffset>(intrinsic);
        if (scaleOffset)
        {
            scaleOffset->setInitialScale({fx, fy});
        }
    }

    intrinsic->setInitializationMode(initMode);
    intrinsic->setDistortionInitializationMode(distortion.origin == EDistortionOrigin::None ? camera::EInitMode::NONE : camera::EInitMode::ESTIMATED);
    intrinsic->setSensorWidth(sensor.width);
    if (sensor.height.has_value())
    {
        intrinsic->setSensorHeight(*sensor.height);
    }
    intrinsic->setSerialNumber(serial);

    return intrinsic;
}

}  // namespace cameraInit
}  // namespace aliceVision
