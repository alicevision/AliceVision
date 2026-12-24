// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/cameraInit/IntrinsicPipeline.hpp>

#include <sstream>

namespace aliceVision {
namespace cameraInit {

namespace {

std::string describeList(const std::string& label, const std::vector<std::string>& names)
{
    std::ostringstream ss;
    ss << label << ": [";
    for (std::size_t i = 0; i < names.size(); ++i)
    {
        ss << (i ? ", " : "") << names[i];
    }
    ss << "]";
    return ss.str();
}

}  // namespace

IntrinsicResult IntrinsicPipeline::run(const sfmData::View& view) const
{
    const auto sensor = _sensor.resolve(view);
    const SensorSize finalSensor = finalizeSensor(sensor->value, view);

    const auto focal = _focal.resolve(view, finalSensor);

    // The lens profile is evaluated at a focal length read from the image (or provided), never at a user default.
    std::optional<double> focalMm;
    if (focal && (focal->origin == EFocalOrigin::Provided || focal->origin == EFocalOrigin::Exif || focal->origin == EFocalOrigin::Exif35mm))
    {
        focalMm = focal->value;
    }
    std::optional<Resolved<LensParam, ELensOrigin>> lens;
    if (_lens)
    {
        lens = _lens->resolve(view, focalMm);
    }
    const LensParam* lensPtr = lens ? &lens->value : nullptr;

    const auto model = _model.resolve(view, lensPtr);
    const auto distortion = _distortion.resolve(view, model->value, lensPtr);
    const auto serial = _serial.resolve(view);

    std::optional<EFocalOrigin> focalOrigin;
    if (focal)
    {
        focalOrigin = focal->origin;
    }

    const camera::EInitMode mode = initMode(sensor->origin, focal, _defaults);
    IntrinsicResult result;
    result.intrinsic = buildIntrinsic(view, finalSensor, mode, focal, model->value, *distortion, serial->value, _defaults);
    result.key = groupingKey(view, finalSensor, focal, model->value, distortion->value, serial->value, mode, _defaults);
    result.sensorOrigin = sensor->origin;
    result.focalOrigin = focalOrigin;
    if (lens)
    {
        result.lensProfile = lens->value;
    }
    result.serialOrigin = serial->origin;
    return result;
}

std::vector<std::string> IntrinsicPipeline::describe() const
{
    std::vector<std::string> lines;
    lines.push_back(describeList("Sensor", _sensor.sourceNames()));
    lines.push_back(describeList("Focal", _focal.sourceNames()));
    if (_lens)
    {
        lines.push_back(describeList("Lens", _lens->sourceNames()));
    }
    lines.push_back(describeList("Model", _model.sourceNames()));
    lines.push_back(describeList("Distortion", _distortion.sourceNames()));
    lines.push_back(describeList("Serial", _serial.sourceNames()));
    return lines;
}

}  // namespace cameraInit
}  // namespace aliceVision
