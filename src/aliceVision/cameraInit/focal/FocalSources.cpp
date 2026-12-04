// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "FocalSources.hpp"

#include <aliceVision/numeric/numeric.hpp>

#include <cmath>

namespace aliceVision {
namespace cameraInit {

namespace {

const double diag24x36 = std::sqrt(36.0 * 36.0 + 24.0 * 24.0);

}  // namespace

std::optional<Resolved<double, EFocalOrigin>> FocalProvided::provide(const sfmData::View&, const SensorSize&) const
{ return Resolved<double, EFocalOrigin>{_focalMm, EFocalOrigin::Provided}; }

std::optional<Resolved<double, EFocalOrigin>> FocalFromExif::provide(const sfmData::View& view, const SensorSize&) const
{
    const double focal = view.getImage().getMetadataFocalLength();
    if (focal <= 0.0)
    {
        return std::nullopt;
    }
    return Resolved<double, EFocalOrigin>{focal, EFocalOrigin::Exif};
}

std::optional<Resolved<double, EFocalOrigin>> FocalFrom35mm::provide(const sfmData::View& view, const SensorSize& sensor) const
{
    const double focal35 = view.getImage().getMetadataFocalLengthIn35mm();
    if (focal35 <= 0.0 || !sensor.height.has_value())
    {
        return std::nullopt;
    }
    const double diagonal = std::sqrt(sensor.width * sensor.width + *sensor.height * *sensor.height);
    return Resolved<double, EFocalOrigin>{diagonal * focal35 / diag24x36, EFocalOrigin::Exif35mm};
}

std::optional<Resolved<double, EFocalOrigin>> FocalFromUserFov::provide(const sfmData::View&, const SensorSize& sensor) const
{
    // the pinhole relation only gives a positive focal length for a field of view in ]0, 180[
    if (_fovDeg <= 0.0 || _fovDeg >= 180.0)
    {
        return std::nullopt;
    }
    return Resolved<double, EFocalOrigin>{0.5 / std::tan(0.5 * degreeToRadian(_fovDeg)) * sensor.width, EFocalOrigin::UserFov};
}

std::optional<Resolved<double, EFocalOrigin>> FocalFromUserFocal::provide(const sfmData::View&, const SensorSize&) const
{ return Resolved<double, EFocalOrigin>{_focalMm, EFocalOrigin::UserFocal}; }

}  // namespace cameraInit
}  // namespace aliceVision
