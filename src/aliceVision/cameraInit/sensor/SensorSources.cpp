// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "SensorSources.hpp"

#include <aliceVision/sensorDB/parseDatabase.hpp>

#include <algorithm>
#include <cmath>

namespace aliceVision {
namespace cameraInit {

namespace {

const double diag24x36 = std::sqrt(36.0 * 36.0 + 24.0 * 24.0);

/// width of a sensor with the given diagonal and image ratio (width is the long side)
double widthFromDiagonal(double diagonal, double ratio) { return diagonal / std::sqrt(1.0 + 1.0 / (ratio * ratio)); }

}  // namespace

double imageRatio(const sfmData::View& view)
{
    const double w = static_cast<double>(view.getImage().getWidth());
    const double h = static_cast<double>(view.getImage().getHeight());
    if (w <= 0.0 || h <= 0.0)
    {
        return 1.5;
    }
    return std::max(w, h) / std::min(w, h);
}

SensorSize finalizeSensor(const SensorSize& sensor, const sfmData::View& view)
{
    SensorSize result = sensor;
    if (!result.height.has_value())
    {
        result.height = result.width / imageRatio(view);
    }
    return result;
}

std::optional<Resolved<SensorSize, ESensorOrigin>> SensorProvided::provide(const sfmData::View&) const
{ return Resolved<SensorSize, ESensorOrigin>{SensorSize{_widthMm, std::nullopt}, ESensorOrigin::Provided}; }

std::optional<Resolved<SensorSize, ESensorOrigin>> SensorFromDatabase::provide(const sfmData::View& view) const
{
    const std::string& make = view.getImage().getMetadataMake();
    const std::string& model = view.getImage().getMetadataModel();
    if (make.empty() && model.empty())
    {
        return std::nullopt;
    }

    sensorDB::Datasheet ds;
    if (!sensorDB::getInfo(make, model, _database, ds) || ds._sensorWidth <= 0.0)
    {
        return std::nullopt;
    }

    const bool exact = (ds._model == model) || (ds._model == make + " " + model);
    return Resolved<SensorSize, ESensorOrigin>{SensorSize{ds._sensorWidth, std::nullopt},
                                               exact ? ESensorOrigin::Database : ESensorOrigin::DatabaseApprox};
}

std::optional<Resolved<SensorSize, ESensorOrigin>> SensorSonyEffective::provide(const sfmData::View& view) const
{
    const double widthUm = view.getImage().getMetadataSensorEffectiveWidth();
    if (widthUm <= 0.0)
    {
        return std::nullopt;
    }

    SensorSize size{widthUm / 1000.0, std::nullopt};
    const double heightUm = view.getImage().getMetadataSensorEffectiveHeight();
    if (heightUm > 0.0)
    {
        size.height = heightUm / 1000.0;
    }
    return Resolved<SensorSize, ESensorOrigin>{size, ESensorOrigin::SonyEffective};
}

std::optional<Resolved<SensorSize, ESensorOrigin>> SensorFrom35mmWithFocal::provide(const sfmData::View& view) const
{
    const double focal = view.getImage().getMetadataFocalLength();
    const double focal35 = view.getImage().getMetadataFocalLengthIn35mm();
    if (focal <= 0.0 || focal35 <= 0.0)
    {
        return std::nullopt;
    }

    const double diagonal = focal * diag24x36 / focal35;
    return Resolved<SensorSize, ESensorOrigin>{SensorSize{widthFromDiagonal(diagonal, imageRatio(view)), std::nullopt}, ESensorOrigin::Exif35mm};
}

std::optional<Resolved<SensorSize, ESensorOrigin>> SensorFullFrameGuess::provide(const sfmData::View& view) const
{
    if (view.getImage().getMetadataFocalLengthIn35mm() <= 0.0)
    {
        return std::nullopt;
    }
    return Resolved<SensorSize, ESensorOrigin>{SensorSize{widthFromDiagonal(diag24x36, imageRatio(view)), std::nullopt},
                                               ESensorOrigin::FullFrameGuess};
}

std::optional<Resolved<SensorSize, ESensorOrigin>> SensorDefault36::provide(const sfmData::View&) const
{ return Resolved<SensorSize, ESensorOrigin>{SensorSize{36.0, std::nullopt}, ESensorOrigin::Default}; }

}  // namespace cameraInit
}  // namespace aliceVision
