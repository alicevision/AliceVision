// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/cameraInit/Resolver.hpp>
#include <aliceVision/cameraInit/sensor/SensorOrigin.hpp>
#include <aliceVision/cameraInit/sensor/SensorSize.hpp>
#include <aliceVision/sensorDB/Datasheet.hpp>

#include <optional>
#include <vector>

namespace aliceVision {
namespace cameraInit {

using SensorSource = Source<SensorSize, ESensorOrigin>;
using SensorResolver = Resolver<SensorSize, ESensorOrigin>;

/**
 * @brief Image ratio max/min of the view size, 1.5 when width or height is 0.
 */
double imageRatio(const sfmData::View& view);

/**
 * @brief Fill the height with width / imageRatio when it is missing.
 */
SensorSize finalizeSensor(const SensorSize& sensor, const sfmData::View& view);

/// Sensor width provided by the caller (e.g. KeyframeSelector).
class SensorProvided : public SensorSource
{
  public:
    explicit SensorProvided(double widthMm)
      : _widthMm(widthMm)
    {}
    std::optional<Resolved<SensorSize, ESensorOrigin>> provide(const sfmData::View& view) const override;
    std::string name() const override { return "SensorProvided"; }

  private:
    double _widthMm;
};

/// Sensor width from the sensor database (make / model).
class SensorFromDatabase : public SensorSource
{
  public:
    explicit SensorFromDatabase(const std::vector<sensorDB::Datasheet>& database)
      : _database(database)
    {}
    std::optional<Resolved<SensorSize, ESensorOrigin>> provide(const sfmData::View& view) const override;
    std::string name() const override { return "SensorFromDatabase"; }

  private:
    std::vector<sensorDB::Datasheet> _database;
};

/// Sony effective sensor size (metadata in micrometers).
class SensorSonyEffective : public SensorSource
{
  public:
    std::optional<Resolved<SensorSize, ESensorOrigin>> provide(const sfmData::View& view) const override;
    std::string name() const override { return "SensorSonyEffective"; }
};

/// Sensor width from the EXIF focal length and its 35mm equivalent.
class SensorFrom35mmWithFocal : public SensorSource
{
  public:
    std::optional<Resolved<SensorSize, ESensorOrigin>> provide(const sfmData::View& view) const override;
    std::string name() const override { return "SensorFrom35mmWithFocal"; }
};

/// Full frame guess from the 35mm equivalent focal length only.
class SensorFullFrameGuess : public SensorSource
{
  public:
    std::optional<Resolved<SensorSize, ESensorOrigin>> provide(const sfmData::View& view) const override;
    std::string name() const override { return "SensorFullFrameGuess"; }
};

/// Last resort: 36mm.
class SensorDefault36 : public SensorSource
{
  public:
    std::optional<Resolved<SensorSize, ESensorOrigin>> provide(const sfmData::View& view) const override;
    std::string name() const override { return "SensorDefault36"; }
};

}  // namespace cameraInit
}  // namespace aliceVision
