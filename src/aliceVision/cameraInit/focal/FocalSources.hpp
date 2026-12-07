// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/cameraInit/Resolver.hpp>
#include <aliceVision/cameraInit/focal/FocalOrigin.hpp>
#include <aliceVision/cameraInit/sensor/SensorSize.hpp>

namespace aliceVision {
namespace cameraInit {

/// A focal length source (mm); it receives the finalized sensor size (height set).
using FocalSource = Source<double, EFocalOrigin, SensorSize>;
using FocalResolver = Resolver<double, EFocalOrigin, SensorSize>;

/// Focal length provided by the caller.
class FocalProvided : public FocalSource
{
  public:
    explicit FocalProvided(double focalMm)
      : _focalMm(focalMm)
    {}
    std::optional<Resolved<double, EFocalOrigin>> provide(const sfmData::View& view, const SensorSize& sensor) const override;
    std::string name() const override { return "FocalProvided"; }

  private:
    double _focalMm;
};

/// Focal length from the EXIF metadata.
class FocalFromExif : public FocalSource
{
  public:
    std::optional<Resolved<double, EFocalOrigin>> provide(const sfmData::View& view, const SensorSize& sensor) const override;
    std::string name() const override { return "FocalFromExif"; }
};

/// Focal length from the 35mm equivalent and the sensor diagonal.
class FocalFrom35mm : public FocalSource
{
  public:
    std::optional<Resolved<double, EFocalOrigin>> provide(const sfmData::View& view, const SensorSize& sensor) const override;
    std::string name() const override { return "FocalFrom35mm"; }
};

/// Focal length from a user default horizontal field of view (degrees).
class FocalFromUserFov : public FocalSource
{
  public:
    explicit FocalFromUserFov(double fovDeg)
      : _fovDeg(fovDeg)
    {}
    std::optional<Resolved<double, EFocalOrigin>> provide(const sfmData::View& view, const SensorSize& sensor) const override;
    std::string name() const override { return "FocalFromUserFov"; }

  private:
    double _fovDeg;
};

/// User default focal length (mm).
class FocalFromUserFocal : public FocalSource
{
  public:
    explicit FocalFromUserFocal(double focalMm)
      : _focalMm(focalMm)
    {}
    std::optional<Resolved<double, EFocalOrigin>> provide(const sfmData::View& view, const SensorSize& sensor) const override;
    std::string name() const override { return "FocalFromUserFocal"; }

  private:
    double _focalMm;
};

}  // namespace cameraInit
}  // namespace aliceVision
