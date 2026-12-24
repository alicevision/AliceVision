// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/cameraInit/Resolver.hpp>
#include <aliceVision/cameraInit/model/ModelChoice.hpp>
#include <aliceVision/cameraInit/model/ModelOrigin.hpp>
#include <aliceVision/lensCorrectionProfile/lcp.hpp>

namespace aliceVision {
namespace cameraInit {

/// A camera model source; the argument is the lens profile (nullptr: no profile).
using ModelSource = Source<ModelChoice, EModelOrigin, const LensParam*>;
using ModelResolver = Resolver<ModelChoice, EModelOrigin, const LensParam*>;

/// Model deduced from the lens profile.
class ModelFromLcp : public ModelSource
{
  public:
    std::optional<Resolved<ModelChoice, EModelOrigin>> provide(const sfmData::View& view, const LensParam* const& lens) const override;
    std::string name() const override { return "ModelFromLcp"; }
};

/// Model given by the user.
class ModelUserDefault : public ModelSource
{
  public:
    ModelUserDefault(camera::EINTRINSIC type, camera::EDISTORTION distortion)
      : _choice{type, distortion}
    {}
    std::optional<Resolved<ModelChoice, EModelOrigin>> provide(const sfmData::View& view, const LensParam* const& lens) const override;
    std::string name() const override { return "ModelUserDefault"; }

  private:
    ModelChoice _choice;
};

/// Fisheye model for GoPro cameras (make "GoPro"), whatever the lens mode: the GoPro distortion preset applies to it.
class ModelGoPro : public ModelSource
{
  public:
    std::optional<Resolved<ModelChoice, EModelOrigin>> provide(const sfmData::View& view, const LensParam* const& lens) const override;
    std::string name() const override { return "ModelGoPro"; }
};

/// Fisheye model when the user default field of view (degrees) is above 100.
class ModelFisheyeFov : public ModelSource
{
  public:
    explicit ModelFisheyeFov(double fovDeg)
      : _fovDeg(fovDeg)
    {}
    std::optional<Resolved<ModelChoice, EModelOrigin>> provide(const sfmData::View& view, const LensParam* const& lens) const override;
    std::string name() const override { return "ModelFisheyeFov"; }

  private:
    double _fovDeg;
};

/// Pinhole with radial K3 distortion.
class ModelPinholeRadialK3 : public ModelSource
{
  public:
    std::optional<Resolved<ModelChoice, EModelOrigin>> provide(const sfmData::View& view, const LensParam* const& lens) const override;
    std::string name() const override { return "ModelPinholeRadialK3"; }
};

}  // namespace cameraInit
}  // namespace aliceVision
