// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "ModelSources.hpp"

namespace aliceVision {
namespace cameraInit {

std::optional<Resolved<ModelChoice, EModelOrigin>> ModelFromLcp::provide(const sfmData::View&, const LensParam* const& lens) const
{
    if (lens == nullptr || lens->isEmpty())
    {
        return std::nullopt;
    }
    return Resolved<ModelChoice, EModelOrigin>{
      {camera::EINTRINSIC::PINHOLE_CAMERA, lens->isFisheye() ? camera::EDISTORTION::DISTORTION_FISHEYE : camera::EDISTORTION::DISTORTION_RADIALK3},
      EModelOrigin::Lcp};
}

std::optional<Resolved<ModelChoice, EModelOrigin>> ModelUserDefault::provide(const sfmData::View&, const LensParam* const&) const
{ return Resolved<ModelChoice, EModelOrigin>{_choice, EModelOrigin::User}; }

std::optional<Resolved<ModelChoice, EModelOrigin>> ModelGoPro::provide(const sfmData::View& view, const LensParam* const&) const
{
    if (view.getImage().getMetadataMake() != "GoPro")
    {
        return std::nullopt;
    }
    return Resolved<ModelChoice, EModelOrigin>{{camera::EINTRINSIC::PINHOLE_CAMERA, camera::EDISTORTION::DISTORTION_FISHEYE}, EModelOrigin::GoPro};
}

std::optional<Resolved<ModelChoice, EModelOrigin>> ModelFisheyeFov::provide(const sfmData::View&, const LensParam* const&) const
{
    if (_fovDeg <= 100.0)
    {
        return std::nullopt;
    }
    return Resolved<ModelChoice, EModelOrigin>{{camera::EINTRINSIC::PINHOLE_CAMERA, camera::EDISTORTION::DISTORTION_FISHEYE},
                                               EModelOrigin::FisheyeFov};
}

std::optional<Resolved<ModelChoice, EModelOrigin>> ModelPinholeRadialK3::provide(const sfmData::View&, const LensParam* const&) const
{ return Resolved<ModelChoice, EModelOrigin>{{camera::EINTRINSIC::PINHOLE_CAMERA, camera::EDISTORTION::DISTORTION_RADIALK3}, EModelOrigin::Default}; }

}  // namespace cameraInit
}  // namespace aliceVision
