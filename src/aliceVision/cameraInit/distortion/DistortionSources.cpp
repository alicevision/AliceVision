// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "DistortionSources.hpp"

namespace aliceVision {
namespace cameraInit {

std::optional<Resolved<std::vector<double>, EDistortionOrigin>> DistortionFromLcp::provide(const sfmData::View& view,
                                                                                           const ModelChoice& model,
                                                                                           const LensParam* const& lens) const
{
    if (lens == nullptr || lens->isEmpty() || view.getImage().getMetadataMake() == "Custom")
    {
        return std::nullopt;
    }
    if (model.type != camera::EINTRINSIC::PINHOLE_CAMERA)
    {
        return std::nullopt;
    }
    switch (model.distortion)
    {
        case camera::EDISTORTION::DISTORTION_FISHEYE:
            return Resolved<std::vector<double>, EDistortionOrigin>{
              {lens->fisheyeParams.RadialDistortParam1, lens->fisheyeParams.RadialDistortParam2, 0.0, 0.0}, EDistortionOrigin::Lcp};
        case camera::EDISTORTION::DISTORTION_RADIALK3:
            return Resolved<std::vector<double>, EDistortionOrigin>{
              {lens->perspParams.RadialDistortParam1, lens->perspParams.RadialDistortParam2, lens->perspParams.RadialDistortParam3},
              EDistortionOrigin::Lcp};
        default:
            return std::nullopt;
    }
}

std::optional<Resolved<std::vector<double>, EDistortionOrigin>> DistortionGoPro::provide(const sfmData::View& view,
                                                                                         const ModelChoice& model,
                                                                                         const LensParam* const&) const
{
    if (view.getImage().getMetadataMake() != "GoPro" || model.type != camera::EINTRINSIC::PINHOLE_CAMERA)
    {
        return std::nullopt;
    }
    switch (model.distortion)
    {
        case camera::EDISTORTION::DISTORTION_FISHEYE:
            return Resolved<std::vector<double>, EDistortionOrigin>{{0.0524, 0.0094, -0.0037, -0.0004}, EDistortionOrigin::GoPro};
        case camera::EDISTORTION::DISTORTION_FISHEYE1:
            return Resolved<std::vector<double>, EDistortionOrigin>{{1.04}, EDistortionOrigin::GoPro};
        default:
            return std::nullopt;
    }
}

std::optional<Resolved<std::vector<double>, EDistortionOrigin>> DistortionZero::provide(const sfmData::View&,
                                                                                        const ModelChoice&,
                                                                                        const LensParam* const&) const
{ return Resolved<std::vector<double>, EDistortionOrigin>{{}, EDistortionOrigin::None}; }

}  // namespace cameraInit
}  // namespace aliceVision
