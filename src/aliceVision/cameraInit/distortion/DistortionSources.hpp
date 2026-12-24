// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/cameraInit/Resolver.hpp>
#include <aliceVision/cameraInit/distortion/DistortionOrigin.hpp>
#include <aliceVision/cameraInit/model/ModelChoice.hpp>
#include <aliceVision/lensCorrectionProfile/lcp.hpp>

#include <vector>

namespace aliceVision {
namespace cameraInit {

/// A distortion parameters source (empty vector means zeros); it receives the model and the lens profile.
using DistortionSource = Source<std::vector<double>, EDistortionOrigin, ModelChoice, const LensParam*>;
using DistortionResolver = Resolver<std::vector<double>, EDistortionOrigin, ModelChoice, const LensParam*>;

/// Distortion parameters from the lens profile (skipped for the "Custom" make).
class DistortionFromLcp : public DistortionSource
{
  public:
    std::optional<Resolved<std::vector<double>, EDistortionOrigin>> provide(const sfmData::View& view,
                                                                            const ModelChoice& model,
                                                                            const LensParam* const& lens) const override;
    std::string name() const override { return "DistortionFromLcp"; }
};

/// Known GoPro distortion parameters.
class DistortionGoPro : public DistortionSource
{
  public:
    std::optional<Resolved<std::vector<double>, EDistortionOrigin>> provide(const sfmData::View& view,
                                                                            const ModelChoice& model,
                                                                            const LensParam* const& lens) const override;
    std::string name() const override { return "DistortionGoPro"; }
};

/// Zero distortion.
class DistortionZero : public DistortionSource
{
  public:
    std::optional<Resolved<std::vector<double>, EDistortionOrigin>> provide(const sfmData::View& view,
                                                                            const ModelChoice& model,
                                                                            const LensParam* const& lens) const override;
    std::string name() const override { return "DistortionZero"; }
};

}  // namespace cameraInit
}  // namespace aliceVision
