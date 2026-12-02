// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/cameraInit/Resolver.hpp>
#include <aliceVision/cameraInit/lens/LensOrigin.hpp>
#include <aliceVision/lensCorrectionProfile/lcp.hpp>

#include <mutex>
#include <optional>

namespace aliceVision {
namespace cameraInit {

/// A lens profile source; the argument is the focal length in mm (empty when unresolved).
using LensSource = Source<LensParam, ELensOrigin, std::optional<double>>;
using LensResolver = Resolver<LensParam, ELensOrigin, std::optional<double>>;

/// True if the profile holds usable vignetting parameters (written to the view metadata and counted by the report).
inline bool hasVignettingProfile(const LensParam& lensParam) { return lensParam.hasVignetteParams() && !lensParam.vignParams.isEmpty; }

/// True if the profile holds usable chromatic aberration parameters (written to the view metadata and counted by the report).
inline bool hasChromaticProfile(const LensParam& lensParam) { return lensParam.hasChromaticParams() && !lensParam.ChromaticGreenParams.isEmpty; }

/**
 * @brief Finds and evaluates the LCP profile of a view. Thread safe: the database is accessed under a lock.
 */
class LcpProvider
{
  public:
    explicit LcpProvider(LCPdatabase& database)
      : _database(database)
    {}

    /// @return the evaluated lens parameters, or nullopt when no usable profile is found
    std::optional<LensParam> evaluate(const sfmData::View& view, double focalMm) const;

  private:
    LCPdatabase& _database;
    mutable std::mutex _mutex;
};

/// Lens parameters from the LCP database.
class LensFromLcp : public LensSource
{
  public:
    explicit LensFromLcp(LcpProvider& provider)
      : _provider(provider)
    {}
    std::optional<Resolved<LensParam, ELensOrigin>> provide(const sfmData::View& view, const std::optional<double>& focalMm) const override;
    std::string name() const override { return "LensFromLcp"; }

  private:
    LcpProvider& _provider;
};

}  // namespace cameraInit
}  // namespace aliceVision
