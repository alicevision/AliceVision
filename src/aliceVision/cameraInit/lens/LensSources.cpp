// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "LensSources.hpp"

#include <cmath>

namespace aliceVision {
namespace cameraInit {

std::optional<LensParam> LcpProvider::evaluate(const sfmData::View& view, double focalMm) const
{
    std::lock_guard<std::mutex> lock(_mutex);

    const sfmData::ImageInfo& image = view.getImage();

    LCPinfo* lcp = nullptr;
    if (_database.size() == 1)
    {
        lcp = _database.retrieveLCP();
    }
    else if (!_database.empty())
    {
        const std::string& make = image.getMetadataMake();
        const std::string& model = image.getMetadataModel();
        const std::string& lensModel = image.getMetadataLensModel();
        const int lensID = image.getMetadataLensID();
        if (!make.empty() && !lensModel.empty())
        {
            lcp = _database.findLCP(make, model, lensModel, lensID > 0 ? lensID : -1, 1);
        }
    }

    if (lcp == nullptr || lcp->isEmpty())
    {
        return std::nullopt;
    }

    const float focal = static_cast<float>(focalMm);
    const float fNumber = static_cast<float>(image.getMetadataFNumber());

    LensParam lensParam;
    lcp->getDistortionParams(focal, 0.f, lensParam);
    if (fNumber > 0.f)
    {
        lcp->getVignettingParams(focal, 2.f * std::log(fNumber) / std::log(2.f), lensParam);
    }
    lcp->getChromaticParams(focal, 0.f, lensParam);

    if (lensParam.isEmpty() && !hasVignettingProfile(lensParam) && !hasChromaticProfile(lensParam))
    {
        return std::nullopt;
    }
    return lensParam;
}

std::optional<Resolved<LensParam, ELensOrigin>> LensFromLcp::provide(const sfmData::View& view, const std::optional<double>& focalMm) const
{
    if (!focalMm.has_value())
    {
        return std::nullopt;
    }
    auto lensParam = _provider.evaluate(view, *focalMm);
    if (!lensParam.has_value())
    {
        return std::nullopt;
    }
    return Resolved<LensParam, ELensOrigin>{std::move(*lensParam), ELensOrigin::Lcp};
}

}  // namespace cameraInit
}  // namespace aliceVision
