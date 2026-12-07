// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "SerialSources.hpp"

#include <filesystem>

namespace aliceVision {
namespace cameraInit {

namespace fs = std::filesystem;

std::optional<Resolved<std::string, ESerialOrigin>> SerialBodyLens::provide(const sfmData::View& view) const
{
    const std::string& body = view.getImage().getMetadataBodySerialNumber();
    const std::string& lens = view.getImage().getMetadataLensSerialNumber();
    if (body.empty() && lens.empty())
    {
        return std::nullopt;
    }
    return Resolved<std::string, ESerialOrigin>{body + "_" + lens, ESerialOrigin::BodyLens};
}

std::optional<Resolved<std::string, ESerialOrigin>> SerialFallback::provide(const sfmData::View& view) const
{
    std::string serial;
    if (_strategy == EGroupCameraFallback::FOLDER)
    {
        serial = fs::path(view.getImage().getImagePath()).parent_path().string();
    }
    else if (_strategy == EGroupCameraFallback::IMAGE)
    {
        serial = view.getImage().getImagePath();
    }

    const std::string& make = view.getImage().getMetadataMake();
    const std::string& model = view.getImage().getMetadataModel();
    if (!make.empty() || !model.empty())
    {
        serial += "_" + make + "_" + model;
    }

    if (view.isPartOfRig())
    {
        serial += "_rig_" + std::to_string(view.getRigId()) + "_" + std::to_string(view.getSubPoseId());
    }

    return Resolved<std::string, ESerialOrigin>{serial, ESerialOrigin::Fallback};
}

}  // namespace cameraInit
}  // namespace aliceVision
