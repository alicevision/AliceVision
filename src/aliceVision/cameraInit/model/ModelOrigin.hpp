// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <stdexcept>
#include <string>

namespace aliceVision {
namespace cameraInit {

/**
 * @brief Where the camera model comes from.
 */
enum class EModelOrigin
{
    Lcp,
    User,
    GoPro,
    FisheyeFov,
    Default
};

inline std::string EModelOrigin_enumToString(EModelOrigin origin)
{
    switch (origin)
    {
        case EModelOrigin::Lcp:
            return "Lcp";
        case EModelOrigin::User:
            return "User";
        case EModelOrigin::GoPro:
            return "GoPro";
        case EModelOrigin::FisheyeFov:
            return "FisheyeFov";
        case EModelOrigin::Default:
            return "Default";
    }
    throw std::out_of_range("Invalid EModelOrigin enum");
}

}  // namespace cameraInit
}  // namespace aliceVision
