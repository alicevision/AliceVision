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
 * @brief Where the distortion parameters come from.
 */
enum class EDistortionOrigin
{
    Lcp,
    GoPro,
    None
};

inline std::string EDistortionOrigin_enumToString(EDistortionOrigin origin)
{
    switch (origin)
    {
        case EDistortionOrigin::Lcp:
            return "Lcp";
        case EDistortionOrigin::GoPro:
            return "GoPro";
        case EDistortionOrigin::None:
            return "None";
    }
    throw std::out_of_range("Invalid EDistortionOrigin enum");
}

}  // namespace cameraInit
}  // namespace aliceVision
