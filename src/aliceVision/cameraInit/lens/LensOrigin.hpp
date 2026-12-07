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
 * @brief Where the lens profile comes from (only the LCP database).
 */
enum class ELensOrigin
{
    Lcp
};

inline std::string ELensOrigin_enumToString(ELensOrigin origin)
{
    switch (origin)
    {
        case ELensOrigin::Lcp:
            return "Lcp";
    }
    throw std::out_of_range("Invalid ELensOrigin enum");
}

}  // namespace cameraInit
}  // namespace aliceVision
