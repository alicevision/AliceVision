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
 * @brief Where the serial number comes from.
 */
enum class ESerialOrigin
{
    BodyLens,
    Fallback
};

inline std::string ESerialOrigin_enumToString(ESerialOrigin origin)
{
    switch (origin)
    {
        case ESerialOrigin::BodyLens:
            return "BodyLens";
        case ESerialOrigin::Fallback:
            return "Fallback";
    }
    throw std::out_of_range("Invalid ESerialOrigin enum");
}

}  // namespace cameraInit
}  // namespace aliceVision
