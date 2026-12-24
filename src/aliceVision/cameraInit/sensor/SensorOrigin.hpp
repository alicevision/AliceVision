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
 * @brief Where the sensor size comes from.
 */
enum class ESensorOrigin
{
    Provided,
    Database,
    DatabaseApprox,
    SonyEffective,
    Exif35mm,
    FullFrameGuess,
    Default
};

inline std::string ESensorOrigin_enumToString(ESensorOrigin origin)
{
    switch (origin)
    {
        case ESensorOrigin::Provided:
            return "Provided";
        case ESensorOrigin::Database:
            return "Database";
        case ESensorOrigin::DatabaseApprox:
            return "DatabaseApprox";
        case ESensorOrigin::SonyEffective:
            return "SonyEffective";
        case ESensorOrigin::Exif35mm:
            return "Exif35mm";
        case ESensorOrigin::FullFrameGuess:
            return "FullFrameGuess";
        case ESensorOrigin::Default:
            return "Default";
    }
    throw std::out_of_range("Invalid ESensorOrigin enum");
}

}  // namespace cameraInit
}  // namespace aliceVision
