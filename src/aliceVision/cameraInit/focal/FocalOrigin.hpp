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
 * @brief Where the focal length comes from.
 */
enum class EFocalOrigin
{
    Provided,
    Exif,
    Exif35mm,
    UserFov,
    UserFocal
};

inline std::string EFocalOrigin_enumToString(EFocalOrigin origin)
{
    switch (origin)
    {
        case EFocalOrigin::Provided:
            return "Provided";
        case EFocalOrigin::Exif:
            return "Exif";
        case EFocalOrigin::Exif35mm:
            return "Exif35mm";
        case EFocalOrigin::UserFov:
            return "UserFov";
        case EFocalOrigin::UserFocal:
            return "UserFocal";
    }
    throw std::out_of_range("Invalid EFocalOrigin enum");
}

}  // namespace cameraInit
}  // namespace aliceVision
