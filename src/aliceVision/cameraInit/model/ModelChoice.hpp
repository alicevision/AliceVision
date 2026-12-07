// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/camera/cameraCommon.hpp>

namespace aliceVision {
namespace cameraInit {

/// The camera model: intrinsic type and distortion type.
struct ModelChoice
{
    camera::EINTRINSIC type;
    camera::EDISTORTION distortion;
};

}  // namespace cameraInit
}  // namespace aliceVision
