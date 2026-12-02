// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

namespace aliceVision {
namespace cameraInit {

/**
 * @brief A value together with the origin that provided it.
 * Each value declares its own origin enum (e.g. ESensorOrigin) in its folder.
 */
template<class T, class Origin>
struct Resolved
{
    T value;
    Origin origin;
};

}  // namespace cameraInit
}  // namespace aliceVision
