// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/sfmDataIO/formatVersion.hpp>

#include <boost/property_tree/ptree.hpp>

namespace aliceVision {
namespace sfmDataIO {

/**
 * @brief Steps upgrading the tree of a JSON SfMData file to the current layout.
 */
const MigrationChain<boost::property_tree::ptree>& jsonMigrations();

}  // namespace sfmDataIO
}  // namespace aliceVision
