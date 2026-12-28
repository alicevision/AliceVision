// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/sfmDataIO/formatVersion.hpp>

#include <pxr/usd/usd/stage.h>

namespace aliceVision {
namespace sfmDataIO {

/**
 * @brief Steps upgrading the stage of an USD SfMData file to the current layout.
 */
const MigrationChain<PXR_NS::UsdStageRefPtr>& usdMigrations();

/**
 * @brief Upgrade a stage in memory.
 * The changes are authored in the session layer: they override the content of the file, which is never modified.
 * @param[in] chain The steps to apply
 * @param[in] from The version of the file
 * @param[in,out] stage The stage to upgrade
 */
void migrateUsdStage(const MigrationChain<PXR_NS::UsdStageRefPtr>& chain, const Version& from, PXR_NS::UsdStageRefPtr& stage);

}  // namespace sfmDataIO
}  // namespace aliceVision
