// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "usdMigration.hpp"

#include <pxr/usd/usd/editContext.h>

namespace aliceVision {
namespace sfmDataIO {

PXR_NAMESPACE_USING_DIRECTIVE

const MigrationChain<UsdStageRefPtr>& usdMigrations()
{
    // The layout did not change since the first version written in USD (1.2.14)
    static const MigrationChain<UsdStageRefPtr> chain;

    return chain;
}

void migrateUsdStage(const MigrationChain<UsdStageRefPtr>& chain, const Version& from, UsdStageRefPtr& stage)
{
    const UsdEditContext context(stage, stage->GetSessionLayer());
    chain.apply(from, stage);
}

}  // namespace sfmDataIO
}  // namespace aliceVision
