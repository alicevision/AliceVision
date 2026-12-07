// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/cameraInit/IntrinsicInitializer.hpp>
#include <aliceVision/camera/IntrinsicScaleOffset.hpp>

#include <memory>
#include <set>
#include <string>

namespace aliceVision {
namespace cameraInit {

IntrinsicInitializer::IntrinsicInitializer(const Options& options, const Databases& databases)
  : _pipeline(PipelineFactory::createIntrinsicPipeline(options, databases))
{}

namespace {

bool hasFocal(const std::shared_ptr<camera::IntrinsicBase>& intrinsic)
{
    const auto scaleOffset = std::dynamic_pointer_cast<camera::IntrinsicScaleOffset>(intrinsic);
    return scaleOffset && scaleOffset->getScale().x() > 0;
}

}  // namespace

IntrinsicResult IntrinsicInitializer::initialize(sfmData::View& view, const sfmData::SfMData& sfmData) const
{
    const IndexT existingId = view.getIntrinsicId();

    // keep an existing intrinsic with a focal length
    if (existingId != UndefinedIndexT)
    {
        const std::shared_ptr<camera::IntrinsicBase> existing = sfmData.getIntrinsicSharedPtr(existingId);
        if (hasFocal(existing))
        {
            IntrinsicResult kept;
            kept.intrinsic = existing;
            kept.key = existingId;
            kept.sensorOrigin = ESensorOrigin::Provided;
            kept.focalOrigin = EFocalOrigin::Provided;
            kept.existingKept = true;
            return kept;
        }
    }

    IntrinsicResult result = _pipeline.run(view);

    // resolved sensor width in the view metadata: "AliceVision:SensorWidth" for a database width,
    // "AliceVision:SensorWidthEstimation" for a width computed from the 35mm equivalent or the Sony effective size
    if (result.intrinsic && result.intrinsic->sensorWidth() > 0)
    {
        const std::string sensorWidth = std::to_string(result.intrinsic->sensorWidth());
        if (result.sensorOrigin == ESensorOrigin::Database || result.sensorOrigin == ESensorOrigin::DatabaseApprox)
            view.getImage().addMetadata("AliceVision:SensorWidth", sensorWidth);
        else if (result.sensorOrigin == ESensorOrigin::Exif35mm || result.sensorOrigin == ESensorOrigin::SonyEffective)
            view.getImage().addMetadata("AliceVision:SensorWidthEstimation", sensorWidth);
    }

    // LCP vignetting and chromatic aberration parameters in the view metadata (copied from the resolved profile)
    if (result.lensProfile)
    {
        LensParam& lensParam = *result.lensProfile;
        if (hasVignettingProfile(lensParam))
            view.getImage().addVignettingMetadata(lensParam);
        if (hasChromaticProfile(lensParam))
            view.getImage().addChromaticMetadata(lensParam);
    }

    view.setIntrinsicId(existingId != UndefinedIndexT ? existingId : result.key);
    return result;
}

void IntrinsicInitializer::insertIntrinsics(sfmData::SfMData& sfmData,
                                            const std::vector<const sfmData::View*>& views,
                                            const std::vector<IntrinsicResult>& results)
{
    std::set<IndexT> stored;  // ids already set by a previous view
    sfmData::Intrinsics& intrinsics = sfmData.getIntrinsics();
    for (std::size_t i = 0; i < views.size() && i < results.size(); ++i)
    {
        if (results[i].existingKept)
            continue;
        const IndexT id = views[i]->getIntrinsicId();
        if (!stored.insert(id).second)
            continue;

        const auto it = intrinsics.find(id);
        if (it == intrinsics.end())
            intrinsics.emplace(id, results[i].intrinsic);
        else if (!hasFocal(it->second))
            it->second = results[i].intrinsic;
        // else: an input intrinsic with a focal length is adopted
    }
}

}  // namespace cameraInit
}  // namespace aliceVision
