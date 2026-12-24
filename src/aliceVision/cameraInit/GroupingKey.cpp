// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/cameraInit/GroupingKey.hpp>
#include <aliceVision/stl/hash.hpp>

#include <functional>

namespace aliceVision {
namespace cameraInit {

IndexT groupingKey(const sfmData::View& view,
                   const SensorSize& sensor,
                   const std::optional<Resolved<double, EFocalOrigin>>& focalMm,
                   const ModelChoice& model,
                   const std::vector<double>& distortion,
                   const std::string& serial,
                   camera::EInitMode initMode,
                   const BuilderDefaults& defaults)
{
    const sfmData::ImageInfo& image = view.getImage();

    const double par = pixelAspectRatio(view, defaults);
    const int lensId = image.getMetadataLensID();

    std::size_t seed = 0;
    stl::hash_combine(seed, static_cast<int>(model.type));
    stl::hash_combine(seed, static_cast<int>(model.distortion));
    stl::hash_combine(seed, static_cast<std::size_t>(image.getWidth()));
    stl::hash_combine(seed, static_cast<std::size_t>(image.getHeight()));
    stl::hash_combine(seed, sensor.width);
    stl::hash_combine(seed, sensor.height.value_or(-1.0));
    stl::hash_combine(seed, focalMm.has_value() ? focalMm->value : -1.0);
    stl::hash_combine(seed, par);
    stl::hash_combine(seed, serial);
    stl::hash_combine(seed, defaults.offsetX);
    stl::hash_combine(seed, defaults.offsetY);
    stl::hash_combine(seed, image.getMetadataLensModel());
    stl::hash_combine(seed, lensId > 0 ? lensId : -1);
    for (const double d : distortion)
    {
        stl::hash_combine(seed, d);
    }
    stl::hash_combine(seed, static_cast<int>(initMode));

    return static_cast<IndexT>(seed);
}

}  // namespace cameraInit
}  // namespace aliceVision
