// This file is part of the AliceVision project.
// Copyright (c) 2019 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "ReconstructionEngine.hpp"

#include <aliceVision/config.hpp>
#include <aliceVision/system/Logger.hpp>

#include <aliceVision/feature/RegionsPerView.hpp>
#include <aliceVision/sfm/pipeline/regionsIO.hpp>

#include <typeinfo>

namespace aliceVision {
namespace sfm {

void retrieveMarkersId(sfmData::SfMData& sfmData)
{
    const std::vector<feature::EImageDescriberType> markerDescTypesVec = feature::getMarkerDescriberTypes();
    const std::set<feature::EImageDescriberType> allMarkerDescTypes(markerDescTypesVec.begin(), markerDescTypesVec.end());
    if (allMarkerDescTypes.empty())
        return;

    std::set<feature::EImageDescriberType> usedDescTypes = sfmData.getLandmarkDescTypes();

    std::vector<feature::EImageDescriberType> markerDescTypes;
    std::set_intersection(
      allMarkerDescTypes.begin(), allMarkerDescTypes.end(), usedDescTypes.begin(), usedDescTypes.end(), std::back_inserter(markerDescTypes));

    std::set<feature::EImageDescriberType> markerDescTypes_set(markerDescTypes.begin(), markerDescTypes.end());

    if (markerDescTypes.empty())
        return;

    // load the corresponding view regions
    feature::RegionsPerView regionPerView;
    std::set<IndexT> filter;
    // It could be optimized by loading only the minimal number of desc files,
    // but as we are only retrieving them for markers, the performance impact is limited.
    if (!sfm::loadRegionsPerView(regionPerView, sfmData, sfmData.getFeaturesFolders(), markerDescTypes, filter))
    {
        ALICEVISION_THROW_ERROR("Error while loading markers regions.");
    }
    for (auto& landmarkIt : sfmData.getLandmarks())
    {
        auto& landmark = landmarkIt.second;
        if (landmark.getObservations().empty())
            continue;
        if (markerDescTypes_set.find(landmark.getDescType()) == markerDescTypes_set.end())
            continue;
        landmark.setRgb(image::BLACK);

        const auto obs = landmark.getObservations().begin();
        const feature::Regions& regions = regionPerView.getRegions(obs->first, landmark.getDescType());
        // Markers have a one-hot descriptor: the index of the dimension set to 255 is the marker identifier
        // (for AprilTag: tagId + pointIndex * nbIds, see ImageDescriber_APRILTAG).
        if (!regions.IsScalar() || regions.Type_id() != typeid(unsigned char).name())
            continue;
        const std::size_t descLength = regions.DescriptorLength();
        const unsigned char* d = static_cast<const unsigned char*>(regions.DescriptorRawData()) + obs->second.getFeatureId() * descLength;
        for (std::size_t i = 0; i < descLength; ++i)
        {
            if (d[i] == 255)
            {
                ALICEVISION_LOG_TRACE("Found marker: " << i << " (landmarkId: " << landmarkIt.first << ").");
                landmark.setMarkerId(i);
                break;
            }
        }
    }
}

}  // namespace sfm
}  // namespace aliceVision
