// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "initializeSfMData.hpp"

#include <aliceVision/cameraInit/IntrinsicInitializer.hpp>
#include <aliceVision/cameraInit/Report.hpp>
#include <aliceVision/sfmData/uid.hpp>
#include <aliceVision/sfmData/ImageGroup.hpp>
#include <aliceVision/sfmDataIO/viewIO.hpp>
#include <aliceVision/sensorDB/parseDatabase.hpp>
#include <aliceVision/lensCorrectionProfile/lcp.hpp>
#include <aliceVision/image/dcp.hpp>
#include <aliceVision/system/Logger.hpp>
#include <aliceVision/utils/filesIO.hpp>

#include <boost/atomic/atomic_ref.hpp>
#include <boost/algorithm/string.hpp>

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <map>
#include <set>
#include <tuple>
#include <vector>

namespace fs = std::filesystem;

namespace aliceVision {
namespace cameraInit {

namespace {

bool rigHasUniqueFrameIds(const sfmData::SfMData& sfmData)
{
    std::set<std::tuple<IndexT, IndexT, IndexT>> unique_ids;
    for (auto vitem : sfmData.getViews())
    {
        if (!(vitem.second->isPartOfRig()))
            continue;

        std::tuple<IndexT, IndexT, IndexT> tuple = {vitem.second->getRigId(), vitem.second->getSubPoseId(), vitem.second->getFrameId()};

        if (unique_ids.find(tuple) != unique_ids.end())
        {
            return false;
        }

        unique_ids.insert(tuple);
    }

    return true;
}

}  // namespace

bool initializeSfMData(sfmData::SfMData& sfmData, const SfMDataInitParams& params)
{
    const double defaultFocalLength = params.options.defaultFocalLength;
    const double defaultFieldOfView = params.options.defaultFieldOfView;
    const double defaultFocalRatio = params.options.defaultFocalRatio;
    std::string sensorDatabasePath = params.sensorDatabasePath;
    const std::string& lensCorrectionProfileInfo = params.lensCorrectionProfileInfo;
    const bool lensCorrectionProfileSearchIgnoreCameraModel = params.lensCorrectionProfileSearchIgnoreCameraModel;
    const std::string& colorProfileDatabaseDirPath = params.colorProfileDatabaseDirPath;
    const image::ERawColorInterpretation rawColorInterpretation = params.rawColorInterpretation;
    const bool errorOnMissingColorProfile = params.errorOnMissingColorProfile;
    const bool allowSingleView = params.allowSingleView;
    const bool isSequence = params.isSequence;

    if (sfmData.getViews().empty())
    {
        ALICEVISION_LOG_ERROR("Can't find views in input.");
        return false;
    }

    if (defaultFocalLength > 0 && defaultFieldOfView > 0)
    {
        ALICEVISION_LOG_ERROR("Cannot combine --defaultFocalLength --defaultFieldOfView options");
        return false;
    }

    if (defaultFieldOfView >= 180.0)
    {
        ALICEVISION_LOG_ERROR("Default field of view needs to be below 180 degrees: " << defaultFieldOfView);
        return false;
    }

    if (defaultFocalRatio <= 0.0)
    {
        ALICEVISION_LOG_ERROR("Focal Ratio needs to be a positive value: " << defaultFocalRatio);
        return false;
    }

    // check sensor database
    std::vector<sensorDB::Datasheet> sensorDatabase;
    if (sensorDatabasePath.empty())
    {
        // The sensor database is distributed separately (https://github.com/alicevision/sensordb):
        // use ALICEVISION_SENSOR_DB, or the copy installed with -DALICEVISION_INSTALL_SENSORDB=ON if present.
        const char* envSensorDb = std::getenv("ALICEVISION_SENSOR_DB");
        if (envSensorDb != nullptr && envSensorDb[0] != '\0')
        {
            sensorDatabasePath = envSensorDb;
        }
        else
        {
            const auto root = image::getAliceVisionRoot();
            const std::string installedSensorDb = root.empty() ? std::string() : root + "/share/aliceVision/cameraSensors.db";
            if (!installedSensorDb.empty() && utils::exists(installedSensorDb))
            {
                sensorDatabasePath = installedSensorDb;
            }
            else
            {
                ALICEVISION_LOG_WARNING("ALICEVISION_SENSOR_DB is not defined and no sensor database is installed in "
                                        "ALICEVISION_ROOT, default sensor database cannot be accessed.");
            }
        }
    }

    if (!sensorDatabasePath.empty() && !sensorDB::parseDatabase(sensorDatabasePath, sensorDatabase))
    {
        ALICEVISION_LOG_ERROR("Invalid input sensor database '" << sensorDatabasePath << "', please specify a valid file.");
        return false;
    }

    std::map<IndexT, std::map<int, std::size_t>> detectedRigs;  // key rigId, value (subPoseId, nbPose)

    // create missing intrinsics
    auto viewPairItBegin = sfmData.getViews().begin();


    std::map<IndexT, std::vector<IndexT>> poseGroups;

    ALICEVISION_LOG_DEBUG("List files in the DCP database: " << colorProfileDatabaseDirPath);
    char allColorProfilesFound = 1;  // char type instead of bool to support usage of atomic
    image::DCPDatabase dcpDatabase(colorProfileDatabaseDirPath);
    if (!colorProfileDatabaseDirPath.empty())
    {
        ALICEVISION_LOG_INFO(dcpDatabase.size() << " profile(s) stored in the DCP database.");
    }
    int viewsWithDCPMetadata = 0;

    ALICEVISION_LOG_DEBUG("List files in the LCP database: " << lensCorrectionProfileInfo);
    LCPdatabase lcpStore(lensCorrectionProfileInfo, lensCorrectionProfileSearchIgnoreCameraModel);
    if (!lensCorrectionProfileInfo.empty())
    {
        ALICEVISION_LOG_INFO(lcpStore.size() << " profile(s) stored in the LCP database.");
    }

    cameraInit::Databases initDatabases;
    initDatabases.sensors = &sensorDatabase;
    if (!lensCorrectionProfileInfo.empty())
        initDatabases.lcp = &lcpStore;

    const cameraInit::IntrinsicInitializer initializer(params.options, initDatabases);
    std::vector<cameraInit::IntrinsicResult> results(sfmData.getViews().size());

#pragma omp parallel for
    for (int i = 0; i < sfmData.getViews().size(); ++i)
    {
        sfmData::View& view = *(std::next(viewPairItBegin, i)->second);

        // try to detect rig structure in the input folder
        const fs::path parentPath = fs::path(view.getImage().getImagePath()).parent_path();
        if (boost::starts_with(parentPath.parent_path().stem().string(), "rig"))
        {
            try
            {
                IndexT subPoseId;
                std::string prefix;
                std::string suffix;
                if (!sfmDataIO::extractNumberFromFileStem(parentPath.stem().string(), subPoseId, prefix, suffix))
                {
                    ALICEVISION_THROW_ERROR("Cannot find sub-pose id from image path: " << parentPath);
                }

                std::hash<std::string> hash;  // TODO use boost::hash_combine
                view.setRigAndSubPoseId(hash(parentPath.parent_path().string()), subPoseId);

#pragma omp critical(rig)
                detectedRigs[view.getRigId()][view.getSubPoseId()]++;
            }
            catch (std::exception& e)
            {
                ALICEVISION_LOG_WARNING("Invalid rig structure for view: " << view.getImage().getImagePath() << std::endl
                                                                           << e.what() << std::endl
                                                                           << "Used as single image.");
            }
        }

        // try to detect image sequence
        {
            IndexT frameId;
            std::string prefix;
            std::string suffix;
            if (sfmDataIO::extractNumberFromFileStem(fs::path(view.getImage().getImagePath()).stem().string(), frameId, prefix, suffix))
            {
                view.setFrameId(frameId);
            }
        }

        std::string toCompare = parentPath.stem().string();
        transform(toCompare.begin(), toCompare.end(), toCompare.begin(), ::tolower);

        if (boost::algorithm::starts_with(toCompare, "ps_") || boost::algorithm::starts_with(parentPath.stem().string(), "hdr_"))
        {
            std::hash<std::string> hash;
            IndexT tmpPoseID = hash(parentPath.string());  // use a temporary pose Id to group the images

#pragma omp critical(poseGroups)
            {
                poseGroups[tmpPoseID].push_back(view.getViewId());
            }
        }

        const std::string& make = view.getImage().getMetadataMake();
        const std::string& model = view.getImage().getMetadataModel();
        const bool hasCameraMetadata = (!make.empty() || !model.empty());

        const bool isRaw = image::isRawFormat(view.getImage().getImagePath());

        bool dcpError = true;

        // if a color profile is required check if a dcp database exists and if one is available inside
        // if yes and if metadata exist and image format is raw then update metadata with DCP info
        if ((rawColorInterpretation == image::ERawColorInterpretation::DcpLinearProcessing ||
             rawColorInterpretation == image::ERawColorInterpretation::DcpMetadata) &&
            hasCameraMetadata && isRaw)
        {
            if (dcpDatabase.empty() && errorOnMissingColorProfile)
            {
                ALICEVISION_LOG_ERROR("The specified DCP database for color profiles does not exist or is empty.");
                // No color profile available
                boost::atomic_ref<char>{allColorProfilesFound} = 0;
            }
            else
            {
                image::DCPProfile dcpProf;

#pragma omp critical(dcp)
                {
                    if (!dcpDatabase.empty() && dcpDatabase.retrieveDcpForCamera(make, model, dcpProf))
                    {
                        view.getImage().addDCPMetadata(dcpProf);

                        viewsWithDCPMetadata++;

                        dcpError = false;
                    }
                    else if (allColorProfilesFound)
                    {
                        // there is a missing color profile for at least one image
                        boost::atomic_ref<char>{allColorProfilesFound} = 0;
                    }
                }
            }
        }

        if (isRaw)
        {
            // Store the color interpretation mode chosen for raw images in metadata,
            // so all future loads of this image will be interpreted in the same way.
            if (!dcpError)
            {
                view.getImage().addMetadata("AliceVision:rawColorInterpretation",
                                            image::ERawColorInterpretation_enumToString(rawColorInterpretation));
            }
            else
            {
                view.getImage().addMetadata("AliceVision:rawColorInterpretation",
                                            image::ERawColorInterpretation_enumToString(image::ERawColorInterpretation::LibRawWhiteBalancing));
                if (!dcpDatabase.empty())
                    ALICEVISION_LOG_WARNING("DCP Profile not found for image: " << view.getImage().getImagePath()
                                                                                << ". Use LibRawWhiteBalancing option for raw color processing.");
            }
        }

        results[i] = initializer.initialize(view, sfmData);
    }

    // insert the rebuilt intrinsics serially, in view order (same order as the loop)
    std::vector<const sfmData::View*> viewPtrs;
    viewPtrs.reserve(sfmData.getViews().size());
    for (const auto& viewPair : sfmData.getViews())
        viewPtrs.push_back(viewPair.second.get());
    cameraInit::IntrinsicInitializer::insertIntrinsics(sfmData, viewPtrs, results);

    // create detected rigs structures
    if (!detectedRigs.empty())
    {
        for (const auto& subPosesPerRigId : detectedRigs)
        {
            const IndexT rigId = subPosesPerRigId.first;
            const std::size_t nbSubPose = subPosesPerRigId.second.size();
            const std::size_t nbPoses = subPosesPerRigId.second.begin()->second;

            for (const auto& nbPosePerSubPoseId : subPosesPerRigId.second)
            {
                // check subPoseId
                if (nbPosePerSubPoseId.first >= nbSubPose)
                {
                    ALICEVISION_LOG_ERROR("Wrong subPoseId in rig structure: it should be an index not a random number (subPoseId: "
                                          << nbPosePerSubPoseId.first << ", number of subposes: " << nbSubPose << ").");
                    return false;
                }
                if (nbPosePerSubPoseId.first < 0)
                {
                    ALICEVISION_LOG_ERROR("Wrong subPoseId in rig structure: cannot contain negative value: " << nbPosePerSubPoseId.first);
                    return false;
                }

                // check nbPoses
                if (nbPosePerSubPoseId.second != nbPoses)
                {
                    ALICEVISION_LOG_WARNING("Wrong number of poses per subPose in detected rig structure (" << nbPosePerSubPoseId.second
                                                                                                            << " != " << nbPoses << ").");
                }
            }

            sfmData.getRigs().emplace(rigId, sfmData::Rig(nbSubPose));
        }
    }

    if (!allColorProfilesFound)
    {
        if (errorOnMissingColorProfile)
        {
            ALICEVISION_LOG_ERROR("Can't find color profile for at least one input image.");
            return false;
        }
        else
        {
            ALICEVISION_LOG_WARNING("Can't find color profile for at least one input image.");
            ALICEVISION_LOG_WARNING("Images without color profiles have been decoded with the LibRawWhiteBalancing option.");
        }
    }

    // Update poseId for detected multi-exposure or multi-lighting images (multiple shots with the same camera pose)
    if (!poseGroups.empty())
    {
        for (const auto& poseGroup : poseGroups)
        {
            bool hasAmbient = false;

            // Photometric stereo : ambient viewId used for all pictures
            for (const IndexT vId : poseGroup.second)
            {
                const fs::path imagePath = fs::path(sfmData.getView(vId).getImage().getImagePath());
                if (boost::algorithm::icontains(imagePath.stem().string(), "ambient"))
                {
                    hasAmbient = true;
                    for (const auto it : poseGroup.second)
                    {
                        // Update poseId with ambient view id
                        sfmData.getView(it).setPoseId(vId);
                    }
                    break;
                }
            }
            if (!hasAmbient)
            {
                // Sort views of the poseGroup per timestamps
                std::vector<std::pair<int64_t, IndexT>> sortedViews;
                for (const IndexT vId : poseGroup.second)
                {
                    int64_t t = sfmData.getView(vId).getImage().getMetadataDateTimestamp();
                    sortedViews.push_back(std::make_pair(t, vId));
                }
                std::sort(sortedViews.begin(), sortedViews.end());

                // Get the view which was taken at the middle of the sequence
                int median = sortedViews.size() / 2;
                IndexT middleViewId = sortedViews[median].second;

                for (const auto it : sortedViews)
                {
                    const IndexT vId = it.second;
                    // Update poseId with middle view id
                    sfmData.getView(vId).setPoseId(middleViewId);
                }
            }
        }
    }

    cameraInit::Report::logWarnings(viewPtrs, results);
    const cameraInit::Report::Counts counts = cameraInit::Report::counts(viewPtrs, results);

    const std::size_t initializedViewCount = cameraInit::Report::initializedViewCount(results);
    if (initializedViewCount < 1 || (initializedViewCount < 2 && !allowSingleView))
    {
        ALICEVISION_LOG_ERROR(
          "At least " << std::string(allowSingleView ? "one image" : "two images") << " should have an initialized intrinsic." << std::endl
                      << "Check your input images metadata (brand, model, focal length, ...), more should be set and correct." << std::endl);
        return false;
    }

    // Check unique frame id per rig element
    if (!rigHasUniqueFrameIds(sfmData))
    {
        ALICEVISION_LOG_ERROR("Multiple frames have the same frame id.");
        return false;
    }

    // Set the unique image group id for all the views of the sfmData
    IndexT imageGroupId = computeGlobalId(sfmData.getViews());
    for (auto & [_, view]: sfmData.getViews().valueRange())
    {
        view.setImageGroupId(imageGroupId);
    }
    
    if (sfmData.getViews().size() > 0)
    {
        // Create the image group
        auto ptrImageGroup = sfmData::ImageGroup::create(isSequence ? sfmData::ImageGroup::Type::ImageSequence : sfmData::ImageGroup::Type::ImageSet);
        sfmData.getImageGroups().emplace(imageGroupId, ptrImageGroup);
    }

    // print report
    ALICEVISION_LOG_INFO("CameraInit report:"
                         << "\n\t- # Views: " << sfmData.getViews().size() << "\n\t   - # with an initial focal length: "
                         << counts.initialized << "\n\t   - # without metadata: " << counts.noMetadata
                         << "\n\t   - # with DCP color calibration (raw images only): " << viewsWithDCPMetadata
                         << "\n\t   - # with LCP lens distortion initialization: " << counts.lcpGeometry
                         << "\n\t   - # with LCP vignetting calibration: " << counts.lcpVignetting
                         << "\n\t   - # with LCP chromatic aberration correction models: " << counts.lcpChromatic
                         << "\n\t- # Cameras Intrinsics: " << sfmData.getIntrinsics().size());

    return true;
}

}  // namespace cameraInit
}  // namespace aliceVision
