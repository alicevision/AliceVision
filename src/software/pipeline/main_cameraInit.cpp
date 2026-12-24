// This file is part of the AliceVision project.
// Copyright (c) 2015 AliceVision contributors.
// Copyright (c) 2012 openMVG contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/cameraInit/IntrinsicInitializer.hpp>
#include <aliceVision/cameraInit/Report.hpp>
#include <aliceVision/sfmData/SfMData.hpp>
#include <aliceVision/sfmData/uid.hpp>
#include <aliceVision/sfmDataIO/jsonIO.hpp>
#include <aliceVision/sfmDataIO/viewIO.hpp>
#include <aliceVision/sensorDB/parseDatabase.hpp>
#include <aliceVision/lensCorrectionProfile/lcp.hpp>
#include <aliceVision/system/Logger.hpp>
#include <aliceVision/system/main.hpp>
#include <aliceVision/utils/filesIO.hpp>
#include <aliceVision/cmdline/cmdline.hpp>
#include <aliceVision/image/io.cpp>
#include <aliceVision/image/dcp.hpp>
#include <aliceVision/sfmData/ImageGroup.hpp>

#include <boost/atomic/atomic_ref.hpp>
#include <boost/program_options.hpp>
#include <boost/algorithm/string.hpp>
#include <boost/regex.hpp>
#include <boost/foreach.hpp>

#include <iostream>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <memory>
#include <string>
#include <vector>
#include <cstdlib>
#include <stdexcept>
#include <cmath>
#include <algorithm>
#include <iterator>

// These constants define the current software version.
// They must be updated when the command line is changed.
#define ALICEVISION_SOFTWARE_VERSION_MAJOR 13
#define ALICEVISION_SOFTWARE_VERSION_MINOR 1

using namespace aliceVision;
using namespace aliceVision::sfmDataIO;
using aliceVision::cameraInit::EGroupCameraFallback;

namespace po = boost::program_options;
namespace fs = std::filesystem;

/**
 * @brief Recursively list all files from a folder with a specific extension
 * @param[in] folderOrFile A file or folder path
 * @param[in] extensions An extensions filter
 * @param[out] outFiles A list of output image paths
 * @return true if folderOrFile have been load successfully
 */
bool listFiles(const fs::path& folderOrFile, const std::vector<std::string>& extensions, std::vector<fs::path>& resources)
{
    if (fs::is_regular_file(folderOrFile))
    {
        std::string fileExtension = fs::path(folderOrFile).extension().string();
        std::transform(fileExtension.begin(), fileExtension.end(), fileExtension.begin(), ::tolower);
        for (const std::string& extension : extensions)
        {
            if (fileExtension == extension)
            {
                resources.push_back(folderOrFile);
                return true;
            }
        }
    }
    else if (fs::is_directory(folderOrFile))
    {
        // list all files of the folder
        std::vector<std::string> allFiles;

        fs::directory_iterator endItr;
        for (fs::directory_iterator itr(folderOrFile); itr != endItr; ++itr)
            allFiles.push_back(itr->path().string());

        bool hasFile = false;
        for (const std::string& filePath : allFiles)
        {
            if (listFiles(filePath, extensions, resources))
                hasFile = true;
        }
        return hasFile;
    }
    ALICEVISION_LOG_ERROR("'" << folderOrFile << "' is not a valid folder or file path.");
    return false;
}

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

/**
 * @brief Create the description of an input image dataset for AliceVision toolsuite
 * - Export a SfMData file with View & Intrinsic data
 */
int aliceVision_main(int argc, char** argv)
{
    // command-line parameters
    std::string sfmFilePath;
    std::string imageFolder;
    std::string sensorDatabasePath;
    std::string lensCorrectionProfileInfo;
    std::string outputFilePath;

    // user optional parameters
    std::string defaultCameraModelName;
    std::string defaultDistortionModelName;
    std::string colorProfileDatabaseDirPath;

    double defaultFocalLength = -1.0;
    double defaultFieldOfView = -1.0;
    double defaultFocalRatio = 1.0;
    double defaultOffsetX = 0.0;
    double defaultOffsetY = 0.0;

    EGroupCameraFallback groupCameraFallback = EGroupCameraFallback::FOLDER;
    EViewIdMethod viewIdMethod = EViewIdMethod::METADATA;
    std::string viewIdRegex = ".*?(\\d+)";

    bool allowSingleView = false;
    bool errorOnMissingColorProfile = true;
    image::ERawColorInterpretation rawColorInterpretation = image::ERawColorInterpretation::LibRawWhiteBalancing;
    bool lensCorrectionProfileSearchIgnoreCameraModel = true;
    bool isSequence = false;

    // clang-format off
    po::options_description requiredParams("Required parameters");
    requiredParams.add_options()
        ("input,i", po::value<std::string>(&sfmFilePath)->default_value(sfmFilePath),
         "A SfMData file (*.sfm) [if specified, --imageFolder cannot be used].")
        ("imageFolder", po::value<std::string>(&imageFolder)->default_value(imageFolder),
         "Input images folder [if specified, --input cannot be used].")
        ("output,o", po::value<std::string>(&outputFilePath)->default_value("cameraInit.sfm"),
         "Output file path for the new SfMData file.");

    po::options_description optionalParams("Optional parameters");
    optionalParams.add_options()
        ("sensorDatabase,s", po::value<std::string>(&sensorDatabasePath)->default_value(""),
         "Camera sensor width database path.")
        ("colorProfileDatabase,c", po::value<std::string>(&colorProfileDatabaseDirPath)->default_value(""),
         "DNG Color Profiles (DCP) database path.")
        ("lensCorrectionProfileInfo", po::value<std::string>(&lensCorrectionProfileInfo)->default_value(""),
         "Lens Correction Profile filepath or database directory path.")
        ("lensCorrectionProfileSearchIgnoreCameraModel", po::value<bool>(&lensCorrectionProfileSearchIgnoreCameraModel)->default_value(lensCorrectionProfileSearchIgnoreCameraModel),
         "Automatic LCP Search considers only the camera maker and the lens name.")
        ("defaultFocalLength", po::value<double>(&defaultFocalLength)->default_value(defaultFocalLength),
         "Focal length in mm (or '-1' to unset).")
        ("defaultFieldOfView", po::value<double>(&defaultFieldOfView)->default_value(defaultFieldOfView),
         "Empirical value for the field of view in degrees (or '-1' to unset).")
        ("defaultFocalRatio", po::value<double>(&defaultFocalRatio)->default_value(defaultFocalRatio),
         "Ratio between the pixel X size on the sensor and the Y size.")
        ("defaultOffsetX", po::value<double>(&defaultOffsetX)->default_value(defaultOffsetX),
         "Default offset from the principal point X coordinate.")
        ("defaultOffsetY", po::value<double>(&defaultOffsetY)->default_value(defaultOffsetY),
         "Default offset from the principal point Y coordinate.")
        ("defaultCameraModel", po::value<std::string>(&defaultCameraModelName)->default_value(defaultCameraModelName),
         "Default camera model type (pinhole, equidistant, equirectangular).")
        ("defaultDistortionModel", po::value<std::string>(&defaultDistortionModelName)->default_value(defaultDistortionModelName),
         "Default Distortion model type (none, radialk1, radialk3, radialk3pt, radialbrown, fisheye, fisheye1).")
        ("groupCameraFallback", po::value<EGroupCameraFallback>(&groupCameraFallback)->default_value(groupCameraFallback),
         std::string("When there is no serial number in the image metadata, we cannot know if the images come from the same camera. "
         "This is problematic for grouping images sharing the same internal camera settings and we have to decide on a fallback strategy:\n"
         " * " + EGroupCameraFallback_enumToString(EGroupCameraFallback::GLOBAL) + ": all images may come from a single device (make/model/focal will still be a differentiator).\n"
         " * " + EGroupCameraFallback_enumToString(EGroupCameraFallback::FOLDER) + ": different folders will be considered as different devices.\n"
         " * " + EGroupCameraFallback_enumToString(EGroupCameraFallback::IMAGE) + ": consider that each image has different internal camera parameters.").c_str())
        ("viewIdMethod", po::value<EViewIdMethod>(&viewIdMethod)->default_value(viewIdMethod),
         std::string("Allows to choose the way the viewID is generated:\n"
         " * " + EViewIdMethod_enumToString(EViewIdMethod::METADATA) + ": Generate viewId from image metadata.\n"
         " * " + EViewIdMethod_enumToString(EViewIdMethod::FILENAME) + ": Generate viewId from file names using regex.") .c_str())
        ("viewIdRegex", po::value<std::string>(&viewIdRegex)->default_value(viewIdRegex),
         "Regex used to catch number used as viewId in filename.")
        ("rawColorInterpretation", po::value<image::ERawColorInterpretation>(&rawColorInterpretation)->default_value(rawColorInterpretation),
         ("RAW color interpretation: " + image::ERawColorInterpretation_informations()).c_str())
        ("errorOnMissingColorProfile", po::value<bool>(&errorOnMissingColorProfile)->default_value(errorOnMissingColorProfile),
         "Rise an error if a DCP color profiles database is specified but no DCP file matches with the camera model (maker+name) extracted from metadata (only for raw images).")
        ("allowSingleView", po::value<bool>(&allowSingleView)->default_value(allowSingleView),
         "Allow the program to process a single view.\n"
         "Warning: if a single view is processed, the output file cannot be used in many other programs.")
        ("isSequence", po::value<bool>(&isSequence)->default_value(isSequence),
         "The images provided as input are part of a sequence with temporal coherency.");
    // clang-format on

    CmdLine cmdline("AliceVision cameraInit");
    cmdline.add(requiredParams);
    cmdline.add(optionalParams);
    if (!cmdline.execute(argc, argv))
    {
        return EXIT_FAILURE;
    }

    // set user camera model
    camera::EINTRINSIC defaultCameraModel = camera::EINTRINSIC::UNKNOWN;
    if (!defaultCameraModelName.empty())
        defaultCameraModel = camera::EINTRINSIC_stringToEnum(defaultCameraModelName);

    // set user Distortion model
    camera::EDISTORTION defaultDistortionModel = camera::EDISTORTION::DISTORTION_NONE;
    if (!defaultDistortionModelName.empty())
        defaultDistortionModel = camera::EDISTORTION_stringToEnum(defaultDistortionModelName);

    // check user choose at least one input option
    if (imageFolder.empty() && sfmFilePath.empty())
    {
        ALICEVISION_LOG_ERROR("Program need -i or --imageFolder option" << std::endl << "No input images.");
        return EXIT_FAILURE;
    }

    // check user don't choose both input options
    if (!imageFolder.empty() && !sfmFilePath.empty())
    {
        ALICEVISION_LOG_ERROR("Cannot combine -i and --imageFolder options");
        return EXIT_FAILURE;
    }

    // check input folder
    if (!imageFolder.empty() && !utils::exists(imageFolder) && !fs::is_directory(imageFolder))
    {
        ALICEVISION_LOG_ERROR("The input folder doesn't exist");
        return EXIT_FAILURE;
    }

    // check sfm file
    if (!sfmFilePath.empty() && !utils::exists(sfmFilePath) && !fs::is_regular_file(sfmFilePath))
    {
        ALICEVISION_LOG_ERROR("The input sfm file doesn't exist");
        return EXIT_FAILURE;
    }

    // check output  string
    if (outputFilePath.empty())
    {
        ALICEVISION_LOG_ERROR("Invalid output");
        return EXIT_FAILURE;
    }

    // ensure output folder exists
    {
        const std::string outputFolderPart = fs::path(outputFilePath).parent_path().string();

        if (!outputFolderPart.empty() && !utils::exists(outputFolderPart))
        {
            if (!fs::create_directory(outputFolderPart))
            {
                ALICEVISION_LOG_ERROR("Cannot create output folder");
                return EXIT_FAILURE;
            }
        }
    }

    if (defaultFocalLength > 0 && defaultFieldOfView > 0)
    {
        ALICEVISION_LOG_ERROR("Cannot combine --defaultFocalLength --defaultFieldOfView options");
        return EXIT_FAILURE;
    }

    if (defaultFieldOfView >= 180.0)
    {
        ALICEVISION_LOG_ERROR("Default field of view needs to be below 180 degrees: " << defaultFieldOfView);
        return EXIT_FAILURE;
    }

    if (defaultFocalRatio <= 0.0)
    {
        ALICEVISION_LOG_ERROR("Focal Ratio needs to be a positive value: " << defaultFocalRatio);
        return EXIT_FAILURE;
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
        return EXIT_FAILURE;
    }

    std::map<IndexT, std::map<int, std::size_t>> detectedRigs;  // key rigId, value (subPoseId, nbPose)

    sfmData::SfMData sfmData;

    // load known information
    if (imageFolder.empty())
    {
        // fill SfMData from the JSON file
        loadJSON(sfmData, sfmFilePath, ESfMData(VIEWS | INTRINSICS | EXTRINSICS), true, viewIdMethod, viewIdRegex);
    }
    else
    {
        // fill SfMData with the images in the input folder
        sfmData::Views& views = sfmData.getViews();
        std::vector<fs::path> imagePaths;

        if (listFiles(imageFolder, image::getSupportedExtensions(), imagePaths))
        {
#pragma omp parallel for
            for (int i = 0; i < imagePaths.size(); ++i)
            {
                auto view = std::make_shared<sfmData::View>(imagePaths.at(i).string());
                bootstrapView(*view, viewIdMethod, viewIdRegex);

#pragma omp critical
                {
                    views.emplace(view->getViewId(), view);
                }
            }
        }
        else
        {
            return EXIT_FAILURE;
        }
    }

    if (sfmData.getViews().empty())
    {
        ALICEVISION_LOG_ERROR("Can't find views in input.");
        return EXIT_FAILURE;
    }

    // create missing intrinsics
    auto viewPairItBegin = sfmData.getViews().begin();

    boost::regex extractComposedNumberRegex("\\d+(?:[\\-\\:\\_\\.]\\d+)*");
    boost::regex extractNumberRegex("\\d+");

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

    cameraInit::Options initOptions;
    initOptions.defaultFocalLength = defaultFocalLength;
    initOptions.defaultFieldOfView = defaultFieldOfView;
    initOptions.defaultFocalRatio = defaultFocalRatio;
    initOptions.defaultOffsetX = defaultOffsetX;
    initOptions.defaultOffsetY = defaultOffsetY;
    initOptions.defaultCameraModel = defaultCameraModel;
    initOptions.defaultDistortionModel = defaultDistortionModel;
    initOptions.groupCameraFallback = groupCameraFallback;

    cameraInit::Databases initDatabases;
    initDatabases.sensors = &sensorDatabase;
    if (!lensCorrectionProfileInfo.empty())
        initDatabases.lcp = &lcpStore;

    const cameraInit::IntrinsicInitializer initializer(initOptions, initDatabases);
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
                    return EXIT_FAILURE;
                }
                if (nbPosePerSubPoseId.first < 0)
                {
                    ALICEVISION_LOG_ERROR("Wrong subPoseId in rig structure: cannot contain negative value: " << nbPosePerSubPoseId.first);
                    return EXIT_FAILURE;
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
            return EXIT_FAILURE;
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
        return EXIT_FAILURE;
    }

    // Check unique frame id per rig element
    if (!rigHasUniqueFrameIds(sfmData))
    {
        ALICEVISION_LOG_ERROR("Multiple frames have the same frame id.");
        return EXIT_FAILURE;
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

    // store SfMData views & intrinsic data
    if (!save(sfmData, outputFilePath, ESfMData(VIEWS | INTRINSICS | EXTRINSICS)))
    {
        return EXIT_FAILURE;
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

    return EXIT_SUCCESS;
}
