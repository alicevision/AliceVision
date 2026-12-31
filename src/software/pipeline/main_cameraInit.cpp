// This file is part of the AliceVision project.
// Copyright (c) 2015 AliceVision contributors.
// Copyright (c) 2012 openMVG contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/cameraInit/initializeSfMData.hpp>
#include <aliceVision/sfmData/SfMData.hpp>
#include <aliceVision/sfmDataIO/jsonIO.hpp>
#include <aliceVision/sfmDataIO/viewIO.hpp>
#include <aliceVision/system/Logger.hpp>
#include <aliceVision/system/main.hpp>
#include <aliceVision/utils/filesIO.hpp>
#include <aliceVision/cmdline/cmdline.hpp>
#include <aliceVision/image/io.cpp>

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

    cameraInit::SfMDataInitParams initParams;
    initParams.options.defaultFocalLength = defaultFocalLength;
    initParams.options.defaultFieldOfView = defaultFieldOfView;
    initParams.options.defaultFocalRatio = defaultFocalRatio;
    initParams.options.defaultOffsetX = defaultOffsetX;
    initParams.options.defaultOffsetY = defaultOffsetY;
    initParams.options.defaultCameraModel = defaultCameraModel;
    initParams.options.defaultDistortionModel = defaultDistortionModel;
    initParams.options.groupCameraFallback = groupCameraFallback;
    initParams.sensorDatabasePath = sensorDatabasePath;
    initParams.lensCorrectionProfileInfo = lensCorrectionProfileInfo;
    initParams.lensCorrectionProfileSearchIgnoreCameraModel = lensCorrectionProfileSearchIgnoreCameraModel;
    initParams.colorProfileDatabaseDirPath = colorProfileDatabaseDirPath;
    initParams.rawColorInterpretation = rawColorInterpretation;
    initParams.errorOnMissingColorProfile = errorOnMissingColorProfile;
    initParams.allowSingleView = allowSingleView;
    initParams.isSequence = isSequence;

    if (!cameraInit::initializeSfMData(sfmData, initParams))
    {
        return EXIT_FAILURE;
    }

    // store SfMData views & intrinsic data
    if (!save(sfmData, outputFilePath, ESfMData(VIEWS | INTRINSICS | EXTRINSICS)))
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
