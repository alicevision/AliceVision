// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/cmdline/cmdline.hpp>
#include <aliceVision/alicevision_omp.hpp>
#include <aliceVision/system/main.hpp>
#include <aliceVision/image/io.hpp>
#include <aliceVision/sfmDataIO/viewIO.hpp>
#include <aliceVision/sfmDataIO/sfmDataIO.hpp>
#include <aliceVision/cameraInit/initializeSfMData.hpp>
#include <boost/program_options.hpp>

#include <filesystem>

// These constants define the current software version.
// They must be updated when the command line is changed.
#define ALICEVISION_SOFTWARE_VERSION_MAJOR 2
#define ALICEVISION_SOFTWARE_VERSION_MINOR 0

using namespace aliceVision;
using aliceVision::cameraInit::EGroupCameraFallback;

namespace po = boost::program_options;

int aliceVision_main(int argc, char** argv)
{
    // command-line parameters
    std::vector<std::string> inputPaths;
    std::string outSfMDataFilepath;

    std::string defaultCameraModelName;
    std::string defaultDistortionModelName;
    sfmDataIO::EViewIdMethod viewIdMethod = sfmDataIO::EViewIdMethod::METADATA;
    std::string viewIdRegex = ".*?(\\d+)";
    cameraInit::SfMDataInitParams params;
    cameraInit::Options& options = params.options;

    // clang-format off
    po::options_description requiredParams("Required parameters");
    requiredParams.add_options()
    ("input", po::value<std::vector<std::string>>(&inputPaths)->multitoken()->required(), "Path to folder(s) or images")
    ("output,o", po::value<std::string>(&outSfMDataFilepath)->required(), "Path to the output SfMData file.");
        
    po::options_description optionalParams("Optional parameters");
    optionalParams.add_options()
    ("isSequence", po::value<bool>(&params.isSequence)->default_value(params.isSequence), "The images provided as input are part of a sequence with temporal coherency.")
    ("sensorDatabase,s", po::value<std::string>(&params.sensorDatabasePath)->default_value(""),
     "Camera sensor width database path.")
    ("colorProfileDatabase,c", po::value<std::string>(&params.colorProfileDatabaseDirPath)->default_value(""),
     "DNG Color Profiles (DCP) database path.")
    ("lensCorrectionProfileInfo", po::value<std::string>(&params.lensCorrectionProfileInfo)->default_value(""),
     "Lens Correction Profile filepath or database directory path.")
    ("lensCorrectionProfileSearchIgnoreCameraModel", po::value<bool>(&params.lensCorrectionProfileSearchIgnoreCameraModel)->default_value(params.lensCorrectionProfileSearchIgnoreCameraModel),
     "Automatic LCP Search considers only the camera maker and the lens name.")
    ("defaultFocalLength", po::value<double>(&options.defaultFocalLength)->default_value(options.defaultFocalLength),
     "Focal length in mm (or '-1' to unset).")
    ("defaultFieldOfView", po::value<double>(&options.defaultFieldOfView)->default_value(options.defaultFieldOfView),
     "Empirical value for the field of view in degrees (or '-1' to unset).")
    ("defaultFocalRatio", po::value<double>(&options.defaultFocalRatio)->default_value(options.defaultFocalRatio),
     "Ratio between the pixel X size on the sensor and the Y size.")
    ("defaultOffsetX", po::value<double>(&options.defaultOffsetX)->default_value(options.defaultOffsetX),
     "Default offset from the principal point X coordinate.")
    ("defaultOffsetY", po::value<double>(&options.defaultOffsetY)->default_value(options.defaultOffsetY),
     "Default offset from the principal point Y coordinate.")
    ("defaultCameraModel", po::value<std::string>(&defaultCameraModelName)->default_value(defaultCameraModelName),
     "Default camera model type (pinhole, equidistant, equirectangular).")
    ("defaultDistortionModel", po::value<std::string>(&defaultDistortionModelName)->default_value(defaultDistortionModelName),
     "Default Distortion model type (none, radialk1, radialk3, radialk3pt, radialbrown, fisheye, fisheye1).")
    ("groupCameraFallback", po::value<EGroupCameraFallback>(&options.groupCameraFallback)->default_value(options.groupCameraFallback),
     "Fallback grouping strategy when there is no serial number in the image metadata (global, folder, image).")
    ("viewIdMethod", po::value<sfmDataIO::EViewIdMethod>(&viewIdMethod)->default_value(viewIdMethod),
     "Allows to choose the way the viewID is generated (metadata, filename).")
    ("viewIdRegex", po::value<std::string>(&viewIdRegex)->default_value(viewIdRegex),
     "Regex used to catch number used as viewId in filename.")
    ("rawColorInterpretation", po::value<image::ERawColorInterpretation>(&params.rawColorInterpretation)->default_value(params.rawColorInterpretation),
     ("RAW color interpretation: " + image::ERawColorInterpretation_informations()).c_str())
    ("errorOnMissingColorProfile", po::value<bool>(&params.errorOnMissingColorProfile)->default_value(params.errorOnMissingColorProfile),
     "Rise an error if a DCP color profiles database is specified but no DCP file matches with the camera model (maker+name) extracted from metadata (only for raw images).")
    ("allowSingleView", po::value<bool>(&params.allowSingleView)->default_value(params.allowSingleView),
     "Allow the program to process a single view.");
    // clang-format on

    CmdLine cmdline("AliceVision listImages");
    cmdline.add(requiredParams);
    cmdline.add(optionalParams);
    if (!cmdline.execute(argc, argv))
    {
        return EXIT_FAILURE;
    }

    // set maxThreads
    HardwareContext hwc = cmdline.getHardwareContext();
    omp_set_num_threads(hwc.getMaxThreads());

    if (!defaultCameraModelName.empty())
        options.defaultCameraModel = camera::EINTRINSIC_stringToEnum(defaultCameraModelName);
    if (!defaultDistortionModelName.empty())
        options.defaultDistortionModel = camera::EDISTORTION_stringToEnum(defaultDistortionModelName);

    // Loop over all inputs
    std::unordered_set<std::string> allImages;
    for (const auto path : inputPaths)
    {
        // Find all images
        std::vector<std::string> images;
        if (!image::listImages(images, path))
        {
            continue;
        }

        // Add found images, removing duplicates
        allImages.insert(images.begin(), images.end());
    }

    // Copy to vector for OpenMP compatibility
    std::vector<std::string> allImagesItems(allImages.begin(), allImages.end());

    sfmData::SfMData sfmData;
    sfmData::Views& views = sfmData.getViews();

    // Create one view per path
    #pragma omp parallel for
    for (int i = 0; i < allImagesItems.size(); i++)
    {
        const std::string & path = allImagesItems[i];
        auto view = std::make_shared<sfmData::View>(path);
        
        sfmDataIO::bootstrapView(*view, viewIdMethod, viewIdRegex);

        #pragma omp critical
        {
            views.emplace(view->getViewId(), view);
        }
    }

    if (!cameraInit::initializeSfMData(sfmData, params))
    {
        return EXIT_FAILURE;
    }

    // store SfMData views & intrinsic data
    if (!sfmDataIO::save(sfmData, outSfMDataFilepath, sfmDataIO::ESfMData(sfmDataIO::ESfMData::VIEWS | sfmDataIO::ESfMData::INTRINSICS | sfmDataIO::ESfMData::EXTRINSICS)))
    {
        return EXIT_FAILURE;
    }
    
    return EXIT_SUCCESS;
}

