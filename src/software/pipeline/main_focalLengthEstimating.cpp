// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/camera/Pinhole.hpp>
#include <aliceVision/camera/camera.hpp>
#include <aliceVision/cmdline/cmdline.hpp>
#include <aliceVision/feature/imageDescriberCommon.hpp>
#include <aliceVision/matchingImageCollection/GeometricInfo.hpp>
#include <aliceVision/sfm/pipeline/calibrating/FocalLengthEstimator.hpp>
#include <aliceVision/sfm/pipeline/pairwiseMatchesIO.hpp>
#include <aliceVision/sfm/pipeline/regionsIO.hpp>
#include <aliceVision/sfmDataIO/sfmDataIO.hpp>
#include <aliceVision/system/Logger.hpp>
#include <aliceVision/system/main.hpp>

#include <boost/program_options.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <map>
#include <random>
#include <set>

// These constants define the current software version.
// They must be updated when the command line is changed.
#define ALICEVISION_SOFTWARE_VERSION_MAJOR 1
#define ALICEVISION_SOFTWARE_VERSION_MINOR 0

using namespace aliceVision;
namespace po = boost::program_options;
namespace fs = std::filesystem;

/// Load the matrices of all the chunks
bool loadFilters(const std::string& folder, matchingImageCollection::PairwiseGeometricInfo& infos)
{
    if (!fs::is_directory(folder))
    {
        ALICEVISION_LOG_ERROR("The filters folder '" << folder << "' does not exist.");
        return false;
    }

    for (const auto& entry : fs::directory_iterator(folder))
    {
        const std::string filename = entry.path().filename().string();
        if (!entry.is_regular_file() || filename.rfind("matches_", 0) != 0 || entry.path().extension() != ".json")
        {
            continue;
        }

        matchingImageCollection::PairwiseGeometricInfo chunkInfos;
        if (!matchingImageCollection::loadGeometricInfos(entry.path().string(), chunkInfos))
        {
            ALICEVISION_LOG_ERROR("Unable to load the filters from '" << entry.path().string() << "'.");
            return false;
        }
        infos.insert(chunkInfos.begin(), chunkInfos.end());
    }

    if (infos.empty())
    {
        ALICEVISION_LOG_ERROR("No filter found in '" << folder << "'.");
        return false;
    }
    return true;
}

/// True if the focal length can be estimated: only for the pinhole cameras which are neither locked nor calibrated
bool isFocalLengthEstimable(const camera::IntrinsicBase& intrinsic)
{
    const auto* pinhole = dynamic_cast<const camera::Pinhole*>(&intrinsic);
    return pinhole != nullptr && !pinhole->isLocked() && !pinhole->isScaleLocked() &&
           pinhole->getInitializationMode() != camera::EInitMode::CALIBRATED;
}

/// True if the distortion of the intrinsic is already known: it is kept as is
bool isKnownDistortion(const camera::Pinhole& intrinsic)
{
    return intrinsic.getUndistortion() != nullptr || intrinsic.isDistortionLocked() || intrinsic.hasNonZeroDistortionParams();
}

/// Set the focal length. The known distortion is converted, so that the distortion of the image does not change
void updateFocalLength(camera::Pinhole& intrinsic, const Vec2& scale)
{
    const Vec2 previousScale = intrinsic.getScale();
    if (previousScale.y() > 0.0 && intrinsic.hasNonZeroDistortionParams())
    {
        std::vector<double> params = intrinsic.getDistortionParams();
        const double ratio = scale.y() / previousScale.y();
        const camera::EDISTORTION type = intrinsic.getDistortion()->getType();
        if (type == camera::EDISTORTION::DISTORTION_RADIALK1 || type == camera::EDISTORTION::DISTORTION_RADIALK3 ||
            type == camera::EDISTORTION::DISTORTION_BROWN)
        {
            for (std::size_t i = 0; i < params.size(); ++i)
            {
                // k1, k2, k3 multiply r^2, r^4, r^6. The tangential coefficients of the Brown model multiply r^2
                params[i] *= std::pow(ratio, (i < 3) ? 2.0 * (i + 1) : 1.0);
            }
            intrinsic.setDistortionParams(params);
        }
        else
        {
            ALICEVISION_LOG_WARNING("The distortion parameters can't be converted to the new focal length, they are not modified.");
        }
    }

    intrinsic.setScale(scale);
    intrinsic.setInitialScale(scale);
    intrinsic.setInitializationMode(camera::EInitMode::ESTIMATED);
}

/// Set the first radial coefficient. The type of the distortion is kept if it has this coefficient
void updateDistortion(camera::Pinhole& intrinsic, double k1)
{
    const auto distortion = intrinsic.getDistortion();
    const camera::EDISTORTION type = distortion ? distortion->getType() : camera::EDISTORTION::DISTORTION_NONE;
    if (type != camera::EDISTORTION::DISTORTION_RADIALK1 && type != camera::EDISTORTION::DISTORTION_RADIALK3 &&
        type != camera::EDISTORTION::DISTORTION_BROWN)
    {
        intrinsic.setDistortionObject(camera::createDistortion(camera::EDISTORTION::DISTORTION_RADIALK1));
    }
    std::vector<double> params(intrinsic.getDistortionParamsSize(), 0.0);
    params.at(0) = k1;
    intrinsic.setDistortionParams(params);
    intrinsic.setDistortionInitializationMode(camera::EInitMode::ESTIMATED);
}

int aliceVision_main(int argc, char** argv)
{
    // command-line parameters
    std::string sfmDataFilename;
    std::string outputFilename;
    std::string filtersFolder;
    std::vector<std::string> featuresFolders;
    std::vector<std::string> matchesFolders;
    std::string describerTypesName = feature::EImageDescriberType_enumToString(feature::EImageDescriberType::SIFT);
    sfm::FocalLengthEstimatorParams params;
    int randomSeed = std::mt19937::default_seed;

    // clang-format off
    po::options_description requiredParams("Required parameters");
    requiredParams.add_options()
        ("input,i", po::value<std::string>(&sfmDataFilename)->required(),
         "SfMData file.")
        ("output,o", po::value<std::string>(&outputFilename)->required(),
         "Output SfMData file, with the estimated intrinsics.")
        ("filters", po::value<std::string>(&filtersFolder)->required(),
         "Folder containing the fundamental matrices estimated by geometricFilterEstimating.")
        ("featuresFolders,f", po::value<std::vector<std::string>>(&featuresFolders)->multitoken()->required(),
         "Path to folder(s) containing the extracted features.")
        ("matchesFolders,m", po::value<std::vector<std::string>>(&matchesFolders)->multitoken()->required(),
         "Path to folder(s) in which the matches given to geometricFilterEstimating are stored.");

    po::options_description optionalParams("Optional parameters");
    optionalParams.add_options()
        ("describerTypes,d", po::value<std::string>(&describerTypesName)->default_value(describerTypesName),
         feature::EImageDescriberType_informations().c_str())
        ("estimateDistortion", po::value<bool>(&params.estimateDistortion)->default_value(params.estimateDistortion),
         "Estimate the first radial distortion coefficient with the focal length. "
         "It is ignored if the intrinsic already has a distortion.")
        ("maxError", po::value<double>(&params.maxError)->default_value(params.maxError),
         "Maximum epipolar error (in pixels) of the matches used by the estimation.")
        ("maxUncertainty", po::value<double>(&params.maxUncertainty)->default_value(params.maxUncertainty),
         "The intrinsic is not modified if the standard deviation of its focal length, relative to the focal length, is greater.")
        ("maxPairs", po::value<std::size_t>(&params.maxPairs)->default_value(params.maxPairs),
         "Maximum number of pairs of images used for each intrinsic.")
        ("randomSeed", po::value<int>(&randomSeed)->default_value(randomSeed),
         "This seed value will generate a sequence using a linear random generator. Set -1 to use a random seed.");
    // clang-format on

    CmdLine cmdline("AliceVision focalLengthEstimating");
    cmdline.add(requiredParams);
    cmdline.add(optionalParams);
    if (!cmdline.execute(argc, argv))
    {
        return EXIT_FAILURE;
    }

    if (!(params.maxError > 0.0) || !(params.maxUncertainty > 0.0) || params.maxPairs == 0)
    {
        ALICEVISION_LOG_ERROR("maxError, maxUncertainty and maxPairs must be positive.");
        return EXIT_FAILURE;
    }

    std::mt19937 randomNumberGenerator(randomSeed == -1 ? std::random_device()() : randomSeed);

    sfmData::SfMData sfmData;
    if (!sfmDataIO::load(sfmData, sfmDataFilename, sfmDataIO::ESfMData::ALL))
    {
        ALICEVISION_LOG_ERROR("The input SfMData file '" << sfmDataFilename << "' cannot be read.");
        return EXIT_FAILURE;
    }

    const std::vector<feature::EImageDescriberType> describerTypes = feature::EImageDescriberType_stringToEnums(describerTypesName);

    matchingImageCollection::PairwiseGeometricInfo geometricInfos;
    if (!loadFilters(filtersFolder, geometricInfos))
    {
        return EXIT_FAILURE;
    }

    matching::PairwiseMatches pairwiseMatches;
    if (!sfm::loadPairwiseMatches(pairwiseMatches, sfmData, matchesFolders, describerTypes, 0, 0, false))
    {
        ALICEVISION_LOG_ERROR("Unable to load matches.");
        return EXIT_FAILURE;
    }

    // Group the pairs by intrinsic. The pairs of two different intrinsics are not used
    std::map<IndexT, std::vector<Pair>> pairsPerIntrinsic;
    std::set<IndexT> viewIds;

    for (const auto& [pair, info] : geometricInfos)
    {
        if (info.type != matchingImageCollection::EGeometricFilterType::FUNDAMENTAL_MATRIX)
        {
            ALICEVISION_LOG_ERROR("The filters must be fundamental matrices.");
            return EXIT_FAILURE;
        }

        // Skip pairs that do not have matches or whose views are not in the SfMData
        if (!pairwiseMatches.count(pair) || !sfmData.getViews().count(pair.first) || !sfmData.getViews().count(pair.second))
        {
            continue;
        }

        // Skip pairs whose intrinsic is not suitable for focal length estimation
        const IndexT intrinsicId = sfmData.getView(pair.first).getIntrinsicId();
        const camera::IntrinsicBase* intrinsic = sfmData.getIntrinsicPtr(intrinsicId);
        if (intrinsic == nullptr || intrinsicId != sfmData.getView(pair.second).getIntrinsicId() || !isFocalLengthEstimable(*intrinsic))
        {
            continue;
        }

        // Add the pair to the list of pairs for this intrinsic and record the view IDs
        pairsPerIntrinsic[intrinsicId].push_back(pair);
        viewIds.insert(pair.first);
        viewIds.insert(pair.second);
    }

    feature::RegionsPerView regionsPerView;
    if (!viewIds.empty() && !sfm::loadRegionsPerView(regionsPerView, sfmData, featuresFolders, describerTypes, viewIds))
    {
        ALICEVISION_LOG_ERROR("Unable to load the features.");
        return EXIT_FAILURE;
    }

    std::size_t nbEstimated = 0;
    for (const auto& [intrinsicId, intrinsicPtr] : sfmData.getIntrinsics())
    {
        if (!isFocalLengthEstimable(*intrinsicPtr))
        {
            ALICEVISION_LOG_INFO("Intrinsic " << intrinsicId << ": the focal length is not estimated, it is locked, already calibrated or not a pinhole camera.");
            continue;
        }

        camera::Pinhole& intrinsic = dynamic_cast<camera::Pinhole&>(*intrinsicPtr);

        // An existing distortion is kept as is
        const bool knownDistortion = isKnownDistortion(intrinsic);
        if (knownDistortion && params.estimateDistortion)
        {
            ALICEVISION_LOG_WARNING("Intrinsic " << intrinsicId << ": estimateDistortion is ignored because the distortion is already known or locked. "
                                                 << "Only the focal length is estimated.");
        }
        const std::string distortionAdvice = knownDistortion
                                               ? "The distortion of the input is kept."
                                               : "Enable estimateDistortion or provide the distortion.";

        // The radial model is not valid for an anamorphic lens: its distortion must be known
        const bool isAnamorphic = std::abs(intrinsic.getPixelAspectRatio() - 1.0) > 1e-3;
        const bool isDistortionFixed = intrinsic.getUndistortion() != nullptr || intrinsic.isDistortionLocked();
        if (isAnamorphic && !isDistortionFixed)
        {
            ALICEVISION_LOG_WARNING("Intrinsic " << intrinsicId << ": the focal length can't be estimated and is not modified: the distortion of an "
                                                 << "anamorphic lens can't be estimated here. Calibrate it with a lens grid, or lock it.");
            continue;
        }

        // Points relative to the principal point, with square pixels
        const Vec2 center = intrinsic.getPrincipalPoint();
        const double pixelRatio = intrinsic.getPixelAspectRatio();
        // geometricFilterEstimating removes the distortion in the same way
        const bool undistort = intrinsic.isValid() && intrinsic.hasDistortion();
        const auto toSquarePixels = [&](const Vec2& pixel) -> Vec2 {
            const Vec2 centered = (undistort ? intrinsic.getUndistortedPixel(pixel) : pixel) - center;
            return Vec2(centered.x() * pixelRatio, centered.y());
        };
        Mat3 fromSquarePixels = Mat3::Identity();
        fromSquarePixels(0, 0) = 1.0 / pixelRatio;
        fromSquarePixels(0, 2) = center.x();
        fromSquarePixels(1, 2) = center.y();

        std::vector<sfm::FocalLengthPair> pairs;
        const auto itPairs = pairsPerIntrinsic.find(intrinsicId);
        if (itPairs != pairsPerIntrinsic.end())
        {
            for (const Pair& viewPair : itPairs->second)
            {
                const matchingImageCollection::PairGeometricInfo& info = geometricInfos.at(viewPair);
                const matching::MatchesPerDescType& matches = pairwiseMatches.at(viewPair);

                sfm::FocalLengthPair pair;
                pair.viewI = viewPair.first;
                pair.viewJ = viewPair.second;
                pair.F = fromSquarePixels.transpose() * Mat3(info.model) * fromSquarePixels;
                pair.threshold = info.threshold;
                pair.xI.resize(2, matches.getNbAllMatches());
                pair.xJ.resize(2, matches.getNbAllMatches());
                Mat::Index column = 0;
                for (const auto& [descType, descMatches] : matches)
                {
                    const feature::Regions& regionsI = regionsPerView.getRegions(viewPair.first, descType);
                    const feature::Regions& regionsJ = regionsPerView.getRegions(viewPair.second, descType);
                    for (const matching::IndMatch& match : descMatches)
                    {
                        pair.xI.col(column) = toSquarePixels(regionsI.GetRegionPosition(match._i));
                        pair.xJ.col(column) = toSquarePixels(regionsJ.GetRegionPosition(match._j));
                        ++column;
                    }
                }
                pairs.push_back(std::move(pair));
            }
        }

        sfm::FocalLengthEstimatorParams intrinsicParams = params;
        intrinsicParams.estimateDistortion = params.estimateDistortion && !knownDistortion;
        // A locked distortion without effect may only be a default value: check it if the radial model is valid
        intrinsicParams.isDistortionCalibrated =
          isDistortionFixed && (isAnamorphic || intrinsic.getUndistortion() != nullptr || intrinsic.hasNonZeroDistortionParams());
        const double halfDiagonal = 0.5 * std::hypot(intrinsic.w() * pixelRatio, intrinsic.h());
        const double previousFocal = intrinsic.getScale().y();
        const sfm::FocalLengthEstimation estimation =
          sfm::estimateFocalLength(pairs, halfDiagonal, previousFocal, intrinsicParams, randomNumberGenerator);

        const double fromPixelsToMillimeters = intrinsic.sensorWidth() / std::max(intrinsic.w(), intrinsic.h());

        if (!estimation.success)
        {
            ALICEVISION_LOG_WARNING("Intrinsic " << intrinsicId << ": the focal length can't be estimated and is not modified: " << estimation.message
                                                 << ".");
            if (estimation.distortionDetected)
            {
                ALICEVISION_LOG_WARNING("\t- " << (knownDistortion ? "remaining " : "") << "distortion of " << estimation.cornerDisplacement
                                                             << " pixels in the corners. " << distortionAdvice);
            }
            if (estimation.focal > 0.0 && estimation.nbPairs > 0)
            {
                ALICEVISION_LOG_INFO("\t- rejected focal length: " << estimation.focal * fromPixelsToMillimeters << " mm, uncertainty "
                                                                  << 100.0 * estimation.focalUncertainty << " %");
            }
            continue;
        }

        updateFocalLength(intrinsic, Vec2(estimation.focal / pixelRatio, estimation.focal));
        if (intrinsicParams.estimateDistortion)
        {
            updateDistortion(intrinsic, estimation.k1);
        }
        ++nbEstimated;

        ALICEVISION_LOG_INFO("Intrinsic " << intrinsicId << ":\n"
                                          << "\t- focal length: " << estimation.focal * fromPixelsToMillimeters
                                          << " mm, " << estimation.focal << " pixels\n"
                                          << "\t- uncertainty: " << 100.0 * estimation.focalUncertainty << " %\n"
                                          << "\t- previous focal length: " << ((previousFocal > 0.0) ? previousFocal * fromPixelsToMillimeters : -1.0)
                                          << " mm\n"
                                          << "\t- k1: " << estimation.k1 << " +/- " << estimation.k1Uncertainty << " ("
                                          << estimation.cornerDisplacement << " pixels in the corners)\n"
                                          << "\t- median epipolar error: " << estimation.medianError << " pixels\n"
                                          << "\t- used " << estimation.nbMatches << " matches in " << estimation.nbPairs << " pairs of "
                                          << estimation.nbViews << " views");
        if (estimation.distortionDetected)
        {
            ALICEVISION_LOG_WARNING("Intrinsic " << intrinsicId << ": the images seem to have a distortion of " << estimation.cornerDisplacement
                                                 << " pixels in the corners"
                                                 << (knownDistortion ? " in addition to the known one" : "")
                                                 << ", which makes the focal length less accurate. "
                                                 << distortionAdvice);
        }
    }

    ALICEVISION_LOG_INFO("Focal length estimated for " << nbEstimated << " intrinsic(s) over " << sfmData.getIntrinsics().size() << ".");

    if (!sfmDataIO::save(sfmData, outputFilename, sfmDataIO::ESfMData::ALL))
    {
        ALICEVISION_LOG_ERROR("Unable to write the SfMData file '" << outputFilename << "'.");
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
