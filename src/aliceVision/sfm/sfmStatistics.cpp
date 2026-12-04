// This file is part of the AliceVision project.
// Copyright (c) 2020 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "sfmStatistics.hpp"

#include <aliceVision/sfm/pipeline/localization/SfMLocalizer.hpp>

#include <aliceVision/sfm/pipeline/regionsIO.hpp>
#include <aliceVision/sfm/pipeline/pairwiseMatchesIO.hpp>
#include <aliceVision/track/TracksBuilder.hpp>

#include <boost/json.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <string>
#include <vector>

namespace aliceVision {
namespace sfm {

void computeResidualsHistogram(const sfmData::SfMData& sfmData,
                               BoxStats<double>& outStats,
                               utils::Histogram<double>* outHistogram,
                               const std::set<IndexT>& specificViews)
{
    {
        // Init output params
        outStats = BoxStats<double>();
        if (outHistogram)
        {
            *outHistogram = utils::Histogram<double>();
        }
    }
    if (sfmData.getLandmarks().empty())
        return;

    // Collect residuals for each observation
    std::vector<double> vecResiduals;
    vecResiduals.reserve(sfmData.getLandmarks().size());

    for (const auto& track : sfmData.getLandmarks())
    {
        const aliceVision::sfmData::Observations& observations = track.second.getObservations();
        for (const auto& obs : observations)
        {
            if (!specificViews.empty())
            {
                if (specificViews.count(obs.first) == 0)
                    continue;
            }
            const sfmData::View& view = sfmData.getView(obs.first);
            const aliceVision::geometry::Pose3 pose = sfmData.getPose(view).getTransform();
            const std::shared_ptr<aliceVision::camera::IntrinsicBase> intrinsic = sfmData.getIntrinsics().find(view.getIntrinsicId())->second;
            const Vec2 residual = intrinsic->residual(pose, track.second.getX().homogeneous(), obs.second.getCoordinates());
            vecResiduals.push_back(residual.norm());
            // ALICEVISION_LOG_INFO("[AliceVision] sfmtstatistics::computeResidualsHistogram track: " << track.first << ", residual: " <<
            // residual.norm());
        }
    }

    // ALICEVISION_LOG_INFO("[AliceVision] sfmtstatistics::computeResidualsHistogram vecResiduals.size(): " << vec_residuals.size());

    if (vecResiduals.empty())
        return;

    outStats = BoxStats<double>(vecResiduals.begin(), vecResiduals.end());

    if (outHistogram)
    {
        // clamp the max residu:
        // - avoid errors in case of nonsense values
        // - focus on the important residu, the small ones
        const size_t maxValue = clamp(size_t(std::ceil(outStats.max)), size_t(1), size_t(30));
        *outHistogram = utils::Histogram<double>(0.0, maxValue, maxValue * 5);
        outHistogram->Add(vecResiduals.begin(), vecResiduals.end());
    }
}

void computeResidualsMeanMedian(const sfmData::SfMData& sfmData,
                            double & mean,
                            double & median,
                            const std::set<IndexT>& specificViews)
{
    mean = 0;
    median = 0;

    if (sfmData.getLandmarks().empty())
    {
        return;
    }

    // Collect residuals for each observation
    std::vector<double> vecResiduals;
    vecResiduals.reserve(sfmData.getLandmarks().size());

    for (const auto& track : sfmData.getLandmarks())
    {
        const aliceVision::sfmData::Observations& observations = track.second.getObservations();
        for (const auto& obs : observations)
        {
            if (!specificViews.empty() && specificViews.count(obs.first) == 0)
            {
                continue;
            }

            const sfmData::View& view = sfmData.getView(obs.first);
            const aliceVision::geometry::Pose3 pose = sfmData.getPose(view).getTransform();
            const aliceVision::camera::IntrinsicBase& intrinsic = sfmData.getIntrinsic(view.getIntrinsicId());
            const Vec2 residual = intrinsic.residual(pose, track.second.getX().homogeneous(), obs.second.getCoordinates());
            vecResiduals.push_back(residual.norm());
        }
    }

    if (vecResiduals.empty())
    {
        return;
    }

    BoxStats<double> stats(vecResiduals.begin(), vecResiduals.end());
    mean = stats.mean;
    median = stats.median;
}

void computeObservationsLengthsHistogram(const sfmData::SfMData& sfmData,
                                         BoxStats<double>& outStats,
                                         int& overallNbObservations,
                                         utils::Histogram<double>* outHistogram,
                                         const std::set<IndexT>& specificViews)
{
    {
        // Init output params
        outStats = BoxStats<double>();
        if (outHistogram)
        {
            *outHistogram = utils::Histogram<double>();
        }
    }
    if (sfmData.getLandmarks().empty())
        return;

    // Collect tracks size: number of 2D observations per 3D points
    std::vector<int> nbObservations;
    nbObservations.reserve(sfmData.getLandmarks().size());

    for (const auto& landmark : sfmData.getLandmarks())
    {
        const aliceVision::sfmData::Observations& observations = landmark.second.getObservations();
        if (!specificViews.empty())
        {
            int nbObsSpecificViews = 0;
            for (const auto& obs : observations)
            {
                if (specificViews.count(obs.first) == 1)
                {
                    ++nbObsSpecificViews;
                }
            }
            if (nbObsSpecificViews > 0)
            {
                nbObservations.push_back(observations.size());
            }
        }
        else
        {
            nbObservations.push_back(observations.size());
        }
        overallNbObservations += observations.size();
    }

    if (nbObservations.empty())
        return;

    outStats = BoxStats<double>(nbObservations.begin(), nbObservations.end());

    if (outHistogram)
    {
        // clamp the max to avoid errors in case of nonsense values
        const size_t maxValue = clamp(size_t(std::ceil(outStats.max) + 1), size_t(1), size_t(1000));
        *outHistogram = utils::Histogram<double>(0.0, maxValue, maxValue);
        outHistogram->Add(nbObservations.begin(), nbObservations.end());
    }
}

void computeLandmarksPerViewHistogram(const sfmData::SfMData& sfmData, BoxStats<double>& outStats, utils::Histogram<double>* outHistogram)
{
    {
        // Init output params
        outStats = BoxStats<double>();
        if (outHistogram)
        {
            *outHistogram = utils::Histogram<double>();
        }
    }
    if (sfmData.getLandmarks().empty())
        return;

    std::map<IndexT, int> nbLandmarksPerView;

    for (const auto& landmark : sfmData.getLandmarks())
    {
        for (const auto& obsIt : landmark.second.getObservations())
        {
            const auto& viewId = obsIt.first;
            auto it = nbLandmarksPerView.find(viewId);
            if (it != nbLandmarksPerView.end())
                ++(it->second);
            else
                it->second = 1;
        }
    }
    if (nbLandmarksPerView.empty())
        return;

    // Collect tracks size: number of 2D observations per 3D points
    std::vector<int> nbLandmarksPerViewVec;
    for (const auto& it : nbLandmarksPerView)
        nbLandmarksPerViewVec.push_back(it.second);

    outStats = BoxStats<double>(nbLandmarksPerViewVec.begin(), nbLandmarksPerViewVec.end());

    if (outHistogram)
    {
        const size_t nBins = 50;
        *outHistogram = utils::Histogram<double>(outStats.min, (outStats.max + 1), nBins);
        outHistogram->Add(nbLandmarksPerViewVec.begin(), nbLandmarksPerViewVec.end());
    }
}

void computeLandmarksPerView(const sfmData::SfMData& sfmData, std::vector<int>& outNbLandmarksPerView)
{
    {
        outNbLandmarksPerView.clear();
    }
    if (sfmData.getLandmarks().empty())
        return;

    std::map<IndexT, int> nbLandmarksPerView;

    for (const auto& landmark : sfmData.getLandmarks())
    {
        const aliceVision::sfmData::Observations& observations = landmark.second.getObservations();
        for (const auto& obs : observations)
        {
            auto it = nbLandmarksPerView.find(obs.first);
            if (it != nbLandmarksPerView.end())
                ++(it->second);
            else
                nbLandmarksPerView[obs.first] = 1;
        }
    }
    if (nbLandmarksPerView.empty())
        return;

    outNbLandmarksPerView.reserve(nbLandmarksPerView.size());
    for (const auto& viewIt : sfmData.getViews())
    {
        const auto it = nbLandmarksPerView.find(viewIt.first);
        int nbLandmarks = 0;
        if (it != nbLandmarksPerView.end())
            nbLandmarks = it->second;
        outNbLandmarksPerView.push_back(nbLandmarks);
    }
}

void computeFeatMatchPerView(const sfmData::SfMData& sfmData, std::vector<std::size_t>& outFeatPerView, std::vector<std::size_t>& outMatchPerView)
{
    const auto descTypesTmp = sfmData.getLandmarkDescTypes();
    const std::vector<feature::EImageDescriberType> describerTypes(descTypesTmp.begin(), descTypesTmp.end());

    // features reading
    feature::FeaturesPerView featuresPerView;
    if (!sfm::loadFeaturesPerView(featuresPerView, sfmData, sfmData.getFeaturesFolders(), describerTypes))
    {
        ALICEVISION_LOG_ERROR("Invalid features.");
        return;
    }

    // matches reading
    matching::PairwiseMatches pairwiseMatches;
    if (!sfm::loadPairwiseMatches(pairwiseMatches, sfmData, sfmData.getMatchesFolders(), describerTypes, 0, 0, true))
    {
        ALICEVISION_LOG_ERROR("Unable to load matches.");
        return;
    }

    track::TracksMap tracks;
    track::TracksPerView tracksPerView;

    track::TracksBuilder tracksBuilder;
    tracksBuilder.build(pairwiseMatches);
    tracksBuilder.exportToSTL(tracks);

    // Init tracksPerView to have an entry in the map for each view (even if there is no track at all)
    for (const auto& viewIt : sfmData.getViews())
    {
        // create an entry in the map
        tracksPerView[viewIt.first];
    }
    track::computeTracksPerView(tracks, tracksPerView);

    outFeatPerView.reserve(sfmData.getViews().size());
    outMatchPerView.reserve(sfmData.getViews().size());
    for (const auto& viewIt : sfmData.getViews())
    {
        const auto viewId = viewIt.first;

        if (featuresPerView.viewExist(viewId))
            outFeatPerView.push_back(featuresPerView.getNbFeatures(viewId));
        else
            outFeatPerView.push_back(0);

        if (tracksPerView.count(viewId))
            outMatchPerView.push_back(tracksPerView.at(viewId).size());
        else
            outMatchPerView.push_back(0);
    }
}

void computeScaleHistogram(const sfmData::SfMData& sfmData,
                           BoxStats<double>& outStats,
                           utils::Histogram<double>* outHistogram,
                           const std::set<IndexT>& specificViews)
{
    {
        // Init output params
        outStats = BoxStats<double>();
        if (outHistogram)
        {
            *outHistogram = utils::Histogram<double>();
        }
    }
    if (sfmData.getLandmarks().empty())
        return;

    // Collect tracks size: number of 2D observations per 3D points
    std::vector<double> vecScaleObservations;
    vecScaleObservations.reserve(sfmData.getLandmarks().size());
    for (const auto& landmark : sfmData.getLandmarks())
    {
        const aliceVision::sfmData::Observations& observations = landmark.second.getObservations();

        for (const auto& obs : observations)
        {
            if (!specificViews.empty())
            {
                if (specificViews.count(obs.first) == 0)
                    continue;
            }
            vecScaleObservations.push_back(obs.second.getScale());
        }
    }

    if (vecScaleObservations.empty())
        return;

    outStats = BoxStats<double>(vecScaleObservations.begin(), vecScaleObservations.end());

    if (outHistogram)
    {
        size_t maxValue = std::ceil(outStats.max);
        maxValue = clamp(maxValue, size_t(1), size_t(100)); // clamp max value in case of nonsense value
        *outHistogram = utils::Histogram<double>(0.0, double(maxValue), maxValue + 1);
        outHistogram->Add(vecScaleObservations.begin(), vecScaleObservations.end());
    }
}

void computeResidualsPerView(const sfmData::SfMData& sfmData,
                             int& nbViews,
                             std::vector<double>& nbResidualsPerViewMin,
                             std::vector<double>& nbResidualsPerViewMax,
                             std::vector<double>& nbResidualsPerViewMean,
                             std::vector<double>& nbResidualsPerViewMedian,
                             std::vector<double>& nbResidualsPerViewFirstQuartile,
                             std::vector<double>& nbResidualsPerViewThirdQuartile)
{
    if (sfmData.getLandmarks().empty())
        return;

    nbViews = sfmData.getViews().size();
    nbResidualsPerViewMin.resize(nbViews);
    nbResidualsPerViewMax.resize(nbViews);
    nbResidualsPerViewMean.resize(nbViews);
    nbResidualsPerViewMedian.resize(nbViews);
    nbResidualsPerViewFirstQuartile.resize(nbViews);
    nbResidualsPerViewThirdQuartile.resize(nbViews);

    // Collect residuals (number of residuals per 3D points) of all landmarks visible in each view
    std::map<IndexT, std::vector<double>> residualsPerView;

    for (const auto& landmark : sfmData.getLandmarks())
    {
        const aliceVision::sfmData::Observations& observations = landmark.second.getObservations();
        for (const auto& obs : observations)
        {
            const sfmData::View& view = sfmData.getView(obs.first);
            const aliceVision::geometry::Pose3 pose = sfmData.getPose(view).getTransform();
            const std::shared_ptr<aliceVision::camera::IntrinsicBase> intrinsic = sfmData.getIntrinsics().find(view.getIntrinsicId())->second;
            const Vec2 residual = intrinsic->residual(pose, landmark.second.getX().homogeneous(), obs.second.getCoordinates());
            residualsPerView[obs.first].push_back(residual.norm());
        }
    }

    std::vector<IndexT> viewKeys;
    for (const auto& v : sfmData.getViews())
        viewKeys.push_back(v.first);

#pragma omp parallel for
    for (int viewIdx = 0; viewIdx < nbViews; ++viewIdx)
    {
        const IndexT viewId = viewKeys[viewIdx];

        const auto it = residualsPerView.find(viewId);
        if (it == residualsPerView.end())
            continue;
        const std::vector<double>& residuals = it->second;
        BoxStats<double> residualStats(residuals.begin(), residuals.end());

        nbResidualsPerViewMin[viewIdx] = residualStats.min;
        nbResidualsPerViewMax[viewIdx] = residualStats.max;
        nbResidualsPerViewMean[viewIdx] = residualStats.mean;
        nbResidualsPerViewMedian[viewIdx] = residualStats.median;
        nbResidualsPerViewFirstQuartile[viewIdx] = residualStats.firstQuartile;
        nbResidualsPerViewThirdQuartile[viewIdx] = residualStats.thirdQuartile;
    }
}

void computeObservationsLengthsPerView(const sfmData::SfMData& sfmData,
                                       int& nbViews,
                                       std::vector<double>& nbObservationsLengthsPerViewMin,
                                       std::vector<double>& nbObservationsLengthsPerViewMax,
                                       std::vector<double>& nbObservationsLengthsPerViewMean,
                                       std::vector<double>& nbObservationsLengthsPerViewMedian,
                                       std::vector<double>& nbObservationsLengthsPerViewFirstQuartile,
                                       std::vector<double>& nbObservationsLengthsPerViewThirdQuartile)
{
    if (sfmData.getLandmarks().empty())
        return;

    nbViews = sfmData.getViews().size();
    nbObservationsLengthsPerViewMin.resize(nbViews);
    nbObservationsLengthsPerViewMax.resize(nbViews);
    nbObservationsLengthsPerViewMean.resize(nbViews);
    nbObservationsLengthsPerViewMedian.resize(nbViews);
    nbObservationsLengthsPerViewFirstQuartile.resize(nbViews);
    nbObservationsLengthsPerViewThirdQuartile.resize(nbViews);

    // Collect observations length (number of 2D observations per 3D points) of all landmarks visible in each view
    std::map<IndexT, std::vector<int>> observationLengthsPerView;

    for (const auto& landmark : sfmData.getLandmarks())
    {
        const aliceVision::sfmData::Observations& observations = landmark.second.getObservations();
        for (const auto& obs : observations)
        {
            observationLengthsPerView[obs.first].push_back(observations.size());
        }
    }

    std::vector<IndexT> viewKeys;
    for (const auto& v : sfmData.getViews())
        viewKeys.push_back(v.first);

#pragma omp parallel for
    for (int viewIdx = 0; viewIdx < nbViews; ++viewIdx)
    {
        const IndexT viewId = viewKeys[viewIdx];
        const std::vector<int>& nbObservations = observationLengthsPerView[viewId];
        BoxStats<double> observationsLengthsStats(nbObservations.begin(), nbObservations.end());

        nbObservationsLengthsPerViewMin[viewIdx] = observationsLengthsStats.min;
        nbObservationsLengthsPerViewMax[viewIdx] = observationsLengthsStats.max;
        nbObservationsLengthsPerViewMean[viewIdx] = observationsLengthsStats.mean;
        nbObservationsLengthsPerViewMedian[viewIdx] = observationsLengthsStats.median;
        nbObservationsLengthsPerViewFirstQuartile[viewIdx] = observationsLengthsStats.firstQuartile;
        nbObservationsLengthsPerViewThirdQuartile[viewIdx] = observationsLengthsStats.thirdQuartile;
    }
}

double quantile(const std::vector<double>& sortedValues, double fraction)
{
    const double position = fraction * static_cast<double>(sortedValues.size() - 1);
    const std::size_t lower = static_cast<std::size_t>(std::floor(position));
    const std::size_t upper = std::min(lower + 1, sortedValues.size() - 1);
    const double weight = position - static_cast<double>(lower);
    return (1.0 - weight) * sortedValues[lower] + weight * sortedValues[upper];
}

bool writeViewsStatistics(const sfmData::SfMData& sfmData, const std::string& outputFilename)
{
    // Collect the reprojection error of each observation, per view
    std::map<IndexT, std::vector<double>> residualsPerView;
    for (const auto& [landmarkId, landmark] : sfmData.getLandmarks())
    {
        for (const auto& [viewId, observation] : landmark.getObservations())
        {
            const sfmData::View& view = sfmData.getView(viewId);
            if (!sfmData.isPoseAndIntrinsicDefined(view))
            {
                continue;
            }

            const geometry::Pose3 pose = sfmData.getPose(view).getTransform();
            const camera::IntrinsicBase& intrinsic = sfmData.getIntrinsic(view.getIntrinsicId());
            const Vec2 residual = intrinsic.residual(pose, landmark.getX().homogeneous(), observation.getCoordinates());
            residualsPerView[viewId].push_back(residual.norm());
        }
    }

    // Sort views by frameId, then by viewId, for a readable output
    std::vector<std::pair<IndexT, IndexT>> frameAndViewIds;
    for (const auto& [viewId, view] : sfmData.getViews())
    {
        frameAndViewIds.emplace_back(view->getFrameId(), viewId);
    }
    std::sort(frameAndViewIds.begin(), frameAndViewIds.end());

    // Series along the frames of one camera, for the Curve Editor
    struct CameraSeries
    {
        boost::json::array frames;
        boost::json::array nbObservations;
        boost::json::array mean;
        boost::json::array minus1Sigma;
        boost::json::array plus1Sigma;
        boost::json::array minus3Sigma;
        boost::json::array plus3Sigma;
        boost::json::array reconstructed;
    };
    // Each camera of a rig gets its own series: their views share the frameIds
    std::map<std::string, CameraSeries> cameras;

    boost::json::array views;
    for (const auto& [frameId, viewId] : frameAndViewIds)
    {
        const sfmData::View& view = sfmData.getView(viewId);
        const bool isReconstructed = sfmData.isPoseAndIntrinsicDefined(view);

        boost::json::object item;
        item["viewId"] = viewId;
        item["frameId"] = frameId;
        item["reconstructed"] = isReconstructed;

        const auto it = residualsPerView.find(viewId);
        const std::size_t nbObservations = (it == residualsPerView.end()) ? 0 : it->second.size();
        item["nbObservedLandmarks"] = nbObservations;

        const std::string camera = view.isPartOfRig() && !view.isPoseIndependant()
                                     ? "rig " + std::to_string(view.getRigId()) + " camera " + std::to_string(view.getSubPoseId()) + " "
                                     : std::string();
        CameraSeries& series = cameras[camera];
        series.frames.push_back(frameId);
        series.nbObservations.push_back(nbObservations);
        series.reconstructed.push_back(isReconstructed ? "#4caf50" : "#f44336");

        if (nbObservations > 0)
        {
            // Sorted copy, to read the quantiles
            std::vector<double> residuals = it->second;
            std::sort(residuals.begin(), residuals.end());

            double sum = 0.0;
            for (const double r : residuals)
            {
                sum += r;
            }
            const double mean = sum / static_cast<double>(nbObservations);

            // Quantiles at the levels matching +/- 1 sigma and +/- 3 sigma of a normal distribution:
            // the residual under which the given fraction of the observations is
            const double minus1Sigma = quantile(residuals, 0.158655);
            const double plus1Sigma = quantile(residuals, 0.841345);
            const double minus3Sigma = quantile(residuals, 0.001350);
            const double plus3Sigma = quantile(residuals, 0.998650);

            boost::json::object error;
            error["mean"] = mean;
            error["minus1Sigma"] = minus1Sigma;
            error["plus1Sigma"] = plus1Sigma;
            error["minus3Sigma"] = minus3Sigma;
            error["plus3Sigma"] = plus3Sigma;
            item["reprojectionError"] = error;

            series.mean.push_back(mean);
            series.minus1Sigma.push_back(minus1Sigma);
            series.plus1Sigma.push_back(plus1Sigma);
            series.minus3Sigma.push_back(minus3Sigma);
            series.plus3Sigma.push_back(plus3Sigma);
        }
        else
        {
            // No reprojection error for this view: a missing value
            series.mean.push_back(nullptr);
            series.minus1Sigma.push_back(nullptr);
            series.plus1Sigma.push_back(nullptr);
            series.minus3Sigma.push_back(nullptr);
            series.plus3Sigma.push_back(nullptr);
        }

        views.push_back(item);
    }

    boost::json::array curves;
    boost::json::array bands;
    for (const auto& [camera, series] : cameras)
    {
        // Envelopes are drawn outermost first
        boost::json::array envelopes;
        envelopes.push_back(boost::json::object{{"lower", series.minus3Sigma}, {"upper", series.plus3Sigma}, {"opacity", 0.15}});
        envelopes.push_back(boost::json::object{{"lower", series.minus1Sigma}, {"upper", series.plus1Sigma}, {"opacity", 0.3}});

        curves.push_back(boost::json::object{
          {"name", camera + "reprojection error (px)"}, {"x", series.frames}, {"y", series.mean}, {"envelopes", envelopes}});
        curves.push_back(boost::json::object{{"name", camera + "observed landmarks"}, {"x", series.frames}, {"y", series.nbObservations}});
        bands.push_back(boost::json::object{{"name", camera + "reconstructed"}, {"x", series.frames}, {"colors", series.reconstructed}});
    }

    boost::json::object root;
    root["views"] = views;
    root["curves"] = curves;
    root["bands"] = bands;

    std::ofstream of(outputFilename);
    if (!of.is_open())
    {
        return false;
    }
    of << boost::json::serialize(root);
    return of.good();
}

}  // namespace sfm
}  // namespace aliceVision
