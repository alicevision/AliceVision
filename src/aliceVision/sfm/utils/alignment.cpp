// This file is part of the AliceVision project.
// Copyright (c) 2016 AliceVision contributors.
// Copyright (c) 2012 openMVG contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/system/Logger.hpp>
#include <aliceVision/sfm/utils/alignment.hpp>
#include <aliceVision/geometry/lie.hpp>
#include <aliceVision/geometry/rigidTransformation3D.hpp>
#include <aliceVision/stl/regex.hpp>
#include <aliceVision/feature/regionsFactory.hpp>
#include <aliceVision/matching/MatchesCollections.hpp>

#include <boost/accumulators/accumulators.hpp>
#include <boost/accumulators/statistics.hpp>
#include <boost/lexical_cast.hpp>

#include <boost/algorithm/string/split.hpp>
#include <boost/algorithm/string/classification.hpp>
#include <boost/lexical_cast.hpp>

#include <algorithm>
#include <array>
#include <set>
#include <regex>
#include <numeric>

#include <aliceVision/numeric/gps.hpp>

namespace bacc = boost::accumulators;

namespace aliceVision {
namespace sfm {

std::istream& operator>>(std::istream& in, MarkerWithCoord& marker)
{
    std::string token(std::istreambuf_iterator<char>(in), {});
    std::vector<std::string> markerCoord;
    boost::split(markerCoord, token, boost::algorithm::is_any_of(":="));
    if (markerCoord.size() != 2)
        throw std::invalid_argument("Failed to parse MarkerWithCoord from: " + token);
    marker.id = boost::lexical_cast<int>(markerCoord.front());

    std::vector<std::string> coord;
    boost::split(coord, markerCoord.back(), boost::algorithm::is_any_of(",;_"));
    if (coord.size() != 3)
        throw std::invalid_argument("Failed to parse Marker coordinates from: " + markerCoord.back());

    for (int i = 0; i < 3; ++i)
    {
        marker.coord(i) = boost::lexical_cast<double>(coord[i]);
    }
    return in;
}

std::ostream& operator<<(std::ostream& os, const MarkerWithCoord& marker)
{
    os << marker.id << ":" << marker.coord(0) << "," << marker.coord(1) << "," << marker.coord(2);
    return os;
}

std::istream& operator>>(std::istream& in, MarkerDistance& markerDistance)
{
    std::string token(std::istreambuf_iterator<char>(in), {});
    std::vector<std::string> values;
    boost::split(values, token, boost::algorithm::is_any_of(":="));
    if (values.size() != 3)
        throw std::invalid_argument("Failed to parse MarkerDistance from: " + token);

    markerDistance.idA = boost::lexical_cast<int>(values[0]);
    markerDistance.idB = boost::lexical_cast<int>(values[1]);
    markerDistance.distance = boost::lexical_cast<double>(values[2]);
    return in;
}

std::ostream& operator<<(std::ostream& os, const MarkerDistance& markerDistance)
{
    os << markerDistance.idA << ":" << markerDistance.idB << ":" << markerDistance.distance;
    return os;
}

bool computeSimilarityFromCommonViews(const sfmData::SfMData& sfmDataA,
                                      const sfmData::SfMData& sfmDataB,
                                      const std::vector<std::pair<IndexT, IndexT>>& commonViewIds,
                                      std::mt19937& randomNumberGenerator,
                                      double* out_S,
                                      Mat3* out_R,
                                      Vec3* out_t)
{
    assert(out_S != nullptr);
    assert(out_R != nullptr);
    assert(out_t != nullptr);

    std::vector<std::pair<IndexT, IndexT>> reconstructedCommonViewIds;
    for (const auto& c : commonViewIds)
    {
        if (sfmDataA.isPoseAndIntrinsicDefined(c.first) && sfmDataB.isPoseAndIntrinsicDefined(c.second))
        {
            reconstructedCommonViewIds.emplace_back(c);
        }
    }

    if (reconstructedCommonViewIds.empty())
    {
        ALICEVISION_LOG_WARNING("Cannot compute similarities without common view.");
        return false;
    }

    // Move input point in appropriate container
    Mat xA(3, reconstructedCommonViewIds.size());
    Mat xB(3, reconstructedCommonViewIds.size());
    for (std::size_t i = 0; i < reconstructedCommonViewIds.size(); ++i)
    {
        auto viewIdPair = reconstructedCommonViewIds[i];
        xA.col(i) = sfmDataA.getPose(sfmDataA.getView(viewIdPair.first)).getTransform().center();
        xB.col(i) = sfmDataB.getPose(sfmDataB.getView(viewIdPair.second)).getTransform().center();
    }

    if (reconstructedCommonViewIds.size() == 1)
    {
        *out_S = 1.0;
        *out_R = Mat3::Identity();
        *out_t = xB.col(0) - xA.col(0);
        return true;
    }


    // Compute rigid transformation p'i = S R pi + t
    double S;
    Vec3 t;
    Mat3 R;
    std::vector<std::size_t> inliers;

    if (!aliceVision::geometry::ACRansac_FindRTS(xA, xB, randomNumberGenerator, S, t, R, inliers, true))
        return false;

    ALICEVISION_LOG_DEBUG("There are " << reconstructedCommonViewIds.size() << " common cameras and " << inliers.size()
                                       << " were used to compute the similarity transform.");


    //Check if selected point cloud have enough information to give a correct information
    Eigen::Vector3d meanA = Eigen::Vector3d::Zero();
    Eigen::Vector3d meanB = Eigen::Vector3d::Zero();

    for (auto item : inliers)
    {
        meanA += xA.col(item);
        meanB += xB.col(item);
    }

    meanA /= inliers.size();
    meanB /= inliers.size();

    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (auto item : inliers)
    {
        cov += (xA.col(item) - meanA) * (xB.col(item) - meanA).transpose();
    }

    Eigen::JacobiSVD<Eigen::Matrix3d, ComputeFullU | ComputeFullV> svd(cov);
    double ratio = svd.singularValues()[0] / svd.singularValues()[1];
    if (ratio < 1e3)
    {
        *out_S = S;
        *out_R = R;
        *out_t = t;

        return true;
    }

    ALICEVISION_LOG_INFO("Trajectory seems to be singular. Use another algorithm.");


    // If point cloud is badly conditioned let's try to add some
    // Points from the axis
    // Move input point in appropriate container
    xA = Mat(3, reconstructedCommonViewIds.size() * 4);
    xB = Mat(3, reconstructedCommonViewIds.size() * 4);
    for (std::size_t i = 0; i < reconstructedCommonViewIds.size(); ++i)
    {
        auto viewIdPair = reconstructedCommonViewIds[i];
        auto poseA = sfmDataA.getPose(sfmDataA.getView(viewIdPair.first)).getTransform();
        auto poseB = sfmDataB.getPose(sfmDataB.getView(viewIdPair.second)).getTransform();


        poseA = poseA.transformSRt(S,Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero());
        poseA = poseA.inverse();
        poseB = poseB.inverse();

        xA.col(i * 4 + 0) = poseA(Eigen::Vector3d::Zero());
        xA.col(i * 4 + 1) = poseA(Eigen::Vector3d::UnitX());
        xA.col(i * 4 + 2) = poseA(Eigen::Vector3d::UnitY());
        xA.col(i * 4 + 3) = poseA(Eigen::Vector3d::UnitZ());

        xB.col(i * 4 + 0) = poseB(Eigen::Vector3d::Zero());
        xB.col(i * 4 + 1) = poseB(Eigen::Vector3d::UnitX());
        xB.col(i * 4 + 2) = poseB(Eigen::Vector3d::UnitY());
        xB.col(i * 4 + 3) = poseB(Eigen::Vector3d::UnitZ());
    }

    inliers.clear();
    double nS = 1.0;
    Eigen::Vector3d nt;
    Eigen::Matrix3d nR;
    if (!aliceVision::geometry::ACRansac_FindRTS(xA, xB, randomNumberGenerator, nS, nt, nR, inliers, true))
    {
        return false;
    }

    geometry::Pose3 p;
    p = p.transformSRt(S, R, t);

    *out_S = S * nS;
    *out_R = nR;
    *out_t = nt;

    return true;
}

bool computeSimilarityFromCommonCameras_singleViewId(const sfmData::SfMData& sfmDataA,
                                                     const sfmData::SfMData& sfmDataB,
                                                     double* out_S,
                                                     Mat3* out_R,
                                                     Vec3* out_t)
{
    assert(out_S != nullptr);
    assert(out_R != nullptr);
    assert(out_t != nullptr);

    std::vector<IndexT> commonViewIds;
    getCommonViewsWithPoses(sfmDataA, sfmDataB, commonViewIds);
    ALICEVISION_LOG_DEBUG("Found " << commonViewIds.size() << " common views.");

    std::vector<IndexT> reconstructedCommonViewIds;
    for (IndexT id : commonViewIds)
    {
        if (sfmDataA.isPoseAndIntrinsicDefined(id) && sfmDataB.isPoseAndIntrinsicDefined(id))
        {
            reconstructedCommonViewIds.emplace_back(id);
        }
    }

    if (reconstructedCommonViewIds.size() != 1)
    {
        ALICEVISION_LOG_ERROR("Incompatible number of common reconstructed views ("<<reconstructedCommonViewIds.size()<<")");
        return false;
    }

    IndexT viewId = reconstructedCommonViewIds[0];

    geometry::Pose3 poseA = sfmDataA.getPose(sfmDataA.getView(viewId)).getTransform();
    geometry::Pose3 poseB = sfmDataB.getPose(sfmDataB.getView(viewId)).getTransform();

    geometry::Pose3 result = (poseA.inverse() * poseB).inverse();
    *out_S = 1.0; // We can't estimate scale here
    *out_R = result.rotation();
    *out_t = poseB.center() - result.rotation() * poseA.center();

    return true;
}

bool computeSimilarityFromCommonCameras_viewId(const sfmData::SfMData& sfmDataA,
                                               const sfmData::SfMData& sfmDataB,
                                               std::mt19937& randomNumberGenerator,
                                               double* out_S,
                                               Mat3* out_R,
                                               Vec3* out_t)
{
    assert(out_S != nullptr);
    assert(out_R != nullptr);
    assert(out_t != nullptr);

    std::vector<IndexT> commonViewIds;
    getCommonViewsWithPoses(sfmDataA, sfmDataB, commonViewIds);
    ALICEVISION_LOG_DEBUG("Found " << commonViewIds.size() << " common views.");

    std::vector<std::pair<IndexT, IndexT>> commonViewIds_pairs;
    for (IndexT id : commonViewIds)
    {
        commonViewIds_pairs.push_back(std::make_pair(id, id));
    }
    return computeSimilarityFromCommonViews(sfmDataA, sfmDataB, commonViewIds_pairs, randomNumberGenerator, out_S, out_R, out_t);
}

bool computeSimilarityFromCommonCameras_poseId(const sfmData::SfMData& sfmDataA,
                                               const sfmData::SfMData& sfmDataB,
                                               std::mt19937& randomNumberGenerator,
                                               double* out_S,
                                               Mat3* out_R,
                                               Vec3* out_t)
{
    assert(out_S != nullptr);
    assert(out_R != nullptr);
    assert(out_t != nullptr);

    std::vector<IndexT> commonPoseIds;
    getCommonPoseId(sfmDataA, sfmDataB, commonPoseIds);
    ALICEVISION_LOG_DEBUG("Found " << commonPoseIds.size() << " common views.");
    if (commonPoseIds.empty())
    {
        ALICEVISION_LOG_WARNING("Cannot compute similarities without common pose.");
        return false;
    }

    // Move input point in appropriate container
    Mat xA(3, commonPoseIds.size());
    Mat xB(3, commonPoseIds.size());
    for (std::size_t i = 0; i < commonPoseIds.size(); ++i)
    {
        const IndexT poseId = commonPoseIds[i];
        xA.col(i) = sfmDataA.getAbsolutePose(poseId).getTransform().center();
        xB.col(i) = sfmDataB.getAbsolutePose(poseId).getTransform().center();
    }
    if (commonPoseIds.size() == 1)
    {
        *out_S = 1.0;
        *out_R = Mat3::Identity();
        *out_t = xB.col(0) - xA.col(0);
        return true;
    }

    // Compute rigid transformation p'i = S R pi + t
    double S;
    Vec3 t;
    Mat3 R;
    std::vector<std::size_t> inliers;

    if (!aliceVision::geometry::ACRansac_FindRTS(xA, xB, randomNumberGenerator, S, t, R, inliers, true))
        return false;

    ALICEVISION_LOG_DEBUG("There are " << commonPoseIds.size() << " common camera poses and " << inliers.size()
                                       << " were used to compute the similarity transform.");

    *out_S = S;
    *out_R = R;
    *out_t = t;

    return true;
}

std::map<std::string, IndexT> retrieveMatchingFilepath(const sfmData::SfMData& sfmData, const std::string& filePatternMatching)
{
    std::set<std::string> duplicates;
    std::map<std::string, IndexT> uniqueFileparts;
    for (auto& viewIt : sfmData.getViews())
    {
        const std::string& imagePath = viewIt.second->getImage().getImagePath();
        std::string cumulatedValues;
        if (filePatternMatching.empty())
        {
            cumulatedValues = imagePath;
        }
        else
        {
            std::regex re(filePatternMatching);
            std::smatch matches;
            if (std::regex_match(imagePath, matches, re))
            {
                for (int i = 1; i < matches.size(); ++i)
                {
                    const std::ssub_match& submatch = matches[i];
                    cumulatedValues += submatch.str();
                }
            }
        }
        ALICEVISION_LOG_TRACE("retrieveMatchingFilepath: " << imagePath << " -> " << cumulatedValues);
        // An empty key identifies nothing: never match on it
        if (cumulatedValues.empty())
        {
            continue;
        }
        auto it = uniqueFileparts.find(cumulatedValues);
        if (it != uniqueFileparts.end())
        {
            duplicates.insert(cumulatedValues);
        }
        else
        {
            uniqueFileparts[cumulatedValues] = viewIt.first;
        }
    }
    for (const std::string& d : duplicates)
    {
        uniqueFileparts.erase(d);
    }
    return uniqueFileparts;
}

void matchViewsByFilePattern(const sfmData::SfMData& sfmDataA,
                             const sfmData::SfMData& sfmDataB,
                             const std::string& filePatternMatching,
                             std::vector<std::pair<IndexT, IndexT>>& out_commonViewIds)
{
    out_commonViewIds.clear();
    std::map<std::string, IndexT> filepathValuesA = retrieveMatchingFilepath(sfmDataA, filePatternMatching);
    std::map<std::string, IndexT> filepathValuesB = retrieveMatchingFilepath(sfmDataB, filePatternMatching);

    using P = std::pair<std::string, IndexT>;
    std::vector<P> commonMetadataValues;
    std::set_intersection(filepathValuesA.begin(),
                          filepathValuesA.end(),  // already sorted
                          filepathValuesB.begin(),
                          filepathValuesB.end(),  // already sorted
                          std::back_inserter(commonMetadataValues),
                          [](const P& p1, const P& p2) { return p1.first < p2.first; });

    for (const P& p : commonMetadataValues)
    {
        out_commonViewIds.emplace_back(filepathValuesA.at(p.first), filepathValuesB.at(p.first));
    }
}

bool computeSimilarityFromCommonCameras_imageFileMatching(const sfmData::SfMData& sfmDataA,
                                                          const sfmData::SfMData& sfmDataB,
                                                          const std::string& filePatternMatching,
                                                          std::mt19937& randomNumberGenerator,
                                                          double* out_S,
                                                          Mat3* out_R,
                                                          Vec3* out_t)
{
    assert(out_S != nullptr);
    assert(out_R != nullptr);
    assert(out_t != nullptr);

    std::vector<std::pair<IndexT, IndexT>> commonViewIds;
    matchViewsByFilePattern(sfmDataA, sfmDataB, filePatternMatching, commonViewIds);

    ALICEVISION_LOG_DEBUG("Found " << commonViewIds.size() << " common views.");

    return computeSimilarityFromCommonViews(sfmDataA, sfmDataB, commonViewIds, randomNumberGenerator, out_S, out_R, out_t);
}

std::map<std::string, IndexT> retrieveUniqueMetadataValues(const sfmData::SfMData& sfmData, const std::vector<std::string>& metadataList)
{
    std::set<std::string> duplicates;
    std::map<std::string, IndexT> uniqueMetadataValues;
    for (auto& viewIt : sfmData.getViews())
    {
        const std::map<std::string, std::string>& m = viewIt.second->getImage().getMetadata();
        std::string cumulatedValues;
        for (const std::string& k : metadataList)
        {
            const auto mIt = m.find(k);
            if (mIt != m.end())
                cumulatedValues += mIt->second;
        }
        ALICEVISION_LOG_TRACE("retrieveUniqueMetadataValues: " << viewIt.second->getImage().getImagePath() << " -> " << cumulatedValues);
        // An empty key identifies nothing: never match on it
        if (cumulatedValues.empty())
        {
            continue;
        }
        auto it = uniqueMetadataValues.find(cumulatedValues);
        if (it != uniqueMetadataValues.end())
        {
            duplicates.insert(cumulatedValues);
        }
        else
        {
            uniqueMetadataValues[cumulatedValues] = viewIt.first;
        }
    }
    for (const std::string& d : duplicates)
    {
        uniqueMetadataValues.erase(d);
    }
    return uniqueMetadataValues;
}

void matchViewsByMetadataMatching(const sfmData::SfMData& sfmDataA,
                                  const sfmData::SfMData& sfmDataB,
                                  const std::vector<std::string>& metadataList,
                                  std::vector<std::pair<IndexT, IndexT>>& out_commonViewIds)
{
    out_commonViewIds.clear();
    std::map<std::string, IndexT> metadataValuesA = retrieveUniqueMetadataValues(sfmDataA, metadataList);
    std::map<std::string, IndexT> metadataValuesB = retrieveUniqueMetadataValues(sfmDataB, metadataList);

    using P = std::pair<std::string, IndexT>;
    std::vector<P> commonMetadataValues;
    std::set_intersection(metadataValuesA.begin(),
                          metadataValuesA.end(),  // already sorted
                          metadataValuesB.begin(),
                          metadataValuesB.end(),  // already sorted
                          std::back_inserter(commonMetadataValues),
                          [](const P& p1, const P& p2) { return p1.first < p2.first; });
    for (const P& p : commonMetadataValues)
    {
        out_commonViewIds.emplace_back(metadataValuesA.at(p.first), metadataValuesB.at(p.first));
    }
}

bool computeSimilarityFromCommonCameras_metadataMatching(const sfmData::SfMData& sfmDataA,
                                                         const sfmData::SfMData& sfmDataB,
                                                         const std::vector<std::string>& metadataList,
                                                         std::mt19937& randomNumberGenerator,
                                                         double* out_S,
                                                         Mat3* out_R,
                                                         Vec3* out_t)
{
    assert(out_S != nullptr);
    assert(out_R != nullptr);
    assert(out_t != nullptr);

    std::vector<std::pair<IndexT, IndexT>> commonViewIds;
    matchViewsByMetadataMatching(sfmDataA, sfmDataB, metadataList, commonViewIds);

    ALICEVISION_LOG_DEBUG("Found " << commonViewIds.size() << " common views.");

    return computeSimilarityFromCommonViews(sfmDataA, sfmDataB, commonViewIds, randomNumberGenerator, out_S, out_R, out_t);
}

/**
 * @return map<pair<DescType, markerId>, landmarkId>
 */
std::map<std::pair<feature::EImageDescriberType, int>, IndexT> getUniqueMarkers(const sfmData::SfMData& sfmDataA)
{
    std::set<std::pair<feature::EImageDescriberType, int>> duplicates;
    std::map<std::pair<feature::EImageDescriberType, int>, IndexT> markers;

    for (const auto& landmarkIt : sfmDataA.getLandmarks())
    {
        if (isMarker(landmarkIt.second.getDescType()))
        {
            const auto p = std::make_pair(landmarkIt.second.getDescType(), landmarkIt.second.getRgb().r());
            if (markers.find(p) == markers.end())
            {
                markers[p] = landmarkIt.first;
            }
            else
            {
                duplicates.insert(p);  // multiple usages
            }
        }
    }
    for (const auto& d : duplicates)
    {
        markers.erase(d);
    }
    return markers;
}

bool computeSimilarityFromCommonMarkers(const sfmData::SfMData& sfmDataA,
                                        const sfmData::SfMData& sfmDataB,
                                        std::mt19937& randomNumberGenerator,
                                        double* out_S,
                                        Mat3* out_R,
                                        Vec3* out_t)
{
    assert(out_S != nullptr);
    assert(out_R != nullptr);
    assert(out_t != nullptr);

    std::map<std::pair<feature::EImageDescriberType, int>, IndexT> markers_A = getUniqueMarkers(sfmDataA);
    std::map<std::pair<feature::EImageDescriberType, int>, IndexT> markers_B = getUniqueMarkers(sfmDataB);

    using P = std::pair<std::pair<feature::EImageDescriberType, int>, IndexT>;
    std::vector<P> commonMarkers;
    std::set_intersection(markers_A.begin(),
                          markers_A.end(),  // already sorted
                          markers_B.begin(),
                          markers_B.end(),  // already sorted
                          std::back_inserter(commonMarkers),
                          [](const P& p1, const P& p2) { return p1.first < p2.first; });

    ALICEVISION_LOG_DEBUG("Found " << commonMarkers.size() << " common markers.");
    if (commonMarkers.empty())
    {
        ALICEVISION_LOG_WARNING("Cannot compute similarities without common marker.");
        return false;
    }

    std::map<IndexT, std::pair<IndexT, IndexT>> commonLandmarks;
    for (auto& m : commonMarkers)
    {
        auto& markerLandmarks = commonLandmarks[m.first.second];
        markerLandmarks.first = markers_A.at(m.first);
        markerLandmarks.second = markers_B.at(m.first);
    }

    // Move input point in appropriate container
    Mat xA(3, commonLandmarks.size());
    Mat xB(3, commonLandmarks.size());
    auto it = commonLandmarks.begin();
    for (std::size_t i = 0; i < commonLandmarks.size(); ++i, ++it)
    {
        const std::pair<IndexT, IndexT>& commonLandmark = it->second;
        xA.col(i) = sfmDataA.getLandmarks().at(commonLandmark.first).getX();
        xB.col(i) = sfmDataB.getLandmarks().at(commonLandmark.second).getX();
    }

    if (commonLandmarks.size() == 1)
    {
        *out_S = 1.0;
        *out_R = Mat3::Identity();
        *out_t = xB.col(0) - xA.col(0);
        return true;
    }

    // Compute rigid transformation p'i = S R pi + t
    double S;
    Vec3 t;
    Mat3 R;
    std::vector<std::size_t> inliers;

    if (!aliceVision::geometry::ACRansac_FindRTS(xA, xB, randomNumberGenerator, S, t, R, inliers, true))
        return false;

    ALICEVISION_LOG_DEBUG("There are " << commonLandmarks.size() << " common markers and " << inliers.size()
                                       << " were used to compute the similarity transform.");

    *out_S = S;
    *out_R = R;
    *out_t = t;

    return true;
}

bool computeSimilarityFromCommonLandmarks(const sfmData::SfMData& sfmDataA,
                                        const sfmData::SfMData& sfmDataB,
                                        std::mt19937& randomNumberGenerator,
                                        double* out_S,
                                        Mat3* out_R,
                                        Vec3* out_t)
{
    // Create map (viewId, featureId) -> landmarkId for sfmDataA
    std::map<Pair, IndexT> mapViewFeatureToLandmarkId;
    for (const auto & plandmark : sfmDataA.getLandmarks())
    {
        for (const auto & pobs : plandmark.second.getObservations())
        {
            Pair viewFeature = {pobs.first, pobs.second.getFeatureId()};
            mapViewFeatureToLandmarkId[viewFeature] = plandmark.first;
        }
    }

    std::map<IndexT, IndexT> mapLandmarkAtoLandmarkB;
    for (const auto & plandmark : sfmDataB.getLandmarks())
    {
        for (const auto & pobs : plandmark.second.getObservations())
        {
            Pair viewFeature = {pobs.first, pobs.second.getFeatureId()};

            auto found = mapViewFeatureToLandmarkId.find(viewFeature);
            if (found == mapViewFeatureToLandmarkId.end())
            {
                continue;
            }

            mapLandmarkAtoLandmarkB[found->second] = plandmark.first;
        }
    }

    // Move input point in appropriate container
    Mat xA(3, mapLandmarkAtoLandmarkB.size());
    Mat xB(3, mapLandmarkAtoLandmarkB.size());

    int count = 0;
    for (auto & pair : mapLandmarkAtoLandmarkB)
    {
        xA.col(count) = sfmDataA.getLandmarks().at(pair.first).getX();
        xB.col(count) = sfmDataB.getLandmarks().at(pair.second).getX();
        count++;
    }

    // Compute rigid transformation p'i = S R pi + t
    double S;
    Vec3 t;
    Mat3 R;
    std::vector<std::size_t> inliers;

    if (!aliceVision::geometry::ACRansac_FindRTS(xA, xB, randomNumberGenerator, S, t, R, inliers, true))
    {
        ALICEVISION_LOG_DEBUG("Failed to compute similarity transform from markers.");
        return false;
    }

    ALICEVISION_LOG_DEBUG("There are " << mapLandmarkAtoLandmarkB.size() << " common landmarks and " << inliers.size()
                                       << " were used to compute the similarity transform.");

    *out_S = S;
    *out_R = R;
    *out_t = t;

    return true;
}

bool computeSimilarityFromCommonLandmarks(const sfmData::SfMData& sfmDataA,
                                          const sfmData::SfMData& sfmDataB,
                                          const matching::PairwiseMatches& pairwiseMatches,
                                          std::mt19937& randomNumberGenerator,
                                          double* out_S,
                                          Mat3* out_R,
                                          Vec3* out_t,
                                          std::vector<std::pair<IndexT, IndexT>>* out_inlierMatchedLandmarks)
{
    // Create map (viewId, featureId) -> landmarkId for both sfmData
    std::map<Pair, IndexT> mapViewFeatureToLandmarkId;
    for (const auto & plandmark : sfmDataA.getLandmarks())
    {
        for (const auto & pobs : plandmark.second.getObservations())
        {
            Pair viewFeature = {pobs.first, pobs.second.getFeatureId()};
            mapViewFeatureToLandmarkId[viewFeature] = plandmark.first;
        }
    }

    for (const auto & plandmark : sfmDataB.getLandmarks())
    {
        for (const auto & pobs : plandmark.second.getObservations())
        {
            Pair viewFeature = {pobs.first, pobs.second.getFeatureId()};
            mapViewFeatureToLandmarkId[viewFeature] = plandmark.first;
        }
    }

    std::set<std::pair<IndexT, IndexT>> landmarkUniquePairs;
    // For all pairs of views in the matches:
    for (const auto & pairMatches : pairwiseMatches)
    {
        Pair pairViews = pairMatches.first;

        // Determine which view belongs to sfmDataA and which to sfmDataB
        // Only pairs with exactly one view in each sfmData can link landmarks of A to landmarks of B
        const bool firstInA = sfmDataA.getViews().count(pairViews.first) > 0;
        const bool firstInB = sfmDataB.getViews().count(pairViews.first) > 0;
        const bool secondInA = sfmDataA.getViews().count(pairViews.second) > 0;
        const bool secondInB = sfmDataB.getViews().count(pairViews.second) > 0;

        bool reverse = false;
        if (firstInA && !firstInB && secondInB && !secondInA)
        {
            reverse = true;
        }
        else if (!(firstInB && !firstInA && secondInA && !secondInB))
        {
            continue;
        }

        // For all descriptor types:
        for (const auto & pDescMatches : pairMatches.second)
        {
            // For all matches:
            for (const auto & match : pDescMatches.second)
            {
                Pair lookup;

                // Check if the first feature is associated to a landmark
                lookup.first = pairViews.first;
                lookup.second = match._i;
                auto itl1 = mapViewFeatureToLandmarkId.find(lookup);
                if (itl1 == mapViewFeatureToLandmarkId.end())
                {
                    continue;
                }

                // Check if the second feature is associated to a landmark
                lookup.first = pairViews.second;
                lookup.second = match._j;
                auto itl2 = mapViewFeatureToLandmarkId.find(lookup);
                if (itl2 == mapViewFeatureToLandmarkId.end())
                {
                    continue;
                }

                std::pair<IndexT, IndexT> pairOfLandmarks;

                if (reverse)
                {
                    pairOfLandmarks = std::make_pair(itl1->second, itl2->second);
                }
                else
                {
                    pairOfLandmarks = std::make_pair(itl2->second, itl1->second);
                }

                landmarkUniquePairs.insert(pairOfLandmarks);
            }
        }
    }

    // Transform set to vector for easier manipulation
    std::vector<std::pair<IndexT, IndexT>> landmarkPairs(landmarkUniquePairs.begin(), landmarkUniquePairs.end());

    ALICEVISION_LOG_INFO("Matched landmarks: " << landmarkPairs.size());

    if (landmarkPairs.size() < 3)
    {
        ALICEVISION_LOG_INFO("Not enough matched landmarks between both sfmData to compute an alignment");
        return false;
    }

    // Move input points into appropriate containers
    Mat xA(3, landmarkPairs.size());
    Mat xB(3, landmarkPairs.size());

    int count = 0;
    for (const auto & pair : landmarkPairs)
    {
        xA.col(count) = sfmDataA.getLandmarks().at(pair.first).getX();
        xB.col(count) = sfmDataB.getLandmarks().at(pair.second).getX();
        count++;
    }

    // Compute rigid transformation p'i = S R pi + t
    double S;
    Vec3 t;
    Mat3 R;
    std::vector<std::size_t> inliers;

    if (!aliceVision::geometry::ACRansac_FindRTS(xA, xB, randomNumberGenerator, S, t, R, inliers, true))
    {
        ALICEVISION_LOG_INFO("Cannot find alignment");
        return false;
    }

    ALICEVISION_LOG_INFO("Inliers for SIM(3): " << inliers.size());

    *out_S = S;
    *out_R = R;
    *out_t = t;

    if (out_inlierMatchedLandmarks != nullptr)
    {
        out_inlierMatchedLandmarks->clear();
        out_inlierMatchedLandmarks->reserve(inliers.size());
        for (const auto & inlier : inliers)
        {
            out_inlierMatchedLandmarks->push_back(landmarkPairs[inlier]);
        }
    }

    return true;
}

bool computeSimilarityFromPairs(const std::vector<Vec3> & ptsA,
                                const std::vector<Vec3> & ptsB,
                                std::mt19937& randomNumberGenerator,
                                double* out_S,
                                Mat3* out_R,
                                Vec3* out_t)
{
    // Move input point in appropriate container
    Mat xA(3, ptsA.size());
    Mat xB(3, ptsB.size());

    int count = 0;
    for (auto & p : ptsA)
    {
        xA.col(count) = p;
        count++;
    }

    count = 0;
    for (auto & p : ptsB)
    {
        xB.col(count) = p;
        count++;
    }

    // Compute rigid transformation p'i = S R pi + t
    double S;
    Vec3 t;
    Mat3 R;
    std::vector<std::size_t> inliers;

    if (!aliceVision::geometry::ACRansac_FindRTS(xA, xB, randomNumberGenerator, S, t, R, inliers, true))
    {
        ALICEVISION_LOG_DEBUG("Failed to compute similarity transform from point pairs.");
        return false;
    }

    ALICEVISION_LOG_DEBUG("There are " << ptsA.size() << " common points and " << inliers.size()
                                       << " were used to compute the similarity transform.");

    *out_S = S;
    *out_R = R;
    *out_t = t;

    return true;
}

bool computeNewCoordinateSystemFromPairs(const sfmData::SfMData& sfmDataA,
                                        const sfmData::SfMData& sfmDataB,
                                        std::mt19937& randomNumberGenerator,
                                        double* out_S,
                                        Mat3* out_R,
                                        Vec3* out_t)
{
    //create map featureId, landmarkId
    std::map<IndexT, IndexT> mapFeatureIdToLandmarkId;
    for (const auto & plandmark : sfmDataA.getLandmarks())
    {
        for (const auto & pobs : plandmark.second.getObservations())
        {
            IndexT featureId = pobs.second.getFeatureId();
            mapFeatureIdToLandmarkId[featureId] = plandmark.first;
        }
    }

    std::map<IndexT, IndexT> mapLandmarkAtoLandmarkB;
    for (const auto & plandmark : sfmDataB.getLandmarks())
    {
        for (const auto & pobs : plandmark.second.getObservations())
        {
            IndexT featureId = pobs.second.getFeatureId();

            auto found = mapFeatureIdToLandmarkId.find(featureId);
            if (found == mapFeatureIdToLandmarkId.end())
            {
                continue;
            }

            mapLandmarkAtoLandmarkB[found->second] = plandmark.first;
        }
    }

    // Move input point in appropriate container
    Mat xA(3, mapLandmarkAtoLandmarkB.size());
    Mat xB(3, mapLandmarkAtoLandmarkB.size());

    int count = 0;
    for (auto & pair : mapLandmarkAtoLandmarkB)
    {
        xA.col(count) = sfmDataA.getLandmarks().at(pair.first).getX();
        xB.col(count) = sfmDataB.getLandmarks().at(pair.second).getX();
        count++;
    }

    // Compute rigid transformation p'i = S R pi + t
    double S;
    Vec3 t;
    Mat3 R;
    std::vector<std::size_t> inliers;

    if (!aliceVision::geometry::ACRansac_FindRTS(xA, xB, randomNumberGenerator, S, t, R, inliers, true))
    {
        return false;
    }

    ALICEVISION_LOG_DEBUG("There are " << mapLandmarkAtoLandmarkB.size() << " common markers and " << inliers.size()
                                       << " were used to compute the similarity transform.");

    *out_S = S;
    *out_R = R;
    *out_t = t;

    return true;
}

/**
 * Image orientation CCW
 */
double orientationToRotationDegree(sfmData::EEXIFOrientation orientation)
{
    switch (orientation)
    {
        case sfmData::EEXIFOrientation::RIGHT:       // 8
            return 90.0;                             // CCW
        case sfmData::EEXIFOrientation::LEFT:        // 6
            return 270.0;                            // CCW
        case sfmData::EEXIFOrientation::UPSIDEDOWN:  // 3
            return 180.0;
        case sfmData::EEXIFOrientation::NONE:
        default:
            return 0.0;
    }
    return 0.0;
}

void computeNewCoordinateSystemFromCamerasXAxis(const sfmData::SfMData& sfmData, double& out_S, Mat3& out_R, Vec3& out_t)
{
    out_S = 1.0;
    out_R = Mat3::Identity();
    out_t = Vec3::Zero();

    // mean of the camera centers
    Vec3 meanCameraCenter = Vec3::Zero(3, 1);
    // Compute mean of the rotation X component
    Eigen::Vector3d meanRx = Eigen::Vector3d::Zero();
    Eigen::Vector3d meanRy = Eigen::Vector3d::Zero();

    std::size_t validPoses = 0;
    for (auto& viewIt : sfmData.getViews())
    {
        const sfmData::View& view = *viewIt.second.get();

        if (sfmData.isPoseAndIntrinsicDefined(view))
        {
            const sfmData::EEXIFOrientation orientation = view.getImage().getMetadataOrientation();
            const sfmData::CameraPose camPose = sfmData.getPose(view);
            const geometry::Pose3& p = camPose.getTransform();

            // Rotation of image
            Mat3 R_image = Eigen::AngleAxisd(degreeToRadian(orientationToRotationDegree(orientation)), Vec3(0, 0, 1)).toRotationMatrix();

            Eigen::Vector3d oriented_X = R_image * Eigen::Vector3d::UnitX();
            Eigen::Vector3d oriented_Y = R_image * Eigen::Vector3d::UnitY();

            // The X direction is in the "viewed" image
            // If we use the raw X, it will be in the image without the orientation
            // We need to use this orientation to make sure the X spans the horizontal plane.
            const Eigen::Vector3d rX = p.rotation().transpose() * oriented_X;
            const Eigen::Vector3d rY = p.rotation().transpose() * oriented_Y;

            meanRx += rX;
            meanRy += rY;

            meanCameraCenter += p.center();
            ++validPoses;
        }
    }
    if (validPoses == 0)
    {
        return;
    }

    meanRx /= validPoses;
    meanRy /= validPoses;
    meanCameraCenter /= validPoses;

    size_t count = 0;
    double rms = 0.0;
    // Compute covariance matrix of the rotation X component
    Eigen::Matrix3d C = Eigen::Matrix3d::Zero();
    for (auto& viewIt : sfmData.getViews())
    {
        const sfmData::View& view = *viewIt.second.get();

        if (sfmData.isPoseAndIntrinsicDefined(view))
        {
            const sfmData::EEXIFOrientation orientation = view.getImage().getMetadataOrientation();
            const sfmData::CameraPose camPose = sfmData.getPose(view);
            const geometry::Pose3& p = camPose.getTransform();

            Mat3 R_image = Eigen::AngleAxisd(degreeToRadian(orientationToRotationDegree(orientation)), Vec3(0, 0, 1)).toRotationMatrix();
            Eigen::Vector3d oriented_X = R_image * Eigen::Vector3d::UnitX();

            const Eigen::Vector3d rX = p.rotation().transpose() * oriented_X;
            C += (rX - meanRx) * (rX - meanRx).transpose();

            count++;
        }
    }

    if (count > 1)
    {
        C = C / double(count - 1);
    }

    Eigen::EigenSolver<Eigen::Matrix3d> solver(C, true);

    // Warning, eigenvalues are not sorted ...
    Vec3 evalues = solver.eigenvalues().real();
    Vec3 aevalues = evalues.cwiseAbs();

    std::vector<int> indices(evalues.size());
    std::iota(indices.begin(), indices.end(), 0);
    std::sort(indices.begin(), indices.end(), [&](int i, int j) { return evalues[i] < evalues[j]; });
    int minCol = indices[0];

    // Make sure we have a clear unique small eigen value
    double ratio1 = evalues[indices[2]] / evalues[indices[0]];
    double ratio2 = evalues[indices[2]] / evalues[indices[1]];
    double unicity = ratio1 / ratio2;
    double largest = std::abs(evalues[indices[2]]);

    ALICEVISION_LOG_DEBUG("computeNewCoordinateSystemFromCamerasXAxis: eigenvalues: " << solver.eigenvalues());
    ALICEVISION_LOG_DEBUG("computeNewCoordinateSystemFromCamerasXAxis: eigenvectors: " << solver.eigenvectors());
    ALICEVISION_LOG_DEBUG("computeNewCoordinateSystemFromCamerasXAxis: unicity: " << unicity);
    ALICEVISION_LOG_DEBUG("computeNewCoordinateSystemFromCamerasXAxis: largest eigen value: " << largest);

    // We assume that the X axis of all or majority of the cameras are on a plane.
    // The covariance is a flat ellipsoid and the min axis is our candidate Y axis.
    Eigen::Vector3d nullestSpace = solver.eigenvectors().col(minCol).real();
    Eigen::Vector3d referenceAxis = Eigen::Vector3d::UnitY();

    if (std::abs(unicity) < 10.0 || largest < 1e-2)
    {
        ALICEVISION_LOG_DEBUG("Algorithm did not find a clear axis. Align with raw Y.");
        nullestSpace = meanRy;
    }

    // Compute the rotation which rotates nullestSpace onto unitY
    out_R = Matrix3d(Quaterniond().setFromTwoVectors(nullestSpace, referenceAxis));
    const double d = (out_R * meanRy).normalized().dot(Eigen::Vector3d::UnitY());
    const bool inverseDirection = (d < 0.0);
    // We have an ambiguity on the Y direction, so if our Y axis is not aligned with the Y axis of the scene
    // we inverse the axis.
    if (inverseDirection)
    {
        nullestSpace = -nullestSpace;
        out_R = Matrix3d(Quaterniond().setFromTwoVectors(nullestSpace, referenceAxis));
    }

    out_S = 1.0;
    out_t = -out_R * meanCameraCenter;
}

void computeNewCoordinateSystemFromCameras(const sfmData::SfMData& sfmData, double& out_S, Mat3& out_R, Vec3& out_t)
{
    const std::size_t nbCameras = sfmData.getPoses().size();
    Mat3X vCamCenter(3, nbCameras);

    // Compute the mean of the point cloud
    Vec3 meanCameraCenter = Vec3::Zero();

    Vec3::Index ncol = 0;
    for (const auto& [_, pose] : sfmData.getPoses().valueRange())
    {
        const Vec3 center = pose.getTransform().center();
        vCamCenter.col(ncol) = center;
        meanCameraCenter += center;
        ++ncol;
    }
    meanCameraCenter /= nbCameras;

    // Compute standard deviation
    double stddev = 0;
    for (Vec3::Index i = 0; i < vCamCenter.cols(); ++i)
    {
        Vec3 camCenterMean = vCamCenter.col(i) - meanCameraCenter;
        stddev += camCenterMean.transpose() * camCenterMean;
    }
    stddev /= nbCameras;
    if (stddev < 1e-12)  // If there is no translation change
    {
        stddev = 1.0;
    }

    // Make sure the point cloud is centered and scaled to unit deviation
    for (Vec3::Index i = 0; i < vCamCenter.cols(); ++i)
    {
        vCamCenter.col(i) = (vCamCenter.col(i) - meanCameraCenter) / stddev;
    }

    // Plane fitting of the centered point cloud
    // using Singular Value Decomposition (SVD)
    Eigen::JacobiSVD<Mat> svd(vCamCenter.transpose(), Eigen::ComputeFullV);
    Eigen::Vector3d n = svd.matrixV().col(2);

    // Normal vector sign can't really be estimated. Just make sure it's the positive Y half sphere
    if (n(1) < 0)
    {
        n = -n;
    }

    // We want ideal normal to be the Y axis
    out_R = Matrix3d(Quaterniond().setFromTwoVectors(n, Eigen::Vector3d::UnitY()));
    out_S = 1.0 / sqrt(stddev);
    out_t = -out_S * out_R * meanCameraCenter;
}

IndexT getViewIdFromExpression(const sfmData::SfMData& sfmData, const std::string& camName)
{
    IndexT viewId = -1;

    std::regex cameraRegex = simpleFilterToRegex_noThrow(camName);

    try
    {
        viewId = boost::lexical_cast<IndexT>(camName);
        if (!sfmData.getViews().count(viewId))
        {
            bool found = false;
            // check if this view is an ancestor of a view
            for (auto pv : sfmData.getViews())
            {
                for (auto ancestor : pv.second->getAncestors())
                {
                    if (ancestor == viewId)
                    {
                        viewId = pv.first;
                        found = true;
                        break;
                    }
                }

                if (found)
                {
                    break;
                }
            }

            if (!found)
            {
                viewId = -1;
            }
        }
    }
    catch (const boost::bad_lexical_cast&)
    {
        viewId = -1;
    }

    if (viewId == -1)
    {
        for (const auto& view : sfmData.getViews())
        {
            const std::string path = view.second->getImage().getImagePath();
            if (std::regex_match(path, cameraRegex))
            {
                viewId = view.second->getViewId();
                break;
            }
        }
    }

    if (viewId == -1)
        throw std::invalid_argument("The camera name \"" + camName + "\" is not found in the sfmData.");
    else if (!sfmData.isPoseAndIntrinsicDefined(viewId))
        throw std::invalid_argument("The camera \"" + camName + "\" exists in the sfmData but is not reconstructed.");

    return viewId;
}

IndexT getCenterCameraView(const sfmData::SfMData& sfmData)
{
    using namespace boost::accumulators;
    accumulator_set<double, stats<tag::mean>> accX, accY, accZ;

    for (auto& [_, pose] : sfmData.getPoses().valueRange())
    {
        const auto& c = pose.getTransform().center();
        accX(c(0));
        accY(c(1));
        accZ(c(2));
    }
    const Vec3 camerasCenter(extract::mean(accX), extract::mean(accY), extract::mean(accZ));

    double minDist = std::numeric_limits<double>::max();
    IndexT centerViewId = UndefinedIndexT;
    for (auto& viewIt : sfmData.getViews())
    {
        const sfmData::View& v = *viewIt.second;
        if (!sfmData.isPoseAndIntrinsicDefined(v))
            continue;
        const auto& pose = sfmData.getPose(v);
        const double dist = (pose.getTransform().center() - camerasCenter).norm();

        if (dist < minDist)
        {
            minDist = dist;
            centerViewId = v.getViewId();
        }
    }
    return centerViewId;
}

void computeNewCoordinateSystemFromSingleCamera(const sfmData::SfMData& sfmData, const IndexT viewId, double& out_S, Mat3& out_R, Vec3& out_t)
{
    sfmData::EEXIFOrientation orientation = sfmData.getView(viewId).getImage().getMetadataOrientation();
    ALICEVISION_LOG_TRACE("computeNewCoordinateSystemFromSingleCamera orientation: " << int(orientation));

    Mat3 R_image = Eigen::AngleAxisd(degreeToRadian(orientationToRotationDegree(orientation)), Vec3(0, 0, 1)).toRotationMatrix();

    out_R = R_image.transpose() * sfmData.getAbsolutePose(viewId).getTransform().rotation();

    out_t = -out_R * sfmData.getAbsolutePose(viewId).getTransform().center();
    out_S = 1.0;
}

void computeNewCoordinateSystemFromLandmarks(const sfmData::SfMData& sfmData,
                                             const std::vector<feature::EImageDescriberType>& imageDescriberTypes,
                                             double& out_S,
                                             Mat3& out_R,
                                             Vec3& out_t)
{
    Mat3X vX(3, sfmData.getLandmarks().size());

    std::size_t landmarksCount = 0;

    Vec3 meanPoints = Vec3::Zero(3, 1);
    std::size_t nbMeanLandmarks = 0;

    for (const auto& landmark : sfmData.getLandmarks())
    {
        if (!imageDescriberTypes.empty() &&
            std::find(imageDescriberTypes.begin(), imageDescriberTypes.end(), landmark.second.getDescType()) == imageDescriberTypes.end())
        {
            continue;
        }
        const Vec3& position = landmark.second.getX();
        vX.col(landmarksCount++) = position;
        meanPoints += position;
    }
    vX.conservativeResize(3, landmarksCount);
    meanPoints /= landmarksCount;

    const std::size_t cacheSize = 10000;
    const double percentile = 0.99;
    using namespace boost::accumulators;
    using AccumulatorMax = accumulator_set<double, stats<tag::tail_quantile<right>>>;
    AccumulatorMax accDist(tag::tail<right>::cache_size = cacheSize);

    // Center the point cloud in [0;0;0]
    for (int i = 0; i < landmarksCount; ++i)
    {
        vX.col(i) -= meanPoints;
        accDist(vX.col(i).norm());
    }

    // Perform an svd over vX*vXT (var-covar)
    const Mat3 dum = vX.leftCols(nbMeanLandmarks) * vX.leftCols(nbMeanLandmarks).transpose();
    Eigen::JacobiSVD<Mat3> svd(dum, Eigen::ComputeFullV | Eigen::ComputeFullU);
    Mat3 U = svd.matrixU();

    // Check whether the determinant is negative in order to keep
    // a direct coordinate system
    if (U.determinant() < 0)
    {
        U.col(2) = -U.col(2);
    }

    const double distMax = quantile(accDist, quantile_probability = percentile);

    out_S = (distMax > 0.00001 ? 1.0 / distMax : 1.0);
    out_R = U.transpose();
    out_R = Eigen::AngleAxisd(degreeToRadian(90.0), Vec3(1, 0, 0)) * out_R;
    out_t = -out_S * out_R * meanPoints;
}

bool computeNewCoordinateSystemFromSpecificMarkers(const sfmData::SfMData& sfmData,
                                                   const feature::EImageDescriberType& imageDescriberType,
                                                   const std::vector<MarkerWithCoord>& markers,
                                                   bool withScaling,
                                                   double& out_S,
                                                   Mat3& out_R,
                                                   Vec3& out_t)
{
    std::vector<int> landmarksIds(markers.size(), -1);

    int maxLandmarkIdx = 0;
    for (const auto& landmarkIt : sfmData.getLandmarks())
    {
        if (landmarkIt.first > maxLandmarkIdx)
            maxLandmarkIdx = landmarkIt.first;
        if (landmarkIt.second.getDescType() != imageDescriberType)
            continue;
        for (int i = 0; i < markers.size(); ++i)
        {
            if (landmarkIt.second.getRgb().r() == markers[i].id)
            {
                landmarksIds[i] = landmarkIt.first;
            }
        }
    }

    for (int i = 0; i < landmarksIds.size(); ++i)
    {
        int landmarkId = landmarksIds[i];
        if (landmarkId == -1)
        {
            ALICEVISION_LOG_ERROR("Failed to find marker: " << int(markers[i].id));
            ALICEVISION_THROW_ERROR("Failed to find marker: " << int(markers[i].id));
        }
    }

    Mat ptsSrc = Mat3X(3, markers.size());
    Mat ptsDst = Mat3X(3, markers.size());
    for (std::size_t i = 0; i < markers.size(); ++i)
    {
        ptsSrc.col(i) = sfmData.getLandmarks().at(landmarksIds[i]).getX();
        ptsDst.col(i) = markers[i].coord;
    }

    if (markers.size() == 1)
    {
        out_S = 1;
        out_R = Mat3::Identity();
        out_t = ptsDst.col(0) - ptsSrc.col(0);
        return true;
    }

    const Mat4 RTS = Eigen::umeyama(ptsSrc, ptsDst, withScaling);

    return geometry::decomposeRTS(RTS, out_S, out_t, out_R);
}

namespace {

/// Number of IDs of the AprilTag tag16h5 family: the ID of the points of a tag is "tagId + 30 * pointIndex",
/// with pointIndex 0 for the center and 1 to 4 for the corners (see ImageDescriber_APRILTAG).
const int apriltag16h5NbIds = 30;

/// Whether the describer type is the AprilTag one, which only exists when AliceVision is built with AprilTag.
bool isAprilTag(feature::EImageDescriberType imageDescriberType)
{
#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_APRILTAG)
    return imageDescriberType == feature::EImageDescriberType::APRILTAG16H5;
#else
    return false;
#endif
}

/// Distance under which two reconstructed markers points cannot provide a measure of the scale.
const double minMarkersDistance = 1e-12;

/**
 * @brief Get the ID of a marker from its descriptor, which is the index of its non-null element.
 * @return -1 if the feature does not exist or is not a marker
 */
template<class RegionsT>
int getMarkerIdFromDescriptor(const RegionsT& regions, IndexT featureId)
{
    if (featureId >= regions.Descriptors().size())
        return -1;

    const auto& descriptor = regions.Descriptors()[featureId];
    for (std::size_t i = 0; i < descriptor.size(); ++i)
    {
        if (descriptor[i] == 255)
            return static_cast<int>(i);
    }
    return -1;
}

int getMarkerId(const feature::Regions& regions, IndexT featureId)
{
    if (const auto* apriltagRegions = dynamic_cast<const feature::APRILTAG_Regions*>(&regions))
        return getMarkerIdFromDescriptor(*apriltagRegions, featureId);
    if (const auto* cctagRegions = dynamic_cast<const feature::CCTAG_Regions*>(&regions))
        return getMarkerIdFromDescriptor(*cctagRegions, featureId);
    return -1;
}

double median(const std::vector<double>& sortedValues)
{
    const std::size_t n = sortedValues.size();
    return (n % 2 == 1) ? sortedValues[n / 2] : 0.5 * (sortedValues[n / 2 - 1] + sortedValues[n / 2]);
}

/**
 * @brief Robust estimation of the scale from a set of measures: their median.
 * @return false if there is no measure
 */
bool computeScaleFromMeasures(std::vector<double> scales, double& out_S)
{
    if (scales.empty())
        return false;

    std::sort(scales.begin(), scales.end());
    out_S = median(scales);

    std::vector<double> deviations;
    deviations.reserve(scales.size());
    for (const double scale : scales)
        deviations.push_back(std::abs(scale - out_S));
    std::sort(deviations.begin(), deviations.end());

    ALICEVISION_LOG_INFO("Scale from markers: " << out_S << " (" << scales.size() << " measures, min: " << scales.front() << ", max: "
                                                << scales.back() << ", relative median absolute deviation: " << median(deviations) / out_S << ").");
    return true;
}

}  // namespace

std::map<int, Vec3> getMarkersPositions(const sfmData::SfMData& sfmData,
                                        const feature::RegionsPerView& regionsPerView,
                                        feature::EImageDescriberType imageDescriberType)
{
    std::map<int, Vec3> markersPositions;
    std::set<int> duplicatedMarkers;

    for (const auto& [landmarkId, landmark] : sfmData.getLandmarks())
    {
        if (landmark.getDescType() != imageDescriberType)
            continue;

        int markerId = -1;
        for (const auto& [viewId, observation] : landmark.getObservations())
        {
            const auto viewIt = regionsPerView.getData().find(viewId);
            if (viewIt == regionsPerView.getData().end())
                continue;
            const auto regionsIt = viewIt->second.find(imageDescriberType);
            if (regionsIt == viewIt->second.end())
                continue;

            markerId = getMarkerId(*regionsIt->second, observation.getFeatureId());
            if (markerId != -1)
                break;
        }
        if (markerId == -1)
        {
            ALICEVISION_LOG_DEBUG("Failed to retrieve the marker ID of the landmark " << landmarkId << ".");
            continue;
        }

        if (!markersPositions.emplace(markerId, landmark.getX()).second)
            duplicatedMarkers.insert(markerId);
    }

    // A marker reconstructed at several places is ambiguous: it is ignored.
    // All the points of an AprilTag (center and corners) are removed together.
    std::set<int> ignoredMarkers;
    for (const int markerId : duplicatedMarkers)
    {
        if (isAprilTag(imageDescriberType))
            ignoredMarkers.insert(markerId % apriltag16h5NbIds);
        else
            ignoredMarkers.insert(markerId);
    }
    for (const int ignoredMarker : ignoredMarkers)
    {
        ALICEVISION_LOG_WARNING("The marker " << ignoredMarker << " is reconstructed several times: it is ignored.");
        if (isAprilTag(imageDescriberType))
        {
            for (int i = 0; i < 5; ++i)
                markersPositions.erase(ignoredMarker + apriltag16h5NbIds * i);
        }
        else
        {
            markersPositions.erase(ignoredMarker);
        }
    }
    return markersPositions;
}

bool computeScaleFromMarkersSize(const std::map<int, Vec3>& markersPositions, double markerSize, double& out_S)
{
    if (markerSize <= 0.0)
    {
        ALICEVISION_LOG_ERROR("Scale from markers size: the size of the markers must be positive.");
        return false;
    }

    std::vector<double> scales;
    std::size_t nbMarkers = 0;

    for (int tagId = 0; tagId < apriltag16h5NbIds; ++tagId)
    {
        // The corners are stored in a consistent winding order: consecutive corners are the ends of a side.
        std::array<Vec3, 4> corners;
        bool hasAllCorners = true;
        for (int i = 0; i < 4 && hasAllCorners; ++i)
        {
            const auto it = markersPositions.find(tagId + apriltag16h5NbIds * (i + 1));
            if (it == markersPositions.end())
                hasAllCorners = false;
            else
                corners[i] = it->second;
        }
        if (!hasAllCorners)
            continue;

        ++nbMarkers;
        for (int i = 0; i < 4; ++i)
        {
            const double side = (corners[(i + 1) % 4] - corners[i]).norm();
            if (side > minMarkersDistance)
                scales.push_back(markerSize / side);
        }
        for (int i = 0; i < 2; ++i)
        {
            const double diagonal = (corners[i + 2] - corners[i]).norm();
            if (diagonal > minMarkersDistance)
                scales.push_back(markerSize * std::sqrt(2.0) / diagonal);
        }
    }

    if (!computeScaleFromMeasures(scales, out_S))
    {
        ALICEVISION_LOG_ERROR("Scale from markers size: no marker with its 4 corners reconstructed.");
        return false;
    }
    ALICEVISION_LOG_INFO("Scale from markers size: " << nbMarkers << " markers used.");
    return true;
}

bool computeScaleFromMarkersDistances(const std::map<int, Vec3>& markersPositions, const std::vector<MarkerDistance>& markersDistances, double& out_S)
{
    std::vector<double> scales;

    for (const MarkerDistance& markerDistance : markersDistances)
    {
        if (markerDistance.distance <= 0.0)
        {
            ALICEVISION_LOG_WARNING("Scale from markers distances: ignore the invalid distance '" << markerDistance << "'.");
            continue;
        }

        const auto itA = markersPositions.find(markerDistance.idA);
        const auto itB = markersPositions.find(markerDistance.idB);
        if (itA == markersPositions.end() || itB == markersPositions.end())
        {
            ALICEVISION_LOG_WARNING("Scale from markers distances: ignore '"
                                    << markerDistance << "', marker " << (itA == markersPositions.end() ? markerDistance.idA : markerDistance.idB)
                                    << " is not reconstructed.");
            continue;
        }

        const double distance = (itB->second - itA->second).norm();
        if (distance > minMarkersDistance)
            scales.push_back(markerDistance.distance / distance);
    }

    if (!computeScaleFromMeasures(scales, out_S))
    {
        ALICEVISION_LOG_ERROR("Scale from markers distances: no distance between two reconstructed markers.");
        return false;
    }
    return true;
}

bool computeNewCoordinateSystemFromGpsData(const sfmData::SfMData& sfmData,
                                           std::mt19937& randomNumberGenerator,
                                           double& out_S,
                                           Mat3& out_R,
                                           Vec3& out_t)
{
    std::vector<Vec3> gpsPositions{};
    std::vector<Vec3> centers{};
    gpsPositions.reserve(sfmData.getPoses().size());
    centers.reserve(sfmData.getPoses().size());

    // for each reconstructed view
    for (const auto& v : sfmData.getViews())
    {
        const auto viewID = v.first;
        const auto& view = v.second;
        // skip no pose
        if (!(sfmData.isPoseAndIntrinsicDefined(viewID) && view->getImage().hasGpsMetadata()))
        {
            ALICEVISION_LOG_TRACE("Skipping view " << viewID << " because pose " << sfmData.isPoseAndIntrinsicDefined(viewID) << " and gps "
                                                   << view->getImage().hasGpsMetadata());
            continue;
        }
        // extract the gps position
        gpsPositions.push_back(view->getImage().getGpsPositionFromMetadata());
        // get the center
        centers.push_back(sfmData.getPose(*view.get()).getTransform().center());
    }

    // if enough data try to find the transformation
    if (gpsPositions.size() < 4)
    {
        ALICEVISION_LOG_INFO("Not enough points to estimate the rototranslation to align the gps");
        return false;
    }

    Mat x1(3, centers.size());
    Mat x2(3, gpsPositions.size());

    for (Mat::Index i = 0; i < gpsPositions.size(); ++i)
    {
        x1.col(i) = centers[i];
        x2.col(i) = gpsPositions[i];
    }

    std::vector<std::size_t> inliers;
    const bool refine{true};
    return aliceVision::geometry::ACRansac_FindRTS(x1, x2, randomNumberGenerator, out_S, out_t, out_R, inliers, refine);
}

void getRotationNullifyX(Eigen::Matrix3d& out_R, const Eigen::Matrix3d& R)
{
    Eigen::Vector3d alignmentVector = R.transpose() * Eigen::Vector3d::UnitZ();
    getRotationNullifyX(out_R, alignmentVector);
}

void getRotationNullifyX(Eigen::Matrix3d& out_R, const Eigen::Vector3d& pt)
{
    /*
    0 =  [cos(x) 0 -sin(x)][X]
    Y' = [0      1 0      ][Y]
    Z' = [sin(x) 0  cos(x)][Z]

    cos(x)X - sin(x)Z = 0
    sin(x)/cos(x) = X/Z
    tan(x) = X/Z
    x = atan2(X, Z)
    */

    double angle = std::atan2(pt(0), pt(2));
    out_R = Eigen::AngleAxisd(angle, Vec3(0, -1, 0)).toRotationMatrix();
}

Vec3 computeCameraCentersMean(const sfmData::SfMData& sfmData)
{
    // Compute the mean of the point cloud
    Vec3 center = Vec3::Zero();
    size_t count = 0;

    for (auto v : sfmData.getViews())
    {
        if (!sfmData.isPoseAndIntrinsicDefined(v.first))
        {
            continue;
        }

        const IndexT poseId = v.second->getPoseId();
        const auto& pose = sfmData.getAbsolutePose(poseId);

        center += pose.getTransform().center();
        count++;
    }

    center /= count;
    return center;
}

void computeCentersVarCov(const sfmData::SfMData& sfmData, const Vec3& mean, Eigen::Matrix3d& varCov, size_t& count)
{
    // Compute the mean of the point cloud
    varCov = Eigen::Matrix3d::Zero();
    const auto& poses = sfmData.getPoses();
    count = 0;

    for (auto v : sfmData.getViews())
    {
        if (!sfmData.isPoseAndIntrinsicDefined(v.first))
        {
            continue;
        }

        const IndexT poseId = v.second->getPoseId();
        const auto& pose = sfmData.getAbsolutePose(poseId);

        Vec3 centered = pose.getTransform().center() - mean;
        varCov += centered * centered.transpose();

        count++;
    }
}

void computeNewCoordinateSystemGroundAuto(const sfmData::SfMData& sfmData, Vec3& out_t)
{
    out_t.fill(0.0);

    // Collect landmark positions for ground detection
    // Note: the Y axis is pointing down, therefore +Y is the direction to the ground
    std::vector<Vec3> points;
    for (auto& plandmark : sfmData.getLandmarks())
    {
        // Filter out landmarks with not enough observations
        if (plandmark.second.getObservations().size() < 3)
        {
            continue;
        }

        // Filter out landmarks that lie above all the cameras that observe them
        // This filtering step assumes that cameras should not be underneath the ground level
        const Vec3 X = plandmark.second.getX();
        bool foundUnder = false;
        for (const auto& pObs : plandmark.second.getObservations())
        {
            const IndexT viewId = pObs.first;
            const Vec3 camCenter = sfmData.getPose(sfmData.getView(viewId)).getTransform().center();

            if (X(1) > camCenter(1))
            {
                foundUnder = true;
                break;
            }
        }

        // Store landmark position
        if (foundUnder)
        {
            points.push_back(X);
        }
    }

    if (points.empty())
    {
        ALICEVISION_LOG_WARNING("Ground detection failed as there is no valid point");
        return;
    }

    // Filter out statistical noise
    // and take lowest point as the ground level
    const double noiseRatio = 1e-4;
    std::size_t idxGround = static_cast<std::size_t>(static_cast<double>(points.size()) * noiseRatio);
    std::nth_element(points.begin(), points.begin() + idxGround, points.end(), [](const Vec3& pt1, const Vec3& pt2) { return (pt1(1) > pt2(1)); });
    const double Yground = points[idxGround](1);

    out_t = {0.0, -Yground, 0.0};
}

void computeNewCoordinateSystemAuto(const sfmData::SfMData& sfmData, double& out_S, Mat3& out_R, Vec3& out_t)
{
    // For reference, the update is
    // landmark.second.X = S * R * landmark.second.X + t;
    // pose._center = S * R * _center + t;

    // Align with Xaxis, only modify out_R
    sfm::computeNewCoordinateSystemFromCamerasXAxis(sfmData, out_S, out_R, out_t);

    ALICEVISION_LOG_INFO("X axis rotation:" << std::endl << out_R);

    // Compute camera statistics

    Eigen::Matrix3d covCamBase;
    size_t count;
    const Vec3 mean = computeCameraCentersMean(sfmData);
    computeCentersVarCov(sfmData, mean, covCamBase, count);

    ALICEVISION_LOG_INFO("Initial point cloud center: " << mean.transpose());

    // By default, scale to get unit rms
    const double rms = sqrt(covCamBase.trace() / double(count));
    out_S = 1.0 / rms;
    if (rms < 1e-12)
    {
        out_S = 1.0;
    }

    ALICEVISION_LOG_INFO("Initial point cloud scale: " << rms);

    // By default, center all the camera such that their mean is 0
    out_t = -out_S * out_R * mean;

    // Get pairs of gps/camera positions
    const size_t minimalGpsMeasuresCount = 10;
    const double gpsVariance = 4.0;
    const double distVariance = gpsVariance * 2.0;

    std::list<std::pair<Vec3, Vec3>> list_pairs;
    for (const auto v : sfmData.getViews())
    {
        if (!sfmData.isPoseAndIntrinsicDefined(v.first))
        {
            continue;
        }

        if (!v.second->getImage().hasGpsMetadata())
        {
            continue;
        }

        const IndexT poseId = v.second->getPoseId();
        const auto& pose = sfmData.getAbsolutePose(poseId);

        const Vec3 camCoordinates = pose.getTransform().center();
        const Vec3 gpsCoordinates = v.second->getImage().getGpsPositionFromMetadata();

        list_pairs.push_back(std::make_pair(camCoordinates, gpsCoordinates));
    }

    if (list_pairs.empty())
    {
        ALICEVISION_LOG_INFO("No GPS information available to use it.");
        return;
    }

    if (list_pairs.size() < minimalGpsMeasuresCount)
    {
        ALICEVISION_LOG_INFO("Not enough GPS information available to use it "
                             "(GPS image pairs: "
                             << list_pairs.size() << ", minimal GPS measures count: " << minimalGpsMeasuresCount << ").");
        return;
    }

    Vec3 camCoordinatesSum = Vec3::Zero();
    Vec3 gpsCoordinatesSum = Vec3::Zero();
    for (const auto& pair : list_pairs)
    {
        camCoordinatesSum += pair.first;
        gpsCoordinatesSum += pair.second;
    }

    camCoordinatesSum /= list_pairs.size();
    gpsCoordinatesSum /= list_pairs.size();

    Eigen::Matrix3d camCov = Eigen::Matrix3d::Zero();
    Eigen::Matrix3d gpsCov = Eigen::Matrix3d::Zero();
    for (const auto& pair : list_pairs)
    {
        Vec3 centeredCam = pair.first - camCoordinatesSum;
        camCov += centeredCam * centeredCam.transpose();
        Vec3 centeredGps = pair.second - gpsCoordinatesSum;
        gpsCov += centeredGps * centeredGps.transpose();
    }

    // Make sure that gps
    const double var = gpsCov.trace();
    if (var < distVariance)
    {
        ALICEVISION_LOG_INFO("Scene is too small to use GPS information "
                             "(dataset variance: "
                             << var << ", min variance: " << distVariance << ").");
        return;
    }

    ALICEVISION_LOG_INFO("GPS point cloud scale: " << gpsCov.trace());
    ALICEVISION_LOG_INFO("Linked cameras centers scale: " << camCov.trace());
    out_S = sqrt(gpsCov.trace()) / sqrt(camCov.trace());
    out_t = -out_S * out_R * mean;

    // Try to align gps and camera point
    double gpsS;
    Vec3 gpst;
    Mat3 gpsR;
    std::mt19937 randomNumberGenerator;
    if (!computeNewCoordinateSystemFromGpsData(sfmData, randomNumberGenerator, gpsS, gpsR, gpst))
    {
        return;
    }

    // Rotate to align north with Z=1
    const Vec3 northPole = WGS84ToCartesian({90.0, 0.0, 0.0});
    const Vec3 camera_northpole = gpsR.transpose() * (northPole - gpst) * (1.0 / gpsS);
    Vec3 aligned_camera_northpole = out_R * camera_northpole;

    Mat3 nullifyX;
    aligned_camera_northpole(1) = 0;
    aligned_camera_northpole.normalize();
    getRotationNullifyX(nullifyX, aligned_camera_northpole);

    out_R = nullifyX * out_R;
    out_t = -out_S * out_R * mean;
}

}  // namespace sfm
}  // namespace aliceVision
