// This file is part of the AliceVision project.
// Copyright (c) 2016 AliceVision contributors.
// Copyright (c) 2012 openMVG contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/sfmData/SfMData.hpp>
#include <aliceVision/geometry/Pose3.hpp>
#include <aliceVision/feature/RegionsPerView.hpp>
#include <aliceVision/matching/MatchesCollections.hpp>

namespace aliceVision {
namespace sfm {

inline void getCommonViewsWithPoses(const sfmData::SfMData& sfmDataA, const sfmData::SfMData& sfmDataB, std::vector<IndexT>& outIndexes)
{
    for (const auto& viewA : sfmDataA.getViews())
    {
        // check there is a view with the same ID and both of them have pose and
        // intrinsics defined
        if (!sfmDataA.isPoseAndIntrinsicDefined(viewA.second.get()))
            continue;

        if (sfmDataB.getViews().find(viewA.first) != sfmDataB.getViews().end() && sfmDataB.isPoseAndIntrinsicDefined(viewA.first))
        {
            outIndexes.push_back(viewA.first);
        }
    }
}

inline void getCommonPoseId(const sfmData::SfMData& sfmDataA, const sfmData::SfMData& sfmDataB, std::vector<IndexT>& outIndexes)
{
    for (const auto& poseA : sfmDataA.getPoses())
    {
        if (sfmDataB.getPoses().find(poseA.first) != sfmDataB.getPoses().end())
        {
            outIndexes.push_back(poseA.first);
        }
    }
}

void matchViewsByFilePattern(const sfmData::SfMData& sfmDataA,
                             const sfmData::SfMData& sfmDataB,
                             const std::string& filePatternMatching,
                             std::vector<std::pair<IndexT, IndexT>>& out_commonViewIds);

std::map<std::string, IndexT> retrieveMatchingFilepath(const sfmData::SfMData& sfmData,
                            const std::string& filePatternMatching);

void matchViewsByMetadataMatching(const sfmData::SfMData& sfmDataA,
                                  const sfmData::SfMData& sfmDataB,
                                  const std::vector<std::string>& metadataList,
                                  std::vector<std::pair<IndexT, IndexT>>& out_commonViewIds);

/**
 * @brief Compute a 5DOF rigid transform between the two set of cameras based on common viewIds.
 *
 * @param[in] sfmDataA
 * @param[in] sfmDataB
 * @param[out] out_S output scale factor (set to 1 as it cannot be estimated from a single view)
 * @param[out] out_R output rotation 3x3 matrix
 * @param[out] out_t output translation vector
 * @return true if it finds a similarity transformation
 */
bool computeSimilarityFromCommonCameras_viewId(const sfmData::SfMData& sfmDataA,
                                               const sfmData::SfMData& sfmDataB,
                                               std::mt19937& randomNumberGenerator,
                                               double* out_S,
                                               Mat3* out_R,
                                               Vec3* out_t);

/**
 * @brief Compute a 5DOF rigid transform between the two set of cameras based on common viewIds.
 * Assume only one common camera is found.
 *
 * @param[in] sfmDataA
 * @param[in] sfmDataB
 * @param[in] randomNumberGenerator random number generator
 * @param[out] out_S output scale factor
 * @param[out] out_R output rotation 3x3 matrix
 * @param[out] out_t output translation vector
 * @return true if it finds a similarity transformation
 */
bool computeSimilarityFromCommonCameras_singleViewId(const sfmData::SfMData& sfmDataA,
                                               const sfmData::SfMData& sfmDataB,
                                               double* out_S,
                                               Mat3* out_R,
                                               Vec3* out_t);

/**
 * @brief Compute a 5DOF rigid transform between the two set of cameras based on common poseIds.
 *
 * @param[in] sfmDataA
 * @param[in] sfmDataB
 * @param[in] randomNumberGenerator random number generator
 * @param[out] out_S output scale factor
 * @param[out] out_R output rotation 3x3 matrix
 * @param[out] out_t output translation vector
 * @return true if it finds a similarity transformation
 */
bool computeSimilarityFromCommonCameras_poseId(const sfmData::SfMData& sfmDataA,
                                               const sfmData::SfMData& sfmDataB,
                                               std::mt19937& randomNumberGenerator,
                                               double* out_S,
                                               Mat3* out_R,
                                               Vec3* out_t);

bool computeSimilarityFromCommonCameras_imageFileMatching(const sfmData::SfMData& sfmDataA,
                                                          const sfmData::SfMData& sfmDataB,
                                                          const std::string& filePatternMatching,
                                                          std::mt19937& randomNumberGenerator,
                                                          double* out_S,
                                                          Mat3* out_R,
                                                          Vec3* out_t);

bool computeSimilarityFromCommonCameras_metadataMatching(const sfmData::SfMData& sfmDataA,
                                                         const sfmData::SfMData& sfmDataB,
                                                         const std::vector<std::string>& metadataList,
                                                         std::mt19937& randomNumberGenerator,
                                                         double* out_S,
                                                         Mat3* out_R,
                                                         Vec3* out_t);

bool computeSimilarityFromCommonMarkers(const sfmData::SfMData& sfmDataA,
                                        const sfmData::SfMData& sfmDataB,
                                        std::mt19937& randomNumberGenerator,
                                        double* out_S,
                                        Mat3* out_R,
                                        Vec3* out_t);

bool computeSimilarityFromCommonLandmarks(const sfmData::SfMData& sfmDataA,
                                        const sfmData::SfMData& sfmDataB,
                                        std::mt19937& randomNumberGenerator,
                                        double* out_S,
                                        Mat3* out_R,
                                        Vec3* out_t);

/**
 * @brief Compute a similarity transform between two SfM scenes using pairwise feature matches
 * to identify corresponding landmarks across the two datasets.
 *
 * @param[in] sfmDataA first SfM scene
 * @param[in] sfmDataB second SfM scene
 * @param[in] pairwiseMatches feature matches between views of sfmDataA and sfmDataB
 * @param[in] randomNumberGenerator random number generator
 * @param[out] out_S output scale factor
 * @param[out] out_R output rotation 3x3 matrix
 * @param[out] out_t output translation vector
 * @param[out] out_inlierMatchedLandmarks optional output pairs of (landmarkId in A, landmarkId in B)
 *             for inlier correspondences used to compute the transform
 * @return true if a similarity transformation was found
 */
bool computeSimilarityFromCommonLandmarks(const sfmData::SfMData& sfmDataA,
                                          const sfmData::SfMData& sfmDataB,
                                          const matching::PairwiseMatches& pairwiseMatches,
                                          std::mt19937& randomNumberGenerator,
                                          double* out_S,
                                          Mat3* out_R,
                                          Vec3* out_t,
                                          std::vector<std::pair<IndexT, IndexT>>* out_inlierMatchedLandmarks = nullptr);

bool computeSimilarityFromPairs(const std::vector<Vec3> & ptsA,
                                const std::vector<Vec3> & ptsB,
                                std::mt19937& randomNumberGenerator,
                                double* out_S,
                                Mat3* out_R,
                                Vec3* out_t);

/**
 * @brief Apply a transformation the given SfMData
 *
 * @param sfmData The goiven SfMData
 * @param S scale
 * @param R rotation
 * @param t translation
 */
inline void applyTransform(sfmData::SfMData& sfmData, const double S, const Mat3& R, const Vec3& t)
{
    for (auto& [_, cameraPose] : sfmData.getPoses().valueRange())
    {
        geometry::Pose3 pose = cameraPose.getTransform();
        pose = pose.transformSRt(S, R, t);
        cameraPose.setTransform(pose);
    }

    for (auto& rigIt : sfmData.getRigs())
    {
        for (auto& subPose : rigIt.second.getSubPoses())
        {
            subPose.pose.setCenter(subPose.pose.center() * S);
        }
    }

    for (auto& landmark : sfmData.getLandmarks())
    {
        landmark.second.setX(S * R * landmark.second.getX() + t);
    }
}

/**
 * @brief Compute the new coordinate system in the given SfM so that the mean
 * of the camera centers is the origin of the world coordinate system,
 * a dominant Y axis is defined based on the X axis of all cameras,
 * and the scale is set so that the optical centers RMS is "1.0".
 * (Hartley-like normalization, p.180)
 *
 * @param[in] sfmData
 * @param[out] out_S scale
 * @param[out] out_R rotation
 * @param[out] out_t translation
 */
void computeNewCoordinateSystemFromCamerasXAxis(const sfmData::SfMData& sfmData, double& out_S, Mat3& out_R, Vec3& out_t);

/**
 * @brief Compute the new coordinate system in the given SfM so that the mean
 * of the camera centers is the origin of the world coordinate system,
 * a dominant Y axis is defined based on the X axis of all cameras,
 * and the scale is set so that the variance is 1 or the true scale if gps data is given and valid
 *
 * @param[in] sfmData
 * @param[out] out_S scale
 * @param[out] out_R rotation
 * @param[out] out_t translation
 */
void computeNewCoordinateSystemAuto(const sfmData::SfMData& sfmData, double& out_S, Mat3& out_R, Vec3& out_t);

/**
 * @brief Compute the new coordinate system in the given SfM so that the ground is at Y=0
 *
 * @param[in] sfmData
 * @param[out] out_t translation
 */
void computeNewCoordinateSystemGroundAuto(const sfmData::SfMData& sfmData, Vec3& out_t);

/**
 * @brief Compute the new coordinate system in the given reconstruction
 * so that the mean of the camera centers is the origin of the world coordinate system,
 * a dominant plane P is fitted to the set of the optical centers
 * and the scene aligned so that P roughly define the (x,y) plane,
 * and the scale is set so that the optical centers standard deviation is "1.0".
 * @see https://www.ltu.se/cms_fs/1.51590!/svd-fitting.pdf
 *
 * @param[in] sfmData
 * @param[out] out_S scale
 * @param[out] out_R rotation
 * @param[out] out_t translation
 */
void computeNewCoordinateSystemFromCameras(const sfmData::SfMData& sfmData, double& out_S, Mat3& out_R, Vec3& out_t);

/**
 * @brief Compute the new coordinate system in the given reconstruction so that a landmark (e.g. artificial)
 * defines the origin of the world coordinate system, a dominant plane P is fitted from
 * a subset of landmarks (e.g. artificial ones) and the scene aligned so that P
 * roughly defined the (x,y) plane, and scale is set so that their RMS is "1.0".
 * (Hartley-like normalization, p.180)
 *
 * @param[in] sfmData
 * @param[in] imageDescriberTypes Image describer types used for compute the mean of the point cloud
 * @param[out] out_S scale
 * @param[out] out_R rotation
 * @param[out] out_t translation
 */
void computeNewCoordinateSystemFromLandmarks(const sfmData::SfMData& sfmData,
                                             const std::vector<feature::EImageDescriberType>& imageDescriberTypes,
                                             double& out_S,
                                             Mat3& out_R,
                                             Vec3& out_t);

/**
 * @brief Compute a new coordinate system using the GPS data available in the metadata. The transformation will bring the
 * model in the cartesian metric reference system.
 * @param[in] sfmData The sfmdata containing the scene.
 * @param[in,out] randomNumberGenerator The random number generator.
 * @param[out] out_S the scale factor.
 * @param[out] out_R the rotation.
 * @param[out] out_t the translation.
 * @return false if no reliable transformation can be computed or the sfmdata does not contain gps metadata, true otherwise.
 */
bool computeNewCoordinateSystemFromGpsData(const sfmData::SfMData& sfmData,
                                           std::mt19937& randomNumberGenerator,
                                           double& out_S,
                                           Mat3& out_R,
                                           Vec3& out_t);

/**
 * @brief Retrieve the View Id from a string expression (integer with the view id or filename of the input image).
 * @param[in] sfmData: sfm scene
 * @param[in] camName: cameraName name of the reference picture (e.g. "cam_1.png")
 */
IndexT getViewIdFromExpression(const sfmData::SfMData& sfmData, const std::string& camName);

/**
 * @brief Retrieve the id of the camera in the center of the reconstructed cameras.
 */
IndexT getCenterCameraView(const sfmData::SfMData& sfmData);

/**
 * @brief Compute the new coordinate system in the given reconstruction so that the given camera is the
 * origin of the world coordinate system. If this camera (view) does not exist, the transformation
 * remains unchanged.
 *
 * @param[in] sfmData
 * @param[in] viewId
 * @param[out] out_S scale
 * @param[out] out_R rotation
 * @param[out] out_t translation
 */
void computeNewCoordinateSystemFromSingleCamera(const sfmData::SfMData& sfmData, const IndexT viewId, double& out_S, Mat3& out_R, Vec3& out_t);

/**
 * @brief Compute the cameras centers mean
 *
 * @param[in] sfmData
 * @param[out] mean output mean of centers
 */
void computeCentersMean(const sfmData::SfMData& sfmData, Vec3& center);

/**
 * @brief Compute the cameras centers standard deviation
 *
 * @param[in] sfmData
 * @param[in] mean input mean of the poses centers
 * @param[out] varCov variance covariance of the poses centers
 * @param[out] count poses centers count
 */
void computeCentersVarCov(const sfmData::SfMData& sfmData, const Vec3& mean, Eigen::Matrix3d& varCov, size_t& count);

struct MarkerWithCoord
{
    int id;
    Vec3 coord;
};

std::istream& operator>>(std::istream& in, MarkerWithCoord& marker);

std::ostream& operator<<(std::ostream& os, const MarkerWithCoord& marker);

/**
 * @brief Compute a new coordinate system so that markers are aligned with the target coordinates.
 *
 * @param[in] sfmData
 * @param[in] imageDescriberType
 * @param[in] markers: markers id associated to a target 3D coordinate
 * @param[in] withScaling
 * @param[out] out_S scale
 * @param[out] out_R rotation
 * @param[out] out_t translation
 */
bool computeNewCoordinateSystemFromSpecificMarkers(const sfmData::SfMData& sfmData,
                                                   const feature::EImageDescriberType& imageDescriberType,
                                                   const std::vector<MarkerWithCoord>& markers,
                                                   bool withScaling,
                                                   double& out_S,
                                                   Mat3& out_R,
                                                   Vec3& out_t);

/**
 * @brief Known distance between two markers, used to scale a scene.
 */
struct MarkerDistance
{
    int idA;
    int idB;
    double distance;
};

std::istream& operator>>(std::istream& in, MarkerDistance& markerDistance);

std::ostream& operator<<(std::ostream& os, const MarkerDistance& markerDistance);

/**
 * @brief Retrieve the 3D position of the markers reconstructed in the scene.
 *
 * The ID of a marker is the index of the non-null element of its descriptor: it is read from the regions of one
 * of the observations of the landmark, so that it does not depend on the SfM pipeline which created the landmarks.
 * For the AprilTag tag16h5 family, a tag provides 5 points: its center has the ID of the tag and its 4 corners
 * have the ID "tagId + 30 * cornerIndex", with cornerIndex in [1, 4].
 * A marker reconstructed several times is ambiguous: it is ignored (with all its points for an AprilTag).
 *
 * @param[in] sfmData
 * @param[in] regionsPerView: regions of the markers, for (at least a part of) the views observing them
 * @param[in] imageDescriberType: describer type of the markers
 * @return 3D position per marker ID
 */
std::map<int, Vec3> getMarkersPositions(const sfmData::SfMData& sfmData,
                                        const feature::RegionsPerView& regionsPerView,
                                        feature::EImageDescriberType imageDescriberType);

/**
 * @brief Compute the scale that gives their real size to the reconstructed AprilTag markers.
 *
 * Each marker with its 4 corners reconstructed provides 6 measures of the scale: its 4 sides and its 2 diagonals.
 * The scale is the median of all these measures.
 *
 * @param[in] markersPositions: 3D position per marker ID (see getMarkersPositions)
 * @param[in] markerSize: real length of the side of the markers (side of the black square), in the wanted unit
 * @param[out] out_S scale
 * @return false if no marker has its 4 corners reconstructed
 */
bool computeScaleFromMarkersSize(const std::map<int, Vec3>& markersPositions, double markerSize, double& out_S);

/**
 * @brief Compute the scale that gives their real value to distances between reconstructed markers.
 *
 * The scale is the median of the measures provided by the pairs of markers.
 * The pairs with a marker which is not reconstructed are ignored.
 *
 * @param[in] markersPositions: 3D position per marker ID (see getMarkersPositions)
 * @param[in] markersDistances: real distances between pairs of markers, in the wanted unit
 * @param[out] out_S scale
 * @return false if no distance can be measured in the scene
 */
bool computeScaleFromMarkersDistances(const std::map<int, Vec3>& markersPositions,
                                      const std::vector<MarkerDistance>& markersDistances,
                                      double& out_S);

/**
 * @brief Compute the 3D rotation matrix such that "R.t() * unit_z"
 * once rotated will have its x component equal to 0.
 * This rotation will only affect rotate around the Y axis
 * @param[out] out_R the result rotation matrix
 * @param[in] R the input rotation matrix
 */
void getRotationNullifyX(Eigen::Matrix3d& out_R, const Eigen::Matrix3d& R);

/**
 * @brief Compute the 3D rotation matrix such that "pt"
 * once rotated will have its x component equal to 0.
 * This rotation will only affect rotate around the Y axis
 * @param[out] out_R the result rotation matrix
 * @param[in] pt the input point to nullify on X
 */
void getRotationNullifyX(Eigen::Matrix3d& out_R, const Eigen::Vector3d& pt);

}  // namespace sfm
}  // namespace aliceVision
