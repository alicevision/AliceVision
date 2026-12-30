// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/numeric/numeric.hpp>
#include <aliceVision/types.hpp>

#include <cstddef>
#include <random>
#include <string>
#include <vector>

namespace aliceVision {
namespace sfm {

/**
 * @brief Matches between two views of the same camera.
 * The points are in pixels, relative to the principal point, with square pixels.
 */
struct FocalLengthPair
{
    IndexT viewI = UndefinedIndexT;
    IndexT viewJ = UndefinedIndexT;
    /// Fundamental matrix, such that xJ^T * F * xI = 0. It is computed without the estimated distortion
    Mat3 F = Mat3::Identity();
    /// Maximum error of the inliers of F, in pixels
    double threshold = 0.0;
    /// All the matches, outliers included
    Mat2X xI;
    Mat2X xJ;
};

struct FocalLengthEstimatorParams
{
    /// Estimate the first radial distortion coefficient with the focal length
    bool estimateDistortion = true;
    /// The distortion was calibrated, and it is already removed from the points: do not look for a remaining distortion.
    /// The radial model used here is less accurate than a calibration, and it is not valid for an anamorphic lens
    bool isDistortionCalibrated = false;
    /// Upper bound of the Sampson error of an inlier, in pixels
    double maxError = 4.0;
    /// The estimation fails if the standard deviation of the focal length, relative to the focal length, is greater
    double maxUncertainty = 0.05;
    /// Only a subset of the pairs is used above this number
    std::size_t maxPairs = 500;
};

struct FocalLengthEstimation
{
    /// False if the focal length is not reliable. The other values are only informative in this case
    bool success = false;
    /// Reason of the failure
    std::string message;
    /// Focal length, in pixels
    double focal = 0.0;
    /// Standard deviation of the focal length, relative to the focal length
    double focalUncertainty = 0.0;
    /// Radial distortion coefficient, as defined by DistortionRadialK1: distorted = undistorted * (1 + k1 * r^2)
    double k1 = 0.0;
    /// Standard deviation of k1
    double k1Uncertainty = 0.0;
    /// Set if the distortion is not estimated, but the matches show that there is one
    bool distortionDetected = false;
    /// Displacement of the corner of the image due to the distortion (estimated or detected), in pixels
    double cornerDisplacement = 0.0;
    /// Median of the absolute Sampson error of the inliers, in pixels
    double medianError = 0.0;
    std::size_t nbPairs = 0;
    std::size_t nbViews = 0;
    std::size_t nbMatches = 0;
};

/**
 * @brief Estimate the focal length of a camera from matches between its images.
 *
 * The focal length, one rotation per view and one direction of translation per pair are estimated together, by minimizing
 * the epipolar error of the matches. The direction of translation is free, so the same model is valid for a pure rotation,
 * for a low parallax and for a general motion. The fundamental matrices only give the first inliers and the initial values.
 *
 * The focal length can't be estimated from every motion: there is no information in a translation without rotation.
 * The uncertainty of the estimation is used to detect it. It is the largest of the effect of the noise of the matches, and of
 * the variations of the focal length when a region of the image or some views are removed. The effect of an error of the
 * principal point of about 1% of the width is added. The other errors of the camera model, as a rolling shutter, are not included.
 *
 * A refusal is preferred to a wrong focal length: the pairs without enough motion are ignored, because a static camera
 * with vibrations or moving objects may give any focal length.
 *
 * @param[in] pairs The matches of each pair of views
 * @param[in] halfDiagonal Half of the diagonal of the image, in pixels
 * @param[in] initialFocal An optional guess of the focal length in pixels, ignored if it is not positive.
 *            It is only one of the starting points: it does not constrain the result.
 * @param[in] params The parameters
 * @param[in,out] generator Random number generator
 * @return The estimation, check its member success
 */
FocalLengthEstimation estimateFocalLength(const std::vector<FocalLengthPair>& pairs,
                                          double halfDiagonal,
                                          double initialFocal,
                                          const FocalLengthEstimatorParams& params,
                                          std::mt19937& generator);

}  // namespace sfm
}  // namespace aliceVision
