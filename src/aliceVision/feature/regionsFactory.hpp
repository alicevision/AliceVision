// This file is part of the AliceVision project.
// Copyright (c) 2016 AliceVision contributors.
// Copyright (c) 2012 openMVG contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/feature/Regions.hpp>

namespace aliceVision {
namespace feature {

/// Define the classic SIFT Keypoint
using SIFT_Regions = ScalarRegions<unsigned char, 128>;
/// Define the classic SIFT features using float representation
using SIFT_Float_Regions = ScalarRegions<float, 128>;
/// Define the classic CCTag Keypoint
using CCTAG_Regions = ScalarRegions<unsigned char, 128>;
/// Define the AprilTag Keypoints: 5 points per tag (center and 4 corners), one descriptor dimension per (point, tag id)
/// AprilTag tag16h5 family (30 tags)
using APRILTAG16H5_Regions = ScalarRegions<unsigned char, 5 * 30>;
/// AprilTag tag25h9 family (35 tags)
using APRILTAG25H9_Regions = ScalarRegions<unsigned char, 5 * 35>;
/// AprilTag tag36h11 family (587 tags)
using APRILTAG36H11_Regions = ScalarRegions<unsigned char, 5 * 587>;
/// AprilTag tagCircle21h7 family (38 tags)
using APRILTAGCIRCLE21H7_Regions = ScalarRegions<unsigned char, 5 * 38>;
/// AprilTag tagStandard41h12 family (2115 tags)
using APRILTAGSTANDARD41H12_Regions = ScalarRegions<unsigned char, 5 * 2115>;
/// Define the ArUco Keypoints, with the same layout as the AprilTag ones
/// ArUco DICT_4X4_50 dictionary (50 markers)
using ARUCO4X4_50_Regions = ScalarRegions<unsigned char, 5 * 50>;
/// ArUco DICT_5X5_100 dictionary (100 markers)
using ARUCO5X5_100_Regions = ScalarRegions<unsigned char, 5 * 100>;
/// ArUco DICT_6X6_250 dictionary (250 markers)
using ARUCO6X6_250_Regions = ScalarRegions<unsigned char, 5 * 250>;
/// ArUco DICT_ARUCO_ORIGINAL dictionary (1024 markers)
using ARUCO_ORIGINAL_Regions = ScalarRegions<unsigned char, 5 * 1024>;
/// ArUco DICT_ARUCO_MIP_36h12 dictionary (250 markers)
using ARUCO_MIP36H12_Regions = ScalarRegions<unsigned char, 5 * 250>;
/// Define the AKAZE Keypoint (with a float descriptor)
using AKAZE_Float_Regions = ScalarRegions<float, 64>;
/// Define the AKAZE Keypoint (with a LIOP descriptor)
using AKAZE_Liop_Regions = ScalarRegions<unsigned char, 144>;

/// Define the AKAZE Keypoint (with a binary descriptor saved in an uchar array)
using AKAZE_BinaryRegions = BinaryRegions<64>;

/// Define the Roma deep dense keypoint (1-dimensional float descriptor)
using ROMA_Regions = ScalarRegions<float, 1>;

}  // namespace feature
}  // namespace aliceVision
