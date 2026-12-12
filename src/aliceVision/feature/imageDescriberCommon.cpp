// This file is part of the AliceVision project.
// Copyright (c) 2016 AliceVision contributors.
// Copyright (c) 2012 openMVG contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "imageDescriberCommon.hpp"
#include <aliceVision/types.hpp>
#include <aliceVision/config.hpp>

#include <boost/algorithm/string.hpp>

#include <sstream>
#include <cassert>

namespace aliceVision {
namespace feature {

std::string EImageDescriberType_informations()
{
    return "Describer types used to describe an image:\n"
           "* sift: Scale-invariant feature transform.\n"
           "* sift_float: SIFT stored as float.\n"
           "* sift_upright: SIFT with upright feature.\n"
           "* roma: Deep dense matcher.\n"
           "* akaze: A-KAZE with floating point descriptors.\n"
           "* akaze_liop: A-KAZE with Local Intensity Order Pattern descriptors.\n"
           "* akaze_mldb: A-KAZE with Modified-Local Difference Binary descriptors.\n"
#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_CCTAG)
           "* cctag3: Concentric circles markers with 3 crowns.\n"
           "* cctag4: Concentric circles markers with 4 crowns.\n"
#endif
#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_APRILTAG)
           "* tag16h5: AprilTag family tag16h5 (30 tags).\n"
           "* tag25h9: AprilTag family tag25h9 (35 tags).\n"
           "* tag36h11: AprilTag family tag36h11 (587 tags).\n"
           "* tagCircle21h7: AprilTag family tagCircle21h7 (38 tags).\n"
           "* tagStandard41h12: AprilTag family tagStandard41h12 (2115 tags).\n"
#endif
#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_ARUCO)
           "* aruco4x4_50: ArUco dictionary DICT_4X4_50 (4x4 bits, 50 markers).\n"
           "* aruco5x5_100: ArUco dictionary DICT_5X5_100 (5x5 bits, 100 markers).\n"
           "* aruco6x6_250: ArUco dictionary DICT_6X6_250 (6x6 bits, 250 markers).\n"
           "* aruco_original: ArUco dictionary DICT_ARUCO_ORIGINAL (original ArUco library, 1024 markers).\n"
           "* aruco_mip36h12: ArUco dictionary DICT_ARUCO_MIP_36h12 (ArUco MIP 36h12, 250 markers).\n"
#endif
#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_OPENCV)
    #if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_OCVSIFT)
           "* sift_ocv: OpenCV implementation of SIFT describer.\n"
    #endif
           "* akaze_ocv: OpenCV implementation of A-KAZE describer.\n"
#endif
           "";
}

std::string EImageDescriberType_enumToString(EImageDescriberType imageDescriberType)
{
    switch (imageDescriberType)
    {
        case EImageDescriberType::SIFT:
            return "sift";
        case EImageDescriberType::SIFT_FLOAT:
            return "sift_float";
        case EImageDescriberType::SIFT_UPRIGHT:
            return "sift_upright";

        case EImageDescriberType::DSPSIFT:
            return "dspsift";

        case EImageDescriberType::AKAZE:
            return "akaze";
        case EImageDescriberType::AKAZE_LIOP:
            return "akaze_liop";
        case EImageDescriberType::AKAZE_MLDB:
            return "akaze_mldb";

#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_CCTAG)
        case EImageDescriberType::CCTAG3:
            return "cctag3";
        case EImageDescriberType::CCTAG4:
            return "cctag4";
#endif

#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_APRILTAG)
        case EImageDescriberType::APRILTAG16H5:
            return "tag16h5";
        case EImageDescriberType::APRILTAG25H9:
            return "tag25h9";
        case EImageDescriberType::APRILTAG36H11:
            return "tag36h11";
        case EImageDescriberType::APRILTAGCIRCLE21H7:
            return "tagCircle21h7";
        case EImageDescriberType::APRILTAGSTANDARD41H12:
            return "tagStandard41h12";
#endif

#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_ARUCO)
        case EImageDescriberType::ARUCO4X4_50:
            return "aruco4x4_50";
        case EImageDescriberType::ARUCO5X5_100:
            return "aruco5x5_100";
        case EImageDescriberType::ARUCO6X6_250:
            return "aruco6x6_250";
        case EImageDescriberType::ARUCO_ORIGINAL:
            return "aruco_original";
        case EImageDescriberType::ARUCO_MIP36H12:
            return "aruco_mip36h12";
#endif

#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_OPENCV)
    #if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_OCVSIFT)
        case EImageDescriberType::SIFT_OCV:
            return "sift_ocv";
    #endif  // ALICEVISION_HAVE_OCVSIFT
        case EImageDescriberType::AKAZE_OCV:
            return "akaze_ocv";
#endif  // ALICEVISION_HAVE_OPENCV

        case EImageDescriberType::ROMA:
            return "roma";
        case EImageDescriberType::UNKNOWN:
            return "unknown";
        case EImageDescriberType::UNINITIALIZED:
            break;  // Should throw an error.
    }
    throw std::out_of_range("Invalid imageDescriber enum: " + std::to_string(int(imageDescriberType)));
}

EImageDescriberType EImageDescriberType_stringToEnum(const std::string& imageDescriberType)
{
    std::string type = imageDescriberType;
    std::transform(type.begin(), type.end(), type.begin(), ::tolower);  // tolower

    if (type == "sift")
        return EImageDescriberType::SIFT;
    if (type == "sift_float")
        return EImageDescriberType::SIFT_FLOAT;
    if (type == "sift_upright")
        return EImageDescriberType::SIFT_UPRIGHT;

    if (type == "dspsift")
        return EImageDescriberType::DSPSIFT;

    if (type == "akaze")
        return EImageDescriberType::AKAZE;
    if (type == "akaze_liop")
        return EImageDescriberType::AKAZE_LIOP;
    if (type == "akaze_mldb")
        return EImageDescriberType::AKAZE_MLDB;

#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_CCTAG)
    if (type == "cctag3")
        return EImageDescriberType::CCTAG3;
    if (type == "cctag4")
        return EImageDescriberType::CCTAG4;
#endif

#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_APRILTAG)
    if (type == "tag16h5")
        return EImageDescriberType::APRILTAG16H5;
    if (type == "tag25h9")
        return EImageDescriberType::APRILTAG25H9;
    if (type == "tag36h11")
        return EImageDescriberType::APRILTAG36H11;
    // the input string is converted to lowercase
    if (type == "tagcircle21h7")
        return EImageDescriberType::APRILTAGCIRCLE21H7;
    if (type == "tagstandard41h12")
        return EImageDescriberType::APRILTAGSTANDARD41H12;
#endif

#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_ARUCO)
    if (type == "aruco4x4_50")
        return EImageDescriberType::ARUCO4X4_50;
    if (type == "aruco5x5_100")
        return EImageDescriberType::ARUCO5X5_100;
    if (type == "aruco6x6_250")
        return EImageDescriberType::ARUCO6X6_250;
    if (type == "aruco_original")
        return EImageDescriberType::ARUCO_ORIGINAL;
    if (type == "aruco_mip36h12")
        return EImageDescriberType::ARUCO_MIP36H12;
#endif

#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_OPENCV)
    #if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_OCVSIFT)
    if (type == "sift_ocv")
        return EImageDescriberType::SIFT_OCV;
    #endif  // ALICEVISION_HAVE_OCVSIFT
    if (type == "akaze_ocv")
        return EImageDescriberType::AKAZE_OCV;
#endif  // ALICEVISION_HAVE_OPENCV
    if (type == "roma")
        return EImageDescriberType::ROMA;
    if (type == "unknown")
        return EImageDescriberType::UNKNOWN;
    // UNINITIALIZED should throw an error.
    throw std::out_of_range("Invalid imageDescriber : " + imageDescriberType);
}

std::vector<EImageDescriberType> EImageDescriberType_stringToEnums(const std::string& describerMethods)
{
    std::vector<EImageDescriberType> out;
    std::vector<std::string> describerMethodsVec;
    boost::split(describerMethodsVec, describerMethods, boost::is_any_of(","));

    for (const auto& describerMethod : describerMethodsVec)
    {
        out.push_back(EImageDescriberType_stringToEnum(describerMethod));
    }
    return out;
}

}  // namespace feature
}  // namespace aliceVision
