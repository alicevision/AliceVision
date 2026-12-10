// This file is part of the AliceVision project.
// Copyright (c) 2016 AliceVision contributors.
// Copyright (c) 2012 openMVG contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/config.hpp>

#include <string>
#include <vector>
#include <stdexcept>

namespace aliceVision {
namespace feature {

enum class EImageDescriberType : unsigned char
{
    UNKNOWN = 0,
    UNINITIALIZED = 1,
    SIFT = 10,
    SIFT_FLOAT = 11,
    SIFT_UPRIGHT = 12,
    DSPSIFT = 13,

    AKAZE = 20,
    AKAZE_LIOP = 21,
    AKAZE_MLDB = 22

#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_CCTAG)
    ,
    CCTAG3 = 30,
    CCTAG4 = 31
#endif

#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_OPENCV)
    #if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_OCVSIFT)
    ,
    SIFT_OCV = 40
    #endif
    ,
    AKAZE_OCV = 41
#endif

#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_APRILTAG)
    ,
    APRILTAG16H5 = 50,
    APRILTAG25H9 = 51,
    APRILTAG36H11 = 52,
    APRILTAGCIRCLE21H7 = 53,
    APRILTAGSTANDARD41H12 = 54
#endif

#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_ARUCO)
    ,
    ARUCO4X4_50 = 60,
    ARUCO5X5_100 = 61,
    ARUCO6X6_250 = 62,
    ARUCO_ORIGINAL = 63,
    ARUCO_MIP36H12 = 64
#endif
    ,
    ROMA = 100
};

/**
 * @brief get information about each describer type
 * @return String
 */
std::string EImageDescriberType_informations();

/**
 * @brief convert an enum EImageDescriberType to its corresponding string
 * @param EImageDescriberType
 * @return String
 */
std::string EImageDescriberType_enumToString(EImageDescriberType imageDescriberType);

/**
 * @brief convert a string imageDescriber to its corresponding enum EImageDescriberType
 * @param String
 * @return EImageDescriberType
 */
EImageDescriberType EImageDescriberType_stringToEnum(const std::string& imageDescriberType);

/**
 * @brief EImageDescriberType_stringToEnums
 * @param describerMethods
 * @return EImageDescriberType vector
 */
std::vector<EImageDescriberType> EImageDescriberType_stringToEnums(const std::string& describerMethods);

/**
 * @brief Check if the describer type is an AprilTag family
 * @param[in] imageDescriberType The describer type
 * @return True if the describer type is an AprilTag family
 */
inline bool isAprilTag([[maybe_unused]] EImageDescriberType imageDescriberType)
{
#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_APRILTAG)
    switch (imageDescriberType)
    {
        case EImageDescriberType::APRILTAG16H5:
        case EImageDescriberType::APRILTAG25H9:
        case EImageDescriberType::APRILTAG36H11:
        case EImageDescriberType::APRILTAGCIRCLE21H7:
        case EImageDescriberType::APRILTAGSTANDARD41H12:
            return true;
        default:
            break;
    }
#endif
    return false;
}

/**
 * @brief Get the number of tag identifiers of an AprilTag family
 * @param[in] imageDescriberType The describer type
 * @return The number of tag identifiers of the family, 0 if the describer type is not an AprilTag family
 */
inline std::size_t getAprilTagNbIds([[maybe_unused]] EImageDescriberType imageDescriberType)
{
#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_APRILTAG)
    switch (imageDescriberType)
    {
        case EImageDescriberType::APRILTAG16H5:
            return 30;
        case EImageDescriberType::APRILTAG25H9:
            return 35;
        case EImageDescriberType::APRILTAG36H11:
            return 587;
        case EImageDescriberType::APRILTAGCIRCLE21H7:
            return 38;
        case EImageDescriberType::APRILTAGSTANDARD41H12:
            return 2115;
        default:
            break;
    }
#endif
    return 0;
}

/**
 * @brief Check if the describer type is an ArUco dictionary
 * @param[in] imageDescriberType The describer type
 * @return True if the describer type is an ArUco dictionary
 */
inline bool isAruco([[maybe_unused]] EImageDescriberType imageDescriberType)
{
#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_ARUCO)
    switch (imageDescriberType)
    {
        case EImageDescriberType::ARUCO4X4_50:
        case EImageDescriberType::ARUCO5X5_100:
        case EImageDescriberType::ARUCO6X6_250:
        case EImageDescriberType::ARUCO_ORIGINAL:
        case EImageDescriberType::ARUCO_MIP36H12:
            return true;
        default:
            break;
    }
#endif
    return false;
}

/**
 * @brief Get the number of marker identifiers of an ArUco dictionary
 * @param[in] imageDescriberType The describer type
 * @return The number of markers of the dictionary, 0 if the describer type is not an ArUco dictionary
 */
inline std::size_t getArucoNbIds([[maybe_unused]] EImageDescriberType imageDescriberType)
{
#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_ARUCO)
    switch (imageDescriberType)
    {
        case EImageDescriberType::ARUCO4X4_50:
            return 50;
        case EImageDescriberType::ARUCO5X5_100:
            return 100;
        case EImageDescriberType::ARUCO6X6_250:
            return 250;
        case EImageDescriberType::ARUCO_ORIGINAL:
            return 1024;
        case EImageDescriberType::ARUCO_MIP36H12:
            return 250;
        default:
            break;
    }
#endif
    return 0;
}

/**
 * @brief Get all the marker describer types available in this build
 * @return The marker describer types, sorted
 */
inline std::vector<EImageDescriberType> getMarkerDescriberTypes()
{
    std::vector<EImageDescriberType> types;
#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_CCTAG)
    types.insert(types.end(), {EImageDescriberType::CCTAG3, EImageDescriberType::CCTAG4});
#endif
#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_APRILTAG)
    types.insert(types.end(),
                 {EImageDescriberType::APRILTAG16H5,
                  EImageDescriberType::APRILTAG25H9,
                  EImageDescriberType::APRILTAG36H11,
                  EImageDescriberType::APRILTAGCIRCLE21H7,
                  EImageDescriberType::APRILTAGSTANDARD41H12});
#endif
#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_ARUCO)
    types.insert(types.end(),
                 {EImageDescriberType::ARUCO4X4_50,
                  EImageDescriberType::ARUCO5X5_100,
                  EImageDescriberType::ARUCO6X6_250,
                  EImageDescriberType::ARUCO_ORIGINAL,
                  EImageDescriberType::ARUCO_MIP36H12});
#endif
    return types;
}

inline bool isMarker([[maybe_unused]] EImageDescriberType imageDescriberType)
{
#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_CCTAG)
    if (imageDescriberType == EImageDescriberType::CCTAG3 || imageDescriberType == EImageDescriberType::CCTAG4)
    {
        return true;
    }
#endif
    return isAprilTag(imageDescriberType) || isAruco(imageDescriberType);
}

/**
 * @brief getStrongSupportCoeff
 * @param imageDescriberType
 * @return strong support coeff score
 */
inline float getStrongSupportCoeff(EImageDescriberType imageDescriberType)
{
    switch (imageDescriberType)
    {
        case EImageDescriberType::SIFT:
        case EImageDescriberType::SIFT_FLOAT:
        case EImageDescriberType::SIFT_UPRIGHT:
        case EImageDescriberType::DSPSIFT:
        case EImageDescriberType::AKAZE:
        case EImageDescriberType::AKAZE_LIOP:
        case EImageDescriberType::AKAZE_MLDB:
            return 0.14f;

#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_CCTAG)
        case EImageDescriberType::CCTAG3:
        case EImageDescriberType::CCTAG4:
            return 1.0f;
#endif

#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_APRILTAG)
        case EImageDescriberType::APRILTAG16H5:
        case EImageDescriberType::APRILTAG25H9:
        case EImageDescriberType::APRILTAG36H11:
        case EImageDescriberType::APRILTAGCIRCLE21H7:
        case EImageDescriberType::APRILTAGSTANDARD41H12:
            return 1.0f;
#endif

#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_ARUCO)
        case EImageDescriberType::ARUCO4X4_50:
        case EImageDescriberType::ARUCO5X5_100:
        case EImageDescriberType::ARUCO6X6_250:
        case EImageDescriberType::ARUCO_ORIGINAL:
        case EImageDescriberType::ARUCO_MIP36H12:
            return 1.0f;
#endif

#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_OPENCV)
    #if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_OCVSIFT)
        case EImageDescriberType::SIFT_OCV:
            return 0.14f;
    #endif  // ALICEVISION_HAVE_OCVSIFT
        case EImageDescriberType::AKAZE_OCV:
            return 0.14f;
#endif  // ALICEVISION_HAVE_OPENCV
        case EImageDescriberType::ROMA:
            return 0.14f;
        case EImageDescriberType::UNKNOWN:
            return 1.0f;
        case EImageDescriberType::UNINITIALIZED:
            break;  // Should throw an error.
    }
    throw std::out_of_range("Invalid imageDescriber enum");
}

inline std::ostream& operator<<(std::ostream& os, const EImageDescriberType imageDescriberType)
{
    os << EImageDescriberType_enumToString(imageDescriberType);
    return os;
}

inline std::istream& operator>>(std::istream& in, EImageDescriberType& imageDescriberType)
{
    std::string token;
    in >> token;
    imageDescriberType = EImageDescriberType_stringToEnum(token);
    return in;
}

inline std::ostream& operator<<(std::ostream& os, const std::vector<EImageDescriberType>& imageDescriberTypes)
{
    for (const EImageDescriberType descType : imageDescriberTypes)
        os << descType;
    return os;
}

inline std::istream& operator>>(std::istream& in, std::vector<EImageDescriberType>& imageDescriberTypes)
{
    std::string token;
    in >> token;
    imageDescriberTypes = EImageDescriberType_stringToEnums(token);
    return in;
}

}  // namespace feature
}  // namespace aliceVision
