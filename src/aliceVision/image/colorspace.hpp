// This file is part of the AliceVision project.
// Copyright (c) 2022 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <string>
#include <istream>
#include <ostream>

#include <OpenImageIO/color.h>
#include <OpenImageIO/imageio.h>

namespace oiio = OIIO;

namespace aliceVision {
namespace image {

/**
 * @brief Available image color space for pipeline input
 */
enum class EImageColorSpace
{
    AUTO,
    LINEAR,
    SRGB,
    ACES2065_1,
    ACEScg,
    REC709,
    Linear_ARRI_Wide_Gamut_3,
    ARRI_LogC3_EI800,
    Linear_ARRI_Wide_Gamut_4,
    ARRI_LogC4,
    Linear_BMD_WideGamut_Gen5,
    BMDFilm_WideGamut_Gen5,
    CanonLog2_CinemaGamut_D55,
    CanonLog3_CinemaGamut_D55,
    Linear_CinemaGamut_D55,
    Linear_V_Gamut,
    V_Log_V_Gamut,
    Linear_REDWideGamutRGB,
    Log3G10_REDWideGamutRGB,
    Linear_Venice_S_Gamut3_Cine,
    S_Log3_Venice_S_Gamut3_Cine,
    LAB,
    XYZ,
    NO_CONVERSION
};

std::string EImageColorSpace_informations();
EImageColorSpace EImageColorSpace_stringToEnum(const std::string& dataType);
std::string EImageColorSpace_enumToString(const EImageColorSpace dataType);
std::string EImageColorSpace_enumToOIIOString(const EImageColorSpace colorSpace);
EImageColorSpace EImageColorSpace_OIIOstringToEnum(const std::string& colorspace);
bool EImageColorSpace_isSupportedOIIOEnum(const EImageColorSpace& colorspace);
bool EImageColorSpace_isSupportedOIIOstring(const std::string& colorspace);
std::ostream& operator<<(std::ostream& os, EImageColorSpace dataType);
std::istream& operator>>(std::istream& in, EImageColorSpace& dataType);

std::string getDefaultColorConfigFilePath();
void initColorConfigOCIO(const std::string& colorConfigFilePath);
oiio::ColorConfig& getGlobalColorConfigOCIO();

/**
 * Returns the value of ALICEVISION_ROOT environmental variable, or empty string if it is not
 * defined. The returned value can be overridden by `setAliceVisionRootOverride` if needed, for
 * example in tests.
 */
// TODO: use std::optional when the C++ standard version is upgraded to C++17
std::string getAliceVisionRoot();

/// Returns path to OpenColorIO config that is shipped with aliceVision.
/// Throws if no config file can be found.
std::string getAliceVisionOCIOConfig();

void setAliceVisionRootOverride(const std::string& value);

/**
 * @brief Detect the color space of an image from its metadata and its file name.
 * @param[in] oiioSpec Image specification holding the metadata.
 * @param[in] defaultColorSpace Color space returned when none is found or the one found is not supported.
 * @param[in] imagePath Image path: when not empty, its file name is matched against the OCIO config.
 * @return The OIIO name of the detected color space.
 */
std::string getImageColorSpace(const oiio::ImageSpec& oiioSpec, const std::string& defaultColorSpace = "", const std::string& imagePath = "");

}  // namespace image
}  // namespace aliceVision
