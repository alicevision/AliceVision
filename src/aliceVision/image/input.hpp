// This file is part of the AliceVision project.
// Copyright (c) 2016 AliceVision contributors.
// Copyright (c) 2012 openMVG contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#ifdef __CUDA_FP16_HPP__
#define __CUDA_FP16_HPP_BAK__ __CUDA_FP16_HPP__
#undef __CUDA_FP16_HPP__
#endif

#include "Image.hpp"
#include "pixelTypes.hpp"
#include "colorspace.hpp"

#ifdef __CUDA_FP16_HPP_BAK__
#define __CUDA_FP16_HPP__ __CUDA_FP16_HPP_BAK__ 
#undef __CUDA_FP16_HPP_BAK__
#endif

#include <aliceVision/types.hpp>

#include <OpenImageIO/paramlist.h>
#include <OpenImageIO/imagebuf.h>
#include <OpenImageIO/color.h>

#include <cstddef>
#include <map>
#include <string>
#include <vector>

namespace aliceVision {

class rgb;

namespace image {

/**
 * @brief Available raw processing methods
 */
enum class ERawColorInterpretation
{
    /// Debayering without any color processing
    None,
    /// Simple neutralization
    LibRawNoWhiteBalancing,
    /// Use internal white balancing from libraw
    LibRawWhiteBalancing,
    /// If DCP file is not available throw an exception
    DcpLinearProcessing,
    /// If DCP file is not available throw an exception
    DcpMetadata,
    /// Access aliceVision:rawColorInterpretation metadata to set the method
    Auto
};

std::string ERawColorInterpretation_informations();
ERawColorInterpretation ERawColorInterpretation_stringToEnum(const std::string& dataType);
std::string ERawColorInterpretation_enumToString(const ERawColorInterpretation dataType);
std::ostream& operator<<(std::ostream& os, ERawColorInterpretation dataType);
std::istream& operator>>(std::istream& in, ERawColorInterpretation& dataType);

/**
 * @brief Return a list of extensions supported by OpenImageIO (ie. extensions existing in extension_list from imageio.h).
 *        The list of supported extensions also includes video formats.
 * @return a vector containing all the extensions supported by OpenImageIO.
 */
std::vector<std::string> getSupportedExtensions();

/**
 * @brief Check if an input image extension is supported by OpenImageIO (ie. it exists in extension_list from imageio.h).
 *        This function might return true if the input is a video rather than an image, as long as the video format is
 *        supported by OpenImageIO.
 * @param[in] extension the input image extension.
 * @return true if the extension is valid and supported by OpenImageIO, false otherwise.
 */
bool isSupported(const std::string& extension);

/**
 * @brief Check if the extension is a video format supported by OpenImageIO, based on the list provided by OpenImageIO
 *        (https://openimageio.readthedocs.io/en/latest/builtinplugins.html#movie-formats-using-ffmpeg).
 * @param[in] extension the input file's extension.
 * @return true if the extension is a valid video extension supported by OpenImageIO, false otherwise.
 */
bool isVideoExtension(const std::string& extension);

/**
 * @brief aggregate for multiple image reading options
 */
struct ImageReadOptions
{
    ImageReadOptions(EImageColorSpace workingColorSpace = EImageColorSpace::AUTO,
                     EImageColorSpace inputColorSpace = EImageColorSpace::AUTO,
                     ERawColorInterpretation rawColorInterpretation = ERawColorInterpretation::LibRawWhiteBalancing,
                     const std::string& colorProfile = "",
                     const bool useDCPColorMatrixOnly = true,
                     const oiio::ROI& roi = oiio::ROI())
      : workingColorSpace(workingColorSpace),
        inputColorSpace(inputColorSpace),
        rawColorInterpretation(rawColorInterpretation),
        colorProfileFileName(colorProfile),
        useDCPColorMatrixOnly(useDCPColorMatrixOnly),
        doWBAfterDemosaicing(false),
        demosaicingAlgo("AHD"),
        highlightMode(0),
        rawAutoBright(false),
        rawExposureAdjustment(1.0),
        correlatedColorTemperature(-1.0),
        subROI(roi)
    {}

    EImageColorSpace workingColorSpace;
    EImageColorSpace inputColorSpace;
    ERawColorInterpretation rawColorInterpretation;
    std::string colorProfileFileName;
    bool useDCPColorMatrixOnly;
    bool doWBAfterDemosaicing;
    std::string demosaicingAlgo;
    int highlightMode;
    bool rawAutoBright;
    float rawExposureAdjustment;
    double correlatedColorTemperature;
    // ROI for this image.
    // If the image contains an roi, this is the roi INSIDE the roi.
    oiio::ROI subROI;
};

/**
 * @brief convert an oiio::ParamValueList into metadata string map
 * @param[in] metadata An instance of oiio::ParamValueList
 * @return std::map Metadata string map
 */
// Warning: type conversion problems from string to param value, we may lose some metadata with string maps
std::map<std::string, std::string> getMapFromMetadata(const oiio::ParamValueList& metadata);

/**
 * @brief extract metadata from an image for a given path
 * @param[in] path The given path to the image
 * @param[out] width The image header width
 * @param[out] height The image header height
 * @return metadata All metadata find in the image
 */
oiio::ParamValueList readImageMetadata(const std::string& path, int& width, int& height);

/**
 * @brief extract metadata from an image for a given path
 * @param[in] path The given path to the image
 * @return metadata All metadata find in the image
 */
oiio::ParamValueList readImageMetadata(const std::string& path);

/**
 * @brief extract entire image specification from an image for a given path
 * @param[in] path The given path to the image
 * @return imageSpec Specification describing the image
 */
oiio::ImageSpec readImageSpec(const std::string& path);

/**
 * @brief return the size of the image for a given path
 * @param path The given path to the image
 * @param[out] width The image header width
 * @param[out] height The image header height
 */
void readImageSize(const std::string& path, int& width, int& height);

/**
 * @brief read an image with a given path and buffer
 * @param[in] path The given path to the image
 * @param[out] image The output image buffer
 * @param[in] image color space
 */
void readImage(const std::string& path, Image<float>& image, const ImageReadOptions& imageReadOptions);
void readImage(const std::string& path, Image<unsigned char>& image, const ImageReadOptions& imageReadOptions);
void readImage(const std::string& path, Image<IndexT>& image, const ImageReadOptions& imageReadOptions);
void readImage(const std::string& path, Image<RGBAfColor>& image, const ImageReadOptions& imageReadOptions);
void readImage(const std::string& path, Image<RGBAColor>& image, const ImageReadOptions& imageReadOptions);
void readImage(const std::string& path, Image<RGBfColor>& image, const ImageReadOptions& imageReadOptions);
void readImage(const std::string& path, Image<RGBColor>& image, const ImageReadOptions& imageReadOptions);

/**
 * @brief Read an image from an encoded image file held in memory (PNG, JPEG, EXR...).
 * @param[in] data Encoded file bytes. They are only read during the call.
 * @param[in] size Number of bytes in data.
 * @param[in] formatHint File extension identifying the format, without the dot (e.g. "png", "exr").
 * @param[out] image Decoded image.
 * @param[in] imageReadOptions Same options as readImage. Camera raw images are not supported.
 * @note The default input color space follows readImage: linear for "exr", sRGB otherwise, unless the
 *       metadata says otherwise.
 * @throws std::exception when the data cannot be decoded.
 */
void readImageFromMemory(const void* data, std::size_t size, const std::string& formatHint, Image<float>& image, const ImageReadOptions& imageReadOptions);
void readImageFromMemory(const void* data, std::size_t size, const std::string& formatHint, Image<unsigned char>& image, const ImageReadOptions& imageReadOptions);
void readImageFromMemory(const void* data, std::size_t size, const std::string& formatHint, Image<IndexT>& image, const ImageReadOptions& imageReadOptions);
void readImageFromMemory(const void* data, std::size_t size, const std::string& formatHint, Image<RGBAfColor>& image, const ImageReadOptions& imageReadOptions);
void readImageFromMemory(const void* data, std::size_t size, const std::string& formatHint, Image<RGBAColor>& image, const ImageReadOptions& imageReadOptions);
void readImageFromMemory(const void* data, std::size_t size, const std::string& formatHint, Image<RGBfColor>& image, const ImageReadOptions& imageReadOptions);
void readImageFromMemory(const void* data, std::size_t size, const std::string& formatHint, Image<RGBColor>& image, const ImageReadOptions& imageReadOptions);

/**
 * @brief read an image with a given path and buffer without any processing such as color conversion
 * @param[in] path The given path to the image
 * @param[out] image The output image buffer
 */
void readImageDirect(const std::string& path, Image<IndexT>& image);
void readImageDirect(const std::string& path, Image<unsigned char>& image);

/**
 * @brief log information about the memory usage of the OIIO default shared image cache
 */
void logOIIOImageCacheInfo();

bool isRawFormat(const std::string& path);

bool tryLoadMask(Image<unsigned char>* mask,
                 const std::vector<std::string>& masksFolders,
                 const IndexT viewId,
                 const std::string& srcImage,
                 const std::string& fileExtension);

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
* @brief List all images found in the directory path
* if path is a file, then only this path is considered
* A file is considered an image if its extension match oiio known extensions
* @param images the result list of images
* @param path the filesystem path to check
* @return true if no error happened
*/
bool listImages(std::vector<std::string> & images, const std::string & path);

}  // namespace image
}  // namespace aliceVision
