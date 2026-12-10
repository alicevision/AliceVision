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

#include <concepts>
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
 * @brief aggregate for multiple image reading options
 */
struct ImageReadOptions
{
    ImageReadOptions(EImageColorSpace workingColorSpace = EImageColorSpace::AUTO,
                     EImageColorSpace inputColorSpace = EImageColorSpace::AUTO,
                     ERawColorInterpretation rawColorInterpretation = ERawColorInterpretation::LibRawWhiteBalancing,
                     const std::string& colorProfile = "",
                     const bool useDCPColorMatrixOnly = true)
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
        outputWidth(0),
        outputHeight(0),
        scale(1.0)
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

    /**
     * @brief Size of the output image. The image is resized right after decoding, before any color processing.
     *        - both <= 0: scale is used
     *        - only one > 0: it is used and the other one keeps the source aspect ratio
     *        - both > 0: the image is resized to exactly outputWidth x outputHeight
     */
    int outputWidth;
    int outputHeight;

    /**
     * @brief Scale factor of the output image, used only if both outputWidth and outputHeight are <= 0.
     *        Each dimension is multiplied by it and rounded (at least 1 pixel). A value <= 0 or 1 means no resize.
     */
    double scale;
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
 * @brief Pixel types that readImage and readImageFromMemory can decode into.
 */
template<typename T>
concept ReadablePixel = std::same_as<T, float> || std::same_as<T, unsigned char> || std::same_as<T, IndexT> ||
                        std::same_as<T, RGBAfColor> || std::same_as<T, RGBAColor> || std::same_as<T, RGBfColor> ||
                        std::same_as<T, RGBColor>;

/**
 * @brief read an image with a given path and buffer
 * @param[in] path The given path to the image
 * @param[out] image The output image buffer
 * @param[in] imageReadOptions Read options (color spaces, raw processing...)
 */
template<ReadablePixel T>
void readImage(const std::string& path, Image<T>& image, const ImageReadOptions& imageReadOptions);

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
template<ReadablePixel T>
void readImageFromMemory(const void* data, std::size_t size, const std::string& formatHint, Image<T>& image, const ImageReadOptions& imageReadOptions);

/**
 * @brief read an image with a given path and buffer without any processing such as color conversion
 * @param[in] path The given path to the image
 * @param[out] image The output image buffer
 */
void readImageDirect(const std::string& path, Image<IndexT>& image);
void readImageDirect(const std::string& path, Image<unsigned char>& image);


bool tryLoadMask(Image<unsigned char>* mask,
                 const std::vector<std::string>& masksFolders,
                 const IndexT viewId,
                 const std::string& srcImage,
                 const std::string& fileExtension);

}  // namespace image
}  // namespace aliceVision
