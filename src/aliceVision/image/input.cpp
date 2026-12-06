// This file is part of the AliceVision project.
// Copyright (c) 2016 AliceVision contributors.
// Copyright (c) 2012 openMVG contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/image/input.hpp>
#include <aliceVision/image/io.hpp>

#include <aliceVision/image/Image.hpp>
#include <aliceVision/image/colorspace.hpp>
#include <aliceVision/image/dcp.hpp>
#include <aliceVision/stl/mapUtils.hpp>
#include <aliceVision/system/Logger.hpp>
#include <aliceVision/utils/filesIO.hpp>

#include <OpenImageIO/imageio.h>
#include <OpenImageIO/imagebuf.h>
#include <OpenImageIO/imagebufalgo.h>
#include <OpenImageIO/color.h>
#include <OpenImageIO/imagecache.h>
#include <OpenImageIO/filesystem.h>

#include <boost/algorithm/string.hpp>

#include <cstring>
#include <filesystem>
#include <functional>
#include <stdexcept>
#include <iostream>
#include <cmath>
#include <algorithm>
#include <cctype>
#include <utility>

namespace aliceVision {
namespace image {

namespace fs = std::filesystem;

std::string ERawColorInterpretation_informations()
{
    return "Raw color interpretation :\n"
           "* none : None \n"
           "* librawnowhitebalancing : libRaw without white balancing \n"
           "* librawwhitebalancing : libRaw with white balancing \n"
           "* dcplinearprocessing : DCP linear processing \n"
           "* dcpmetadata : None but DCP info embedded in metadata";
}

ERawColorInterpretation ERawColorInterpretation_stringToEnum(const std::string& rawColorInterpretation)
{
    std::string type = rawColorInterpretation;
    std::transform(type.begin(), type.end(), type.begin(), ::tolower);  // tolower

    if (type == "none" || type == "")
        return ERawColorInterpretation::None;
    if (type == "librawnowhitebalancing")
        return ERawColorInterpretation::LibRawNoWhiteBalancing;
    if (type == "librawwhitebalancing")
        return ERawColorInterpretation::LibRawWhiteBalancing;
    if (type == "dcplinearprocessing")
        return ERawColorInterpretation::DcpLinearProcessing;
    if (type == "dcpmetadata")
        return ERawColorInterpretation::DcpMetadata;
    if (type == "auto")
        return ERawColorInterpretation::Auto;

    throw std::out_of_range("Invalid raw color interpretation : " + rawColorInterpretation);
}

std::string ERawColorInterpretation_enumToString(const ERawColorInterpretation rawColorInterpretation)
{
    switch (rawColorInterpretation)
    {
        case ERawColorInterpretation::None:
            return "none";
        case ERawColorInterpretation::LibRawNoWhiteBalancing:
            return "librawnowhitebalancing";
        case ERawColorInterpretation::LibRawWhiteBalancing:
            return "librawwhitebalancing";
        case ERawColorInterpretation::DcpLinearProcessing:
            return "dcpLinearprocessing";
        case ERawColorInterpretation::DcpMetadata:
            return "dcpmetadata";
        case ERawColorInterpretation::Auto:
            return "auto";
    }
    throw std::out_of_range("Invalid ERawColorInterpretation enum");
}

std::ostream& operator<<(std::ostream& os, ERawColorInterpretation rawColorInterpretation)
{
    return os << ERawColorInterpretation_enumToString(rawColorInterpretation);
}

std::istream& operator>>(std::istream& in, ERawColorInterpretation& rawColorInterpretation)
{
    std::string token(std::istreambuf_iterator<char>(in), {});
    rawColorInterpretation = ERawColorInterpretation_stringToEnum(token);
    return in;
}

std::map<std::string, std::string> getMapFromMetadata(const oiio::ParamValueList& metadata)
{
    std::map<std::string, std::string> metadataMap;

    for (const auto& param : metadata)
        metadataMap.emplace(param.name().string(), param.get_string());

    return metadataMap;
}

oiio::ParamValueList readImageMetadata(const std::string& path, int& width, int& height)
{
    const auto spec = readImageSpec(path);
    width = spec.width;
    height = spec.height;
    return spec.extra_attribs;
}

oiio::ImageSpec readImageSpec(const std::string& path)
{
    oiio::ImageSpec configSpec;
#if OIIO_VERSION >= (10000 * 2 + 100 * 4 + 12)  // OIIO_VERSION >= 2.4.12
    // To disable the application of the orientation, we need the PR https://github.com/OpenImageIO/oiio/pull/3669,
    // so we can disable the auto orientation and keep the metadata.
    configSpec.attribute("raw:user_flip", 0);  // disable auto rotation of the image buffer but keep exif metadata orientation valid
#endif

    std::unique_ptr<oiio::ImageInput> in(oiio::ImageInput::open(path, &configSpec));

    if (!in)
    {
        const std::string error = oiio::geterror();
        throw std::runtime_error("Can't find/open image file '" + path + "': " + (error.empty() ? "unknown OpenImageIO error" : error));
    }

    oiio::ImageSpec spec = in->spec();

    if (!in->close())
    {
        const std::string error = in->geterror();
        throw std::runtime_error("Failed to close image file '" + path + "': " + (error.empty() ? "unknown OpenImageIO error" : error));
    }

    return spec;
}

oiio::ParamValueList readImageMetadata(const std::string& path) { return readImageSpec(path).extra_attribs; }

void readImageSize(const std::string& path, int& width, int& height)
{
    const auto spec = readImageSpec(path);
    width = spec.width;
    height = spec.height;
}

namespace {

/// Allocates the output image for the given size and returns the buffer receiving its pixels.
using PixelAllocator = std::function<void*(int width, int height)>;

/**
 * @brief Pixel allocator resizing an Image (without initializing it) and returning its pixel buffer.
 */
template<typename T>
PixelAllocator pixelAllocator(Image<T>& image)
{
    return [&image](int width, int height) -> void* {
        image.resize(width, height, false);
        return image.data();
    };
}

/**
 * @brief Check the number of channels requested for the output image: 1, 3 or 4.
 */
void checkRequestedChannels(int nchannels, const std::string& name)
{
    if (nchannels == 0)
    {
        ALICEVISION_THROW_ERROR("Requested channels is 0. Image: '" << name << "'.");
    }
    if (nchannels == 2)
    {
        ALICEVISION_THROW_ERROR("Load of 2 channels is not supported. Image: '" << name << "'.");
    }
}

/**
 * @brief Read all the pixels of an image buffer in the given format.
 * @throws std::runtime_error if the image cannot be read.
 */
void readPixels(oiio::ImageBuf& inBuf, oiio::TypeDesc readFormat, const std::string& name)
{
    if (!inBuf.read(0, 0, true, readFormat))
    {
        const std::string error = inBuf.geterror();
        ALICEVISION_THROW_ERROR("Failed to read image '" << name << "': " << (error.empty() ? "unknown OpenImageIO error" : error));
    }
    if (!inBuf.initialized())
    {
        ALICEVISION_THROW_ERROR("Failed to open image '" << name << "'. The file might not exist.");
    }
}

/**
 * @brief Check the number of channels of the source image: 1, 3 or more.
 */
void checkSourceChannels(const oiio::ImageBuf& inBuf, const std::string& name)
{
    if (inBuf.spec().nchannels == 0)
    {
        ALICEVISION_THROW_ERROR("No channel in the input image: '" << name << "'.");
    }
    if (inBuf.spec().nchannels == 2)
    {
        ALICEVISION_THROW_ERROR("Load of 2 channels is not supported. Image: '" << name << "'.");
    }
}

/**
 * @brief Allocate the output image and copy the first channels of an image buffer into it.
 * @param[in] inBuf Source image buffer.
 * @param[in] format Pixel type of the output image.
 * @param[in] nchannels Number of channels of the output image.
 * @param[in] allocatePixels Allocates the output image.
 * @param[in] name Image name, used in messages.
 */
void exportPixels(const oiio::ImageBuf& inBuf, oiio::TypeDesc format, int nchannels, const PixelAllocator& allocatePixels, const std::string& name)
{
    void* const pixels = allocatePixels(inBuf.spec().width, inBuf.spec().height);

    oiio::ROI exportROI = inBuf.roi();
    exportROI.chbegin = 0;
    exportROI.chend = nchannels;

    if (!inBuf.get_pixels(exportROI, format, pixels))
    {
        const std::string error = inBuf.geterror();
        ALICEVISION_THROW_ERROR("Failed to export pixels from image '" << name << "': " << (error.empty() ? "unknown OpenImageIO error" : error));
    }
}

/**
 * @brief Finish an image read: DCP processing, color conversion, channel adaptation and export to an Image.
 * @param[in,out] inBuf Decoded image, in float.
 * @param[in] imgMetadata Metadata of the source image.
 * @param[in] path Source name, used in messages and to guess the default color space from its extension.
 * @param[in] isRawImage True when the source is a camera raw image.
 * @param[in,out] neutral Camera neutral, updated when a DCP profile is applied from the metadata.
 * @param[in] format Pixel type of the output image.
 * @param[in] nchannels Number of channels of the output image.
 * @param[in] allocatePixels Allocates the output image.
 * @param[in] imageReadOptions Read options.
 */
void finalizeReadImage(oiio::ImageBuf& inBuf,
                       const oiio::ParamValueList& imgMetadata,
                       const std::string& path,
                       bool isRawImage,
                       image::DCPProfile::Triple& neutral,
                       oiio::TypeDesc format,
                       int nchannels,
                       const PixelAllocator& allocatePixels,
                       const ImageReadOptions& imageReadOptions)
{
    // Apply DCP profile
    if (!imageReadOptions.colorProfileFileName.empty() && imageReadOptions.rawColorInterpretation == ERawColorInterpretation::DcpLinearProcessing)
    {
        image::DCPProfile dcpProfile(imageReadOptions.colorProfileFileName);

        // oiio::ParamValueList imgMetadata = readImageMetadata(path);
        std::string cam_mul = "";
        if (!imgMetadata.getattribute("raw:cam_mul", cam_mul))
        {
            cam_mul = "{1024, 1024, 1024, 1024}";
            ALICEVISION_LOG_WARNING(
              "[readImage]: cam_mul metadata not available, the openImageIO version might be too old (>= 2.4.5.0 requested for dcp management).");
        }

        std::vector<float> v_mult;
        size_t last = 1;
        size_t next = 1;
        while ((next = cam_mul.find(",", last)) != std::string::npos)
        {
            v_mult.push_back(std::stof(cam_mul.substr(last, next - last)));
            last = next + 1;
        }
        v_mult.push_back(std::stof(cam_mul.substr(last, cam_mul.find("}", last) - last)));

        image::DCPProfile::Triple neutral;
        for (int i = 0; i < 3; i++)
        {
            neutral[i] = v_mult[i] / v_mult[1];
        }

        ALICEVISION_LOG_TRACE("Apply DCP Linear processing with neutral = " << neutral);

        double cct = imageReadOptions.correlatedColorTemperature;

        dcpProfile.applyLinear(inBuf, neutral, cct, imageReadOptions.doWBAfterDemosaicing, imageReadOptions.useDCPColorMatrixOnly);
    }

    // color conversion
    if (imageReadOptions.workingColorSpace == EImageColorSpace::AUTO)
        ALICEVISION_THROW_ERROR("You must specify a requested color space for image file '" + path + "'.");

    // Get color space name. Default image color space is sRGB
    const std::string ext = boost::to_lower_copy(fs::path(path).extension().string());
    const std::string colorSpaceFromMetadata = getImageColorSpace(inBuf.spec(), ext == ".exr" ? "linear" : "sRGB", path);

    std::string fromColorSpaceName = (isRawImage && imageReadOptions.rawColorInterpretation == ERawColorInterpretation::DcpLinearProcessing)
                                       ? "aces2065-1"
                                       : (isRawImage ? "linear"
                                                     : (imageReadOptions.inputColorSpace == EImageColorSpace::AUTO
                                                          ? colorSpaceFromMetadata
                                                          : EImageColorSpace_enumToString(imageReadOptions.inputColorSpace)));

    ALICEVISION_LOG_TRACE("Read image " << path << " (encoded in " << fromColorSpaceName << " colorspace).");

    // Manage oiio GammaX.Y color space assuming that the gamma correction has been applied on an image with sRGB primaries.
    if (fromColorSpaceName.substr(0, 5) == "Gamma")
    {
        // Reverse gamma correction
        oiio::ImageBufAlgo::pow(inBuf, inBuf, std::stof(fromColorSpaceName.substr(5)));
        fromColorSpaceName = "linear";
    }

    DCPProfile dcpProf;
    if ((fromColorSpaceName == "no_conversion") && (imageReadOptions.workingColorSpace != EImageColorSpace::NO_CONVERSION))
    {
        ALICEVISION_LOG_INFO("Source image is in a raw color space and must be converted into " << imageReadOptions.workingColorSpace << ".");
        ALICEVISION_LOG_INFO("Check if a DCP profile is available in the metadata to be applied.");
        if (inBuf.spec().nchannels < 3)
        {
            ALICEVISION_THROW_ERROR("A DCP profile cannot be applied on an image containing less than 3 channels.");
        }

        const std::map<std::string, std::string> imageMetadata = getMapFromMetadata(imgMetadata);

        // load DCP metadata from metadata. An error will be thrown if all required metadata are not there.
        dcpProf.Load(imageMetadata);

        std::string cam_mul =
          map_has_non_empty_value(imageMetadata, "raw:cam_mul") ? imageMetadata.at("raw:cam_mul") : imageMetadata.at("AliceVision:raw:cam_mul");
        std::vector<float> v_mult;
        size_t last = 0;
        size_t next = 1;
        while ((next = cam_mul.find(",", last)) != std::string::npos)
        {
            v_mult.push_back(std::stof(cam_mul.substr(last, next - last)));
            last = next + 1;
        }
        v_mult.push_back(std::stof(cam_mul.substr(last, cam_mul.find("}", last) - last)));

        for (int i = 0; i < 3; i++)
        {
            neutral[i] = v_mult[i] / v_mult[1];
        }

        double cct = imageReadOptions.correlatedColorTemperature;

        dcpProf.applyLinear(inBuf, neutral, cct, imageReadOptions.doWBAfterDemosaicing, imageReadOptions.useDCPColorMatrixOnly);
        fromColorSpaceName = "aces2065-1";
    }

    if ((imageReadOptions.workingColorSpace == EImageColorSpace::NO_CONVERSION) ||
        (imageReadOptions.workingColorSpace == EImageColorSpace_stringToEnum(fromColorSpaceName)))
    {
        // Do nothing. Note that calling imageAlgo::colorconvert() will copy the source buffer
        // even if no conversion is needed.
    }
    else if (EImageColorSpace_isSupportedOIIOEnum(imageReadOptions.workingColorSpace) &&
             EImageColorSpace_isSupportedOIIOEnum(EImageColorSpace_stringToEnum(fromColorSpaceName)))
    {
        const auto colorConfigPath = getAliceVisionOCIOConfig();
        oiio::ImageBuf colorspaceBuf;
        oiio::ColorConfig colorConfig(colorConfigPath);
        oiio::ImageBufAlgo::colorconvert(colorspaceBuf,
                                         inBuf,
                                         fromColorSpaceName,
                                         EImageColorSpace_enumToOIIOString(imageReadOptions.workingColorSpace),
                                         true,
                                         "",
                                         "",
                                         &colorConfig);
        inBuf = colorspaceBuf;
    }
    else
    {
        oiio::ImageBuf colorspaceBuf;
        oiio::ImageBufAlgo::colorconvert(
          colorspaceBuf, inBuf, fromColorSpaceName, EImageColorSpace_enumToOIIOString(imageReadOptions.workingColorSpace));
        inBuf = colorspaceBuf;
    }

    // convert to grayscale if needed
    if (nchannels == 1 && inBuf.spec().nchannels >= 3)
    {
        // conversion region of interest (for inBuf.spec().nchannels > 3)
        oiio::ROI convertionROI = inBuf.roi();
        convertionROI.chbegin = 0;
        convertionROI.chend = 3;

        // compute luminance via a weighted sum of R,G,B
        // (assuming Rec709 primaries and a linear scale)
        const float weights[3] = {.2126f, .7152f, .0722f};  // To be changed if not sRGB Rec 709 Linear.
        oiio::ImageBuf grayscaleBuf;
        oiio::ImageBufAlgo::channel_sum(grayscaleBuf, inBuf, weights, convertionROI);
        inBuf.copy(grayscaleBuf);

        // TODO: if inBuf.spec().nchannels == 4: premult?
    }

    // duplicate first channel for RGB
    if (nchannels >= 3 && inBuf.spec().nchannels == 1)
    {
        oiio::ImageSpec requestedSpec(inBuf.spec().width, inBuf.spec().height, 3, format);
        oiio::ImageBuf requestedBuf(requestedSpec);
        int channelOrder[] = {0, 0, 0};
        float channelValues[] = {0 /*ignore*/, 0 /*ignore*/, 0 /*ignore*/};
        oiio::ImageBufAlgo::channels(requestedBuf, inBuf, 3, channelOrder, channelValues);
        inBuf.swap(requestedBuf);
    }

    // Add an alpha channel if needed
    if (nchannels == 4 && inBuf.spec().nchannels == 3)
    {
        oiio::ImageSpec requestedSpec(inBuf.spec().width, inBuf.spec().height, 3, format);
        oiio::ImageBuf requestedBuf(requestedSpec);
        int channelOrder[] = {0, 1, 2, -1 /*constant value*/};
        float channelValues[] = {0 /*ignore*/, 0 /*ignore*/, 0 /*ignore*/, 1.0};
        oiio::ImageBufAlgo::channels(requestedBuf,
                                     inBuf,
                                     4,  // create an image with 4 channels
                                     channelOrder,
                                     channelValues);  // only the 4th value is used
        inBuf.swap(requestedBuf);
    }

    // copy pixels from oiio to eigen
    exportPixels(inBuf, format, nchannels, allocatePixels, path);
}

/**
 * @brief Configure the LibRaw decoding of a camera raw image file from the read options.
 * @param[in] path Raw image file path, used to read the camera neutral from its metadata.
 * @param[in] imageReadOptions Read options.
 * @param[in,out] configSpec Receives the LibRaw configuration attributes.
 * @param[in,out] neutral Camera neutral, read from the metadata for the DCP raw color interpretations.
 */
void configureRawRead(const std::string& path,
                      const ImageReadOptions& imageReadOptions,
                      oiio::ImageSpec& configSpec,
                      image::DCPProfile::Triple& neutral)
{
    if ((imageReadOptions.rawColorInterpretation == ERawColorInterpretation::DcpLinearProcessing) ||
        (imageReadOptions.rawColorInterpretation == ERawColorInterpretation::DcpMetadata))
    {
        oiio::ParamValueList imgMetadata = readImageMetadata(path);
        std::string cam_mul = "";
        if (!imgMetadata.getattribute("raw:cam_mul", cam_mul))
        {
            cam_mul = "{1024, 1024, 1024, 1024}";
            ALICEVISION_LOG_WARNING(
              "[readImage]: cam_mul metadata not available, the openImageIO version might be too old (>= 2.4.5.0 requested for dcp management).");
        }

        std::vector<float> v_mult;
        size_t last = 1;
        size_t next = 1;
        while ((next = cam_mul.find(",", last)) != std::string::npos)
        {
            v_mult.push_back(std::stof(cam_mul.substr(last, next - last)));
            last = next + 1;
        }
        v_mult.push_back(std::stof(cam_mul.substr(last, cam_mul.find("}", last) - last)));

        for (int i = 0; i < 3; i++)
        {
            neutral[i] = v_mult[i] / v_mult[1];
        }
    }

    ALICEVISION_LOG_TRACE("Neutral from camera = {" << neutral[0] << ", " << neutral[1] << ", " << neutral[2] << "}");

    // libRAW configuration
    // See https://openimageio.readthedocs.io/en/master/builtinplugins.html#raw-digital-camera-files
    // and https://www.libraw.org/docs/API-datastruct-eng.html#libraw_raw_unpack_params_t for raw:balance_clamped and raw:adjust_maximum_thr
    // behavior

#if OIIO_VERSION >= (10000 * 2 + 100 * 4 + 12)  // OIIO_VERSION >= 2.4.12
    // To disable the application of the orientation, we need the PR https://github.com/OpenImageIO/oiio/pull/3669,
    // so we can disable the auto orientation and keep the metadata.
    configSpec.attribute("raw:user_flip", 0);  // disable auto rotation of the image buffer but keep exif metadata orientation valid
#endif

    if (imageReadOptions.rawColorInterpretation == ERawColorInterpretation::None)
    {
        if (imageReadOptions.workingColorSpace != EImageColorSpace::NO_CONVERSION)
        {
            ALICEVISION_THROW_ERROR("Working color space must be set to \"no_conversion\" if raw color interpretation is set to \"none\"");
        }

        float user_mul[4] = {1.f, 1.f, 1.f, 1.f};

        configSpec.attribute("raw:auto_bright", 0);                                                // disable exposure correction
        configSpec.attribute("raw:use_camera_wb", 0);                                              // no white balance correction
        configSpec.attribute("raw:user_mul", oiio::TypeDesc(oiio::TypeDesc::FLOAT, 4), user_mul);  // no neutralization
        configSpec.attribute("raw:use_camera_matrix", 0);                                          // do not use embedded color profile if any
        configSpec.attribute("raw:ColorSpace", "raw");                                             // use raw data
        configSpec.attribute("raw:HighlightMode", imageReadOptions.highlightMode);
        configSpec.attribute("raw:balance_clamped", (imageReadOptions.highlightMode == 0) ? 1 : 0);
        configSpec.attribute("raw:adjust_maximum_thr",
                             static_cast<float>(1.0));  // Use libRaw default value: values above 75% of max are clamped to max.
        configSpec.attribute("raw:Demosaic", imageReadOptions.demosaicingAlgo);
    }
    else if (imageReadOptions.rawColorInterpretation == ERawColorInterpretation::LibRawNoWhiteBalancing)
    {
        configSpec.attribute("raw:auto_bright", imageReadOptions.rawAutoBright);       // automatic exposure correction
        configSpec.attribute("raw:Exposure", imageReadOptions.rawExposureAdjustment);  // manual exposure adjustment
        configSpec.attribute("raw:use_camera_wb", 0);                                  // no white balance correction
        configSpec.attribute("raw:use_camera_matrix", 1);  // do not use embedded color profile if any, except for dng files
        configSpec.attribute("raw:ColorSpace", "Linear");  // use linear colorspace with sRGB primaries
        configSpec.attribute("raw:HighlightMode", imageReadOptions.highlightMode);
        configSpec.attribute("raw:balance_clamped", (imageReadOptions.highlightMode == 0) ? 1 : 0);
        configSpec.attribute("raw:adjust_maximum_thr",
                             static_cast<float>(1.0));  // Use libRaw default value: values above 75% of max are clamped to max.
        configSpec.attribute("raw:Demosaic", imageReadOptions.demosaicingAlgo);
    }
    else if (imageReadOptions.rawColorInterpretation == ERawColorInterpretation::LibRawWhiteBalancing)
    {
        configSpec.attribute("raw:auto_bright", imageReadOptions.rawAutoBright);       // automatic exposure correction
        configSpec.attribute("raw:Exposure", imageReadOptions.rawExposureAdjustment);  // manual exposure adjustment
        configSpec.attribute("raw:use_camera_wb", 1);                                  // white balance correction
        configSpec.attribute("raw:use_camera_matrix", 1);  // do not use embedded color profile if any, except for dng files
        configSpec.attribute("raw:ColorSpace", "Linear");  // use linear colorspace with sRGB primaries
        configSpec.attribute("raw:HighlightMode", imageReadOptions.highlightMode);
        configSpec.attribute("raw:balance_clamped", (imageReadOptions.highlightMode == 0) ? 1 : 0);
        configSpec.attribute("raw:adjust_maximum_thr",
                             static_cast<float>(1.0));  // Use libRaw default value: values above 75% of max are clamped to max.
        configSpec.attribute("raw:Demosaic", imageReadOptions.demosaicingAlgo);
    }
    else if (imageReadOptions.rawColorInterpretation == ERawColorInterpretation::DcpLinearProcessing)
    {
        if (imageReadOptions.colorProfileFileName.empty())
        {
            ALICEVISION_THROW_ERROR("A DCP color profile is required but cannot be found");
        }
        float user_mul[4] = {
          static_cast<float>(neutral[0]), static_cast<float>(neutral[1]), static_cast<float>(neutral[2]), static_cast<float>(neutral[1])};
        if (imageReadOptions.doWBAfterDemosaicing)
        {
            for (int i = 0; i < 4; ++i)
            {
                user_mul[i] = 1.0;
            }
        }
        configSpec.attribute("raw:auto_bright", imageReadOptions.rawAutoBright);       // automatic exposure correction
        configSpec.attribute("raw:Exposure", imageReadOptions.rawExposureAdjustment);  // manual exposure adjustment
        configSpec.attribute("raw:use_camera_wb", 0);                                  // No White balance correction => user_mul is used
        configSpec.attribute("raw:user_mul", oiio::TypeDesc(oiio::TypeDesc::FLOAT, 4), user_mul);
        configSpec.attribute("raw:use_camera_matrix", 0);  // do not use embedded color profile if any
        configSpec.attribute("raw:ColorSpace", "raw");
        configSpec.attribute("raw:HighlightMode", imageReadOptions.highlightMode);
        configSpec.attribute("raw:balance_clamped", (imageReadOptions.highlightMode == 0) ? 1 : 0);
        configSpec.attribute("raw:adjust_maximum_thr",
                             static_cast<float>(1.0));  // Use libRaw default value: values above 75% of max are clamped to max.
        configSpec.attribute("raw:Demosaic", imageReadOptions.demosaicingAlgo);
    }
    else if (imageReadOptions.rawColorInterpretation == ERawColorInterpretation::DcpMetadata)
    {
        if (imageReadOptions.colorProfileFileName.empty())
        {
            ALICEVISION_THROW_ERROR("A DCP color profile is required but cannot be found");
        }
        float user_mul[4] = {
          static_cast<float>(neutral[0]), static_cast<float>(neutral[1]), static_cast<float>(neutral[2]), static_cast<float>(neutral[1])};
        if (imageReadOptions.doWBAfterDemosaicing)
        {
            for (int i = 0; i < 4; ++i)
            {
                user_mul[i] = 1.0;
            }
        }
        configSpec.attribute("raw:auto_bright", 0);                                                // disable exposure correction
        configSpec.attribute("raw:use_camera_wb", 0);                                              // no white balance correction
        configSpec.attribute("raw:user_mul", oiio::TypeDesc(oiio::TypeDesc::FLOAT, 4), user_mul);  // no neutralization
        configSpec.attribute("raw:use_camera_matrix", 0);                                          // do not use embedded color profile if any
        configSpec.attribute("raw:ColorSpace", "raw");                                             // use raw data
        configSpec.attribute("raw:HighlightMode", imageReadOptions.highlightMode);
        configSpec.attribute("raw:balance_clamped", (imageReadOptions.highlightMode == 0) ? 1 : 0);
        configSpec.attribute("raw:adjust_maximum_thr",
                             static_cast<float>(1.0));  // Use libRaw default value: values above 75% of max are clamped to max.
        configSpec.attribute("raw:Demosaic", imageReadOptions.demosaicingAlgo);
    }
    else
    {
        ALICEVISION_THROW_ERROR("[image] readImage: invalid rawColorInterpretation "
                                << ERawColorInterpretation_enumToString(imageReadOptions.rawColorInterpretation) << ".");
    }
}

void readImage(const std::string& path, oiio::TypeDesc format, int nchannels, const PixelAllocator& allocatePixels, const ImageReadOptions& imageReadOptions)
{
    ALICEVISION_LOG_DEBUG("[IO] Read Image: " << path);

    checkRequestedChannels(nchannels, path);

    oiio::ImageSpec configSpec;

    const bool isRawImage = isRawFormat(path);
    image::DCPProfile::Triple neutral = {1.0, 1.0, 1.0};

    if (isRawImage)
    {
        configureRawRead(path, imageReadOptions, configSpec, neutral);
    }

    oiio::ImageBuf inBuf(path, 0, 0, NULL, &configSpec);

    readPixels(inBuf, oiio::TypeDesc::FLOAT, path);  // force image conversion to float (for grayscale and color space conversion)
    checkSourceChannels(inBuf, path);

    oiio::ParamValueList imgMetadata = readImageMetadata(path);
    if (isRawImage)
    {
        // Check orientation metadata. If image is mirrored, mirror it back and update orientation metadata
        int orientation = imgMetadata.get_int("orientation", -1);

        if (orientation == 2 || orientation == 4 || orientation == 5 || orientation == 7)
        {
            // horizontal mirroring
            oiio::ImageBuf inBufMirrored = oiio::ImageBufAlgo::flop(inBuf);
            inBuf = inBufMirrored;

            orientation += (orientation == 2 || orientation == 4) ? -1 : 1;
        }
    }

    finalizeReadImage(inBuf, imgMetadata, path, isRawImage, neutral, format, nchannels, allocatePixels, imageReadOptions);
}

/**
 * @brief Read an image from an encoded file held in memory.
 * @param[in] data Encoded file bytes.
 * @param[in] size Number of bytes in data.
 * @param[in] formatHint File extension identifying the format, without the dot (e.g. "png", "exr").
 * @param[in] format Pixel type of the output image.
 * @param[in] nchannels Number of channels of the output image (1, 3 or 4).
 * @param[in] allocatePixels Allocates the output image.
 * @param[in] imageReadOptions Read options. Camera raw images are not supported.
 */
void readImageFromMemory(const void* data,
                         std::size_t size,
                         const std::string& formatHint,
                         oiio::TypeDesc format,
                         int nchannels,
                         const PixelAllocator& allocatePixels,
                         const ImageReadOptions& imageReadOptions)
{
    // Only used as a name for OIIO to choose its reader and for messages: nothing is read from disk.
    const std::string sourceName = "memory." + formatHint;

    ALICEVISION_LOG_DEBUG("[IO] Read Image from memory: " << sourceName << " (" << size << " bytes)");

    if (data == nullptr || size == 0)
    {
        ALICEVISION_THROW_ERROR("No data to read for image '" << sourceName << "'.");
    }
    checkRequestedChannels(nchannels, sourceName);

    // The proxy must outlive every access of inBuf to the encoded data.
    oiio::Filesystem::IOMemReader memReader(data, size);
    const oiio::ImageSpec configSpec;
    oiio::ImageBuf inBuf(sourceName, 0, 0, nullptr, &configSpec, &memReader);

    readPixels(inBuf, oiio::TypeDesc::FLOAT, sourceName);  // force image conversion to float (for grayscale and color space conversion)
    if (inBuf.file_format_name() == "raw")
    {
        ALICEVISION_THROW_ERROR("Camera raw images cannot be read from memory. Image: '" << sourceName << "'.");
    }
    checkSourceChannels(inBuf, sourceName);

    image::DCPProfile::Triple neutral = {1.0, 1.0, 1.0};
    const oiio::ParamValueList imgMetadata = inBuf.spec().extra_attribs;
    finalizeReadImage(inBuf, imgMetadata, sourceName, false, neutral, format, nchannels, allocatePixels, imageReadOptions);
}

/**
 * @brief Read a single-channel image in the given format, without any conversion.
 */
void readImageNoFloat(const std::string& path, oiio::TypeDesc format, const PixelAllocator& allocatePixels)
{
    oiio::ImageSpec configSpec;

    oiio::ImageBuf inBuf(path, 0, 0, NULL, &configSpec);

    readPixels(inBuf, format, path);

    // check picture channels number
    if (inBuf.spec().nchannels != 1)
    {
        ALICEVISION_THROW_ERROR("Can't load channels of image file '" << path << "'.");
    }

    // copy pixels from oiio to eigen
    exportPixels(inBuf, format, 1, allocatePixels, path);
}

/**
 * @brief OpenImageIO pixel format and number of channels matching a pixel type.
 */
template<ReadablePixel T>
constexpr std::pair<oiio::TypeDesc::BASETYPE, int> oiioPixelFormat()
{
    if constexpr (std::same_as<T, float>)
    {
        return {oiio::TypeDesc::FLOAT, 1};
    }
    else if constexpr (std::same_as<T, unsigned char>)
    {
        return {oiio::TypeDesc::UINT8, 1};
    }
    else if constexpr (std::same_as<T, IndexT>)
    {
        return {oiio::TypeDesc::UINT32, 1};
    }
    else if constexpr (std::same_as<T, RGBfColor>)
    {
        return {oiio::TypeDesc::FLOAT, 3};
    }
    else if constexpr (std::same_as<T, RGBColor>)
    {
        return {oiio::TypeDesc::UINT8, 3};
    }
    else if constexpr (std::same_as<T, RGBAfColor>)
    {
        return {oiio::TypeDesc::FLOAT, 4};
    }
    else
    {
        static_assert(std::same_as<T, RGBAColor>);
        return {oiio::TypeDesc::UINT8, 4};
    }
}

}  // namespace

template<ReadablePixel T>
void readImage(const std::string& path, Image<T>& image, const ImageReadOptions& imageReadOptions)
{
    const auto [format, nchannels] = oiioPixelFormat<T>();
    readImage(path, format, nchannels, pixelAllocator(image), imageReadOptions);
}

template void readImage(const std::string&, Image<float>&, const ImageReadOptions&);
template void readImage(const std::string&, Image<unsigned char>&, const ImageReadOptions&);
template void readImage(const std::string&, Image<IndexT>&, const ImageReadOptions&);
template void readImage(const std::string&, Image<RGBfColor>&, const ImageReadOptions&);
template void readImage(const std::string&, Image<RGBColor>&, const ImageReadOptions&);
template void readImage(const std::string&, Image<RGBAfColor>&, const ImageReadOptions&);
template void readImage(const std::string&, Image<RGBAColor>&, const ImageReadOptions&);

void readImageDirect(const std::string& path, Image<unsigned char>& image)
{
    readImageNoFloat(path, oiio::TypeDesc::UINT8, pixelAllocator(image));
}

void readImageDirect(const std::string& path, Image<IndexT>& image)
{
    readImageNoFloat(path, oiio::TypeDesc::UINT32, pixelAllocator(image));
}

template<ReadablePixel T>
void readImageFromMemory(const void* data,
                         std::size_t size,
                         const std::string& formatHint,
                         Image<T>& image,
                         const ImageReadOptions& imageReadOptions)
{
    const auto [format, nchannels] = oiioPixelFormat<T>();
    readImageFromMemory(data, size, formatHint, format, nchannels, pixelAllocator(image), imageReadOptions);
}

template void readImageFromMemory(const void*, std::size_t, const std::string&, Image<float>&, const ImageReadOptions&);
template void readImageFromMemory(const void*, std::size_t, const std::string&, Image<unsigned char>&, const ImageReadOptions&);
template void readImageFromMemory(const void*, std::size_t, const std::string&, Image<IndexT>&, const ImageReadOptions&);
template void readImageFromMemory(const void*, std::size_t, const std::string&, Image<RGBfColor>&, const ImageReadOptions&);
template void readImageFromMemory(const void*, std::size_t, const std::string&, Image<RGBColor>&, const ImageReadOptions&);
template void readImageFromMemory(const void*, std::size_t, const std::string&, Image<RGBAfColor>&, const ImageReadOptions&);
template void readImageFromMemory(const void*, std::size_t, const std::string&, Image<RGBAColor>&, const ImageReadOptions&);

bool tryLoadMask(Image<unsigned char>* mask,
                 const std::vector<std::string>& masksFolders,
                 const IndexT viewId,
                 const std::string& srcImage,
                 const std::string& fileExtension)
{

    for (const auto& masksFolderStr : masksFolders)
    {

        if (!masksFolderStr.empty() && utils::exists(masksFolderStr))
        {
            const auto masksFolder = fs::path(masksFolderStr);
            const auto idMaskPath = masksFolder / fs::path(std::to_string(viewId)).replace_extension(fileExtension);
            const auto nameMaskPath = masksFolder / fs::path(srcImage).filename().replace_extension(fileExtension);

            if (utils::exists(idMaskPath))
            {
                readImage(idMaskPath.string(), *mask, EImageColorSpace::LINEAR);
                return true;
            }
            else if (utils::exists(nameMaskPath))
            {
                readImage(nameMaskPath.string(), *mask, EImageColorSpace::LINEAR);
                return true;
            }
        }
    }
    return false;
}

}  // namespace image
}  // namespace aliceVision
