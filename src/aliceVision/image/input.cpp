// This file is part of the AliceVision project.
// Copyright (c) 2016 AliceVision contributors.
// Copyright (c) 2012 openMVG contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/image/input.hpp>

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
#include <stdexcept>
#include <iostream>
#include <cmath>
#include <algorithm>
#include <cctype>

namespace aliceVision {
namespace image {

namespace fs = std::filesystem;

EImageColorSpace getImageColorSpace(const std::string& imagePath)
{
    oiio::ImageSpec metadataSpec;

    metadataSpec.extra_attribs = readImageMetadata(imagePath);

    std::string colorSpace = metadataSpec.get_string_attribute("AliceVision:ColorSpace", "");  // default image color space is empty
    if (!colorSpace.empty())
    {
        ALICEVISION_LOG_TRACE("Read image " << imagePath << " (encoded in " << colorSpace
                                            << " colorspace according to AliceVision:ColorSpace metadata).");
    }
    else
    {
        colorSpace = metadataSpec.get_string_attribute("oiio:ColorSpace", "");  // Check oiio metadata
        if ((colorSpace == "Linear") || (colorSpace == ""))
        {
            const std::string colorSpaceFromFileName = getGlobalColorConfigOCIO().getColorSpaceFromFilepath(imagePath);
            if (!colorSpaceFromFileName.empty())
            {
                ALICEVISION_LOG_TRACE("Read image " << imagePath << " (encoded in " << colorSpaceFromFileName
                                                    << " colorspace according to file name).");
                colorSpace = colorSpaceFromFileName;
            }
            else if (!colorSpace.empty())
            {
                ALICEVISION_LOG_TRACE("Read image " << imagePath << " (encoded in " << colorSpace
                                                    << " colorspace according to oiio:ColorSpace metadata).");
            }
            else
            {
                ALICEVISION_LOG_TRACE("Read image " << imagePath << " (no colorspace info, supposed to be encoded in sRGB).");
                colorSpace = "sRGB";
            }
        }
    }

    if (!EImageColorSpace_isSupportedOIIOstring(colorSpace))
    {
        const size_t npos = imagePath.find_last_of(".");
        const std::string ext = imagePath.substr(npos + 1);
        const std::string forcedColorSpace = (ext == "exr" || ext == "EXR") ? "linear" : "sRGB";

        ALICEVISION_LOG_WARNING("The color space " << colorSpace << " detected for " << imagePath << " is not supported. Force Color space to "
                                                   << forcedColorSpace << ".");
        colorSpace = forcedColorSpace;
    }

    return EImageColorSpace_stringToEnum(colorSpace);
}

std::string getImageColorSpace(const OIIO::ImageSpec& oiioSpec, const std::string& defaultColorSpace = "", const std::string& imagePath = "")
{
    std::string colorSpaceFromFileName = "";
    if (!imagePath.empty())
    {
        // Use only filename for color space inferring
        const std::string filename = fs::path(imagePath).filename().string(); 
        colorSpaceFromFileName = getGlobalColorConfigOCIO().getColorSpaceFromFilepath(filename);
        boost::algorithm::to_lower(colorSpaceFromFileName);
    }

    std::map<std::string, std::string> mapColorSpaces;

    for (const auto& m : oiioSpec.extra_attribs)
    {
        const std::string name = m.name().string();

        if (name.find("oiio:ColorSpace") != name.npos)
        {
            mapColorSpaces.emplace("oiio:ColorSpace", m.get_string());
        }
        else if (name.find("AliceVision:ColorSpace") != name.npos)
        {
            mapColorSpaces.emplace("AliceVision:ColorSpace", m.get_string());
        }
        else if (name.find(":workPlateColourSpace") != name.npos)
        {
            mapColorSpaces.emplace("workPlateColourSpace", m.get_string());
        }
    }

    std::string colorSpace = defaultColorSpace;

    if (mapColorSpaces.find("AliceVision:ColorSpace") != mapColorSpaces.end())
    {
        colorSpace = mapColorSpaces.at("AliceVision:ColorSpace");
    }
    else if (mapColorSpaces.find("workPlateColourSpace") != mapColorSpaces.end())
    {
        colorSpace = mapColorSpaces.at("workPlateColourSpace");
    }
    else if (!colorSpaceFromFileName.empty() && colorSpaceFromFileName != "raw")
    {
        colorSpace = colorSpaceFromFileName;
    }
    else if (mapColorSpaces.find("oiio:ColorSpace") != mapColorSpaces.end())
    {
        colorSpace = mapColorSpaces.at("oiio:ColorSpace");
    }

    ALICEVISION_LOG_TRACE("Detected image color space: " << colorSpace);

    if (!EImageColorSpace_isSupportedOIIOstring(colorSpace))
    {
        colorSpace = defaultColorSpace;
        ALICEVISION_LOG_WARNING("Detected color space " << colorSpace << " is not supported. Set image color space to " << defaultColorSpace);
    }

    return colorSpace;
}

std::vector<std::string> getSupportedExtensions()
{
    std::vector<std::string> supportedExtensions;

    // oiio::get_extension_map() contains the parsed "extension_list" with each
    // supported format and its associated extensions
    for (const auto& [formatName, extensions] : oiio::get_extension_map())
    {
        for (const auto& extension : extensions)
        {
            supportedExtensions.push_back("." + extension);
        }
    }

    return supportedExtensions;
}

bool isSupported(const std::string& extension)
{
    const std::vector<std::string> supportedExtensions = getSupportedExtensions();

    const auto start = supportedExtensions.begin();
    const auto end = supportedExtensions.end();
    return (std::find(start, end, boost::to_lower_copy(extension)) != end);
}

bool isVideoExtension(const std::string& extension)
{
    // List provided by OpenImageIO:
    // https://openimageio.readthedocs.io/en/latest/builtinplugins.html#movie-formats-using-ffmpeg
    static const std::array<std::string, 11> supportedExtensions = {
      ".avi", ".qt", ".mov", ".mp4", ".m4a", ".m4v", ".3gp", ".3g2", ".mj2", ".m4v", ".mpg"};
    const auto start = supportedExtensions.begin();
    const auto end = supportedExtensions.end();
    return (std::find(start, end, boost::to_lower_copy(extension)) != end);
}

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

bool isRawFormat(const std::string& path)
{
    std::unique_ptr<oiio::ImageInput> in(oiio::ImageInput::open(path));
    if (!in)
    {
        const std::string error = oiio::geterror();
        ALICEVISION_THROW_ERROR("The input image file '" << path << "' cannot be opened or does not exist: "
                                << (error.empty() ? "unknown OpenImageIO error" : error));
    }
    std::string imgFormat = in->format_name();

    return (imgFormat.compare("raw") == 0);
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
 * @param[out] image Output image.
 * @param[in] imageReadOptions Read options.
 */
template<typename T>
void finalizeReadImage(oiio::ImageBuf& inBuf,
                       const oiio::ParamValueList& imgMetadata,
                       const std::string& path,
                       bool isRawImage,
                       image::DCPProfile::Triple& neutral,
                       oiio::TypeDesc format,
                       int nchannels,
                       Image<T>& image,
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
    image.resize(inBuf.spec().width, inBuf.spec().height, false);
    {
        oiio::ROI exportROI = inBuf.roi();
        exportROI.chbegin = 0;
        exportROI.chend = nchannels;

        if (!inBuf.get_pixels(exportROI, format, image.data()))
        {
            const std::string error = inBuf.geterror();
            ALICEVISION_THROW_ERROR("Failed to export pixels from image file '" << path << "': "
                                    << (error.empty() ? "unknown OpenImageIO error" : error));
        }
    }
}

template<typename T>
void readImage(const std::string& path, oiio::TypeDesc format, int nchannels, Image<T>& image, const ImageReadOptions& imageReadOptions)
{
    ALICEVISION_LOG_DEBUG("[IO] Read Image: " << path);

    // check requested channels number
    if (nchannels == 0)
        ALICEVISION_THROW_ERROR("Requested channels is 0. Image file: '" + path + "'.");
    if (nchannels == 2)
        ALICEVISION_THROW_ERROR("Load of 2 channels is not supported. Image file: '" + path + "'.")

    oiio::ImageSpec configSpec;

    const bool isRawImage = isRawFormat(path);
    image::DCPProfile::Triple neutral = {1.0, 1.0, 1.0};

    if (isRawImage)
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

    oiio::ImageBuf inBuf(path, 0, 0, NULL, &configSpec);

    if (!inBuf.read(0, 0, true, oiio::TypeDesc::FLOAT))  // force image conversion to float (for grayscale and color space conversion)
    {
        const std::string error = inBuf.geterror();
        ALICEVISION_THROW_ERROR("Failed to read image file '" << path << "': " << (error.empty() ? "unknown OpenImageIO error" : error));
    }

    if (!inBuf.initialized())
        ALICEVISION_THROW_ERROR("Failed to open the image file: '" << path << "'. The file might not exist.");
    // check picture channels number
    if (inBuf.spec().nchannels == 0)
        ALICEVISION_THROW_ERROR("No channel in the input image file: '" + path + "'.");
    if (inBuf.spec().nchannels == 2)
        ALICEVISION_THROW_ERROR("Load of 2 channels is not supported. Image file: '" + path + "'.");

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

    finalizeReadImage(inBuf, imgMetadata, path, isRawImage, neutral, format, nchannels, image, imageReadOptions);
}

/**
 * @brief Read an image from an encoded file held in memory.
 * @param[in] data Encoded file bytes.
 * @param[in] size Number of bytes in data.
 * @param[in] formatHint File extension identifying the format, without the dot (e.g. "png", "exr").
 * @param[in] format Pixel type of the output image.
 * @param[in] nchannels Number of channels of the output image (1, 3 or 4).
 * @param[out] image Output image.
 * @param[in] imageReadOptions Read options. Camera raw images are not supported.
 */
template<typename T>
void readImageFromMemory(const void* data,
                         std::size_t size,
                         const std::string& formatHint,
                         oiio::TypeDesc format,
                         int nchannels,
                         Image<T>& image,
                         const ImageReadOptions& imageReadOptions)
{
    // Only used as a name for OIIO to choose its reader and for messages: nothing is read from disk.
    const std::string sourceName = "memory." + formatHint;

    ALICEVISION_LOG_DEBUG("[IO] Read Image from memory: " << sourceName << " (" << size << " bytes)");

    if (data == nullptr || size == 0)
    {
        ALICEVISION_THROW_ERROR("No data to read for image '" << sourceName << "'.");
    }
    if (nchannels == 0)
    {
        ALICEVISION_THROW_ERROR("Requested channels is 0. Image: '" << sourceName << "'.");
    }
    if (nchannels == 2)
    {
        ALICEVISION_THROW_ERROR("Load of 2 channels is not supported. Image: '" << sourceName << "'.");
    }

    // The proxy must outlive every access of inBuf to the encoded data.
    oiio::Filesystem::IOMemReader memReader(data, size);
    const oiio::ImageSpec configSpec;
    oiio::ImageBuf inBuf(sourceName, 0, 0, nullptr, &configSpec, &memReader);

    if (!inBuf.read(0, 0, true, oiio::TypeDesc::FLOAT))  // force image conversion to float (for grayscale and color space conversion)
    {
        const std::string error = inBuf.geterror();
        ALICEVISION_THROW_ERROR("Failed to read image '" << sourceName << "' from memory: " << (error.empty() ? "unknown OpenImageIO error" : error));
    }
    if (!inBuf.initialized())
    {
        ALICEVISION_THROW_ERROR("Failed to decode image '" << sourceName << "' from memory.");
    }
    if (inBuf.file_format_name() == "raw")
    {
        ALICEVISION_THROW_ERROR("Camera raw images cannot be read from memory. Image: '" << sourceName << "'.");
    }
    if (inBuf.spec().nchannels == 0)
    {
        ALICEVISION_THROW_ERROR("No channel in the input image: '" << sourceName << "'.");
    }
    if (inBuf.spec().nchannels == 2)
    {
        ALICEVISION_THROW_ERROR("Load of 2 channels is not supported. Image: '" << sourceName << "'.");
    }

    image::DCPProfile::Triple neutral = {1.0, 1.0, 1.0};
    const oiio::ParamValueList imgMetadata = inBuf.spec().extra_attribs;
    finalizeReadImage(inBuf, imgMetadata, sourceName, false, neutral, format, nchannels, image, imageReadOptions);
}

template<typename T>
void readImageNoFloat(const std::string& path, oiio::TypeDesc format, Image<T>& image)
{
    oiio::ImageSpec configSpec;

    oiio::ImageBuf inBuf(path, 0, 0, NULL, &configSpec);

    if (!inBuf.read(0, 0, true, format))
    {
        const std::string error = inBuf.geterror();
        throw std::runtime_error("Failed to read image file '" + path + "': " + (error.empty() ? "unknown OpenImageIO error" : error));
    }

    if (!inBuf.initialized())
    {
        throw std::runtime_error("Cannot find/open image file '" + path + "'.");
    }

    // check picture channels number
    if (inBuf.spec().nchannels != 1)
    {
        throw std::runtime_error("Can't load channels of image file '" + path + "'.");
    }

    // copy pixels from oiio to eigen
    image.resize(inBuf.spec().width, inBuf.spec().height, false);
    {
        oiio::ROI exportROI = inBuf.roi();
        exportROI.chbegin = 0;
        exportROI.chend = 1;

        if (!inBuf.get_pixels(exportROI, format, image.data()))
        {
            const std::string error = inBuf.geterror();
            throw std::runtime_error("Failed to export pixels from image file '" + path + "': " + (error.empty() ? "unknown OpenImageIO error" : error));
        }
    }
}

void readImage(const std::string& path, Image<float>& image, const ImageReadOptions& imageReadOptions)
{
    readImage(path, oiio::TypeDesc::FLOAT, 1, image, imageReadOptions);
}

void readImage(const std::string& path, Image<IndexT>& image, const ImageReadOptions& imageReadOptions)
{
    readImage(path, oiio::TypeDesc::UINT32, 1, image, imageReadOptions);
}

void readImage(const std::string& path, Image<unsigned char>& image, const ImageReadOptions& imageReadOptions)
{
    readImage(path, oiio::TypeDesc::UINT8, 1, image, imageReadOptions);
}

void readImageDirect(const std::string& path, Image<unsigned char>& image) { readImageNoFloat(path, oiio::TypeDesc::UINT8, image); }

void readImageDirect(const std::string& path, Image<IndexT>& image) { readImageNoFloat(path, oiio::TypeDesc::UINT32, image); }

void readImage(const std::string& path, Image<RGBAfColor>& image, const ImageReadOptions& imageReadOptions)
{
    readImage(path, oiio::TypeDesc::FLOAT, 4, image, imageReadOptions);
}

void readImage(const std::string& path, Image<RGBAColor>& image, const ImageReadOptions& imageReadOptions)
{
    readImage(path, oiio::TypeDesc::UINT8, 4, image, imageReadOptions);
}

void readImage(const std::string& path, Image<RGBfColor>& image, const ImageReadOptions& imageReadOptions)
{
    readImage(path, oiio::TypeDesc::FLOAT, 3, image, imageReadOptions);
}

void readImage(const std::string& path, Image<RGBColor>& image, const ImageReadOptions& imageReadOptions)
{
    readImage(path, oiio::TypeDesc::UINT8, 3, image, imageReadOptions);
}

void readImageFromMemory(const void* data,
                         std::size_t size,
                         const std::string& formatHint,
                         Image<float>& image,
                         const ImageReadOptions& imageReadOptions)
{
    readImageFromMemory(data, size, formatHint, oiio::TypeDesc::FLOAT, 1, image, imageReadOptions);
}

void readImageFromMemory(const void* data,
                         std::size_t size,
                         const std::string& formatHint,
                         Image<IndexT>& image,
                         const ImageReadOptions& imageReadOptions)
{
    readImageFromMemory(data, size, formatHint, oiio::TypeDesc::UINT32, 1, image, imageReadOptions);
}

void readImageFromMemory(const void* data,
                         std::size_t size,
                         const std::string& formatHint,
                         Image<unsigned char>& image,
                         const ImageReadOptions& imageReadOptions)
{
    readImageFromMemory(data, size, formatHint, oiio::TypeDesc::UINT8, 1, image, imageReadOptions);
}

void readImageFromMemory(const void* data,
                         std::size_t size,
                         const std::string& formatHint,
                         Image<RGBAfColor>& image,
                         const ImageReadOptions& imageReadOptions)
{
    readImageFromMemory(data, size, formatHint, oiio::TypeDesc::FLOAT, 4, image, imageReadOptions);
}

void readImageFromMemory(const void* data,
                         std::size_t size,
                         const std::string& formatHint,
                         Image<RGBAColor>& image,
                         const ImageReadOptions& imageReadOptions)
{
    readImageFromMemory(data, size, formatHint, oiio::TypeDesc::UINT8, 4, image, imageReadOptions);
}

void readImageFromMemory(const void* data,
                         std::size_t size,
                         const std::string& formatHint,
                         Image<RGBfColor>& image,
                         const ImageReadOptions& imageReadOptions)
{
    readImageFromMemory(data, size, formatHint, oiio::TypeDesc::FLOAT, 3, image, imageReadOptions);
}

void readImageFromMemory(const void* data,
                         std::size_t size,
                         const std::string& formatHint,
                         Image<RGBColor>& image,
                         const ImageReadOptions& imageReadOptions)
{
    readImageFromMemory(data, size, formatHint, oiio::TypeDesc::UINT8, 3, image, imageReadOptions);
}

void logOIIOImageCacheInfo()
{
    std::shared_ptr<oiio::ImageCache> cache = oiio::ImageCache::create(true);

    int maxOpenFiles = -1;
    cache->getattribute("max_open_files", maxOpenFiles);

    int totalFiles = -1;
    cache->getattribute("total_files", totalFiles);

    float maxMemoryMB = -1.f;
    cache->getattribute("max_memory_MB", maxMemoryMB);

    int64_t cacheMemoryUsed = -1;
    cache->getattribute("stat:cache_memory_used", oiio::TypeDesc::INT64, &cacheMemoryUsed);

    int64_t bytesRead = -1;
    cache->getattribute("stat:bytes_read", oiio::TypeDesc::INT64, &bytesRead);

    ALICEVISION_LOG_INFO("OIIO image cache info: "
                         << "\n * max open files: " << maxOpenFiles << "\n * total files: " << totalFiles << "\n * max memory (MB): " << maxMemoryMB
                         << "\n * cache memory used: " << cacheMemoryUsed << "\n * bytes read: " << bytesRead);
}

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

namespace {
// Function-local static: safe to use during static initialization
// (getAliceVisionRoot is called to build the global OCIO config in colorspace.cpp).
std::string& aliceVisionRootOverride()
{
    static std::string value;
    return value;
}
}  // namespace

std::string getAliceVisionRoot()
{
    if (!aliceVisionRootOverride().empty())
        return aliceVisionRootOverride();
    const char* value = std::getenv("ALICEVISION_ROOT");
    return value ? value : "";
}

std::string getAliceVisionOCIOConfig()
{
    return getDefaultColorConfigFilePath();
}

void setAliceVisionRootOverride(const std::string& value)
{
    aliceVisionRootOverride() = value;
}

bool listImages(std::vector<std::string> & images, const std::string & path)
{
    images.clear();

    // Retrieve all image extensions supported by oiio
    std::vector<std::string> oiioExtensions = getSupportedExtensions();

    // Lambda to check if a path has a supported image extension
    auto isSupportedImageExtension = [&oiioExtensions](const fs::path& filePath) -> bool 
    {
        std::string currentExtension = filePath.extension().string();
        std::transform(currentExtension.begin(), currentExtension.end(), currentExtension.begin(), ::tolower);

        for (const auto& oiioExtension : oiioExtensions)
        {
            if (oiioExtension == currentExtension)
            {
                return true;
            }
        }
        return false;
    };

    // Check if path is a file
    fs::path paramPath(path);
    if (fs::is_regular_file(paramPath))
    {
        if (isSupportedImageExtension(paramPath))
        {
            images.push_back(path);
            return true;
        }
    }

    // Check if path is a directory
    if (!fs::is_directory(paramPath))
    {
        return false;
    }

    // Recursively find all files with a given extension
    for (const auto& entry : fs::recursive_directory_iterator(path)) 
    {
        if (!entry.is_regular_file())
        {
            continue;
        }

        if (isSupportedImageExtension(entry.path()))
        {
            images.push_back(entry.path().string());
        }
    }

    return true;
}

}  // namespace image
}  // namespace aliceVision
