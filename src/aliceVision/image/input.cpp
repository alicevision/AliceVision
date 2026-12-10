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
#include <memory>
#include <set>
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
    configSpec.attribute("raw:user_flip", 0);  // disable auto rotation of the image buffer but keep exif metadata orientation valid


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
 * @brief Open an image. Its spec, metadata and pixels are then all read from the returned ImageInput.
 * @param[in] name File path, or a name whose extension selects the reader when ioproxy is given.
 * @param[in] configSpec Reader configuration (LibRaw attributes for camera raw images).
 * @param[in] ioproxy Source of the encoded bytes, or nullptr to read the file.
 * @throws std::runtime_error if the image cannot be opened.
 */
std::unique_ptr<oiio::ImageInput> openImage(const std::string& name, const oiio::ImageSpec& configSpec, oiio::Filesystem::IOProxy* ioproxy)
{
    // Readers take their proxy from the "oiio:ioproxy" configuration attribute (as ImageBuf passes it):
    // the ioproxy argument of ImageInput::open alone still makes them open the file by name.
    oiio::ImageSpec config = configSpec;
    if (ioproxy)
        config.attribute("oiio:ioproxy", oiio::TypeDesc::PTR, &ioproxy);
    std::unique_ptr<oiio::ImageInput> in = oiio::ImageInput::open(name, &config, ioproxy);
    if (!in)
    {
        const std::string error = oiio::geterror();
        ALICEVISION_THROW_ERROR("The input image file '" << name << "' cannot be opened or does not exist: "
                                                         << (error.empty() ? "unknown OpenImageIO error" : error));
    }
    return in;
}

/**
 * @brief Whether an image was opened by the OpenImageIO camera raw reader.
 */
bool isRawInput(const oiio::ImageInput& in) { return std::strcmp(in.format_name(), "raw") == 0; }

/**
 * @brief Number of leading channels of an image that a read can use: RGB and alpha.
 * @note Alpha is kept as the color conversion unpremultiplies with it. Further channels
 *       (e.g. EXR layers) are never exported.
 */
int usedChannels(const oiio::ImageSpec& spec)
{
    int chend = std::min(spec.nchannels, 4);
    if (spec.alpha_channel >= chend)
        chend = spec.alpha_channel + 1;
    return chend;
}

/**
 * @brief Spec of the pixels decoded from an opened image: its first chend channels, in readFormat.
 */
oiio::ImageSpec decodedSpec(const oiio::ImageInput& in, oiio::TypeDesc readFormat, int chend)
{
    oiio::ImageSpec spec = in.spec();
    spec.nchannels = chend;
    spec.channelnames.resize(chend);
    if (spec.alpha_channel >= chend)
        spec.alpha_channel = -1;
    if (spec.z_channel >= chend)
        spec.z_channel = -1;
    spec.set_format(readFormat);
    return spec;
}

/**
 * @brief Read the first chend channels of an opened image into a contiguous buffer, then close it.
 * @throws std::runtime_error if the image cannot be read.
 */
void decodePixels(oiio::ImageInput& in, const std::string& name, oiio::TypeDesc readFormat, int chend, void* pixels)
{
    if (!in.read_image(0, 0, 0, chend, readFormat, pixels))
    {
        const std::string error = in.geterror();
        ALICEVISION_THROW_ERROR("Failed to read image '" << name << "': " << (error.empty() ? "unknown OpenImageIO error" : error));
    }
    in.close();
}

/**
 * @brief Read the pixels of an opened image, then close it.
 * @param[in,out] in Opened image.
 * @param[in] name Image name, used in messages.
 * @param[in] readFormat Pixel type to convert to while reading.
 * @param[in] chend Number of leading channels to read.
 * @param[out] inBuf Receives the pixels. Its spec holds the metadata of the image.
 * @throws std::runtime_error if the image cannot be read.
 */
void readPixels(oiio::ImageInput& in, const std::string& name, oiio::TypeDesc readFormat, int chend, oiio::ImageBuf& inBuf)
{
    oiio::ImageBuf buffer(decodedSpec(in, readFormat, chend), oiio::InitializePixels::No);
    decodePixels(in, name, readFormat, chend, buffer.localpixels());
    inBuf.swap(buffer);
}

/**
 * @brief Size of the output image for a source of the given size, from the output size of the read options.
 * @see ImageReadOptions::outputWidth, ImageReadOptions::scale
 */
std::pair<int, int> outputSize(int width, int height, const ImageReadOptions& imageReadOptions)
{
    const int requestedWidth = imageReadOptions.outputWidth;
    const int requestedHeight = imageReadOptions.outputHeight;
    if (width <= 0 || height <= 0)
    {
        return {width, height};
    }

    if (requestedWidth <= 0 && requestedHeight <= 0)
    {
        const double scale = imageReadOptions.scale;
        if (scale <= 0.0 || scale == 1.0)
        {
            return {width, height};
        }

        const int scaledWidth = std::max(1, static_cast<int>(std::lround(width * scale)));
        const int scaledHeight = std::max(1, static_cast<int>(std::lround(height * scale)));
        return {scaledWidth, scaledHeight};
    }

    if (requestedWidth > 0 && requestedHeight > 0)
    {
        return {requestedWidth, requestedHeight};
    }

    if (requestedWidth > 0)
    {
        const int scaledHeight = std::max(1, static_cast<int>(std::lround(static_cast<double>(height) * requestedWidth / width)));
        return {requestedWidth, scaledHeight};
    }

    const int scaledWidth = std::max(1, static_cast<int>(std::lround(static_cast<double>(width) * requestedHeight / height)));
    return {scaledWidth, requestedHeight};
}

/**
 * @brief Spec of an image buffer with a new size: same channels, pixel type and metadata, origin at 0.
 */
oiio::ImageSpec resizedSpec(const oiio::ImageSpec& spec, int width, int height)
{
    oiio::ImageSpec resized = spec;
    resized.x = resized.y = resized.z = 0;
    resized.full_x = resized.full_y = resized.full_z = 0;
    resized.width = resized.full_width = width;
    resized.height = resized.full_height = height;
    resized.tile_width = resized.tile_height = resized.tile_depth = 0;
    return resized;
}

/**
 * @brief Resize the pixels of src into dst, whose spec has the output size.
 * @note Large reductions first average k x k pixel blocks (about one operation per source pixel),
 *       then filter the remaining factor (2 to 4), instead of filtering the whole source with a
 *       filter footprint growing with the reduction.
 * @param[out] dst Resized pixels, allocated with the output size.
 * @param[in,out] src Source pixels. Its full (display) window is set to its data window.
 * @param[in] name Image name, used in messages.
 * @throws std::runtime_error if the image cannot be resized.
 */
void resizePixels(oiio::ImageBuf& dst, oiio::ImageBuf& src, const std::string& name)
{
    // resize maps the full windows of src and dst: only the decoded pixels are resized.
    src.set_full(src.xbegin(), src.xend(), src.ybegin(), src.yend(), src.zbegin(), src.zend());

    const auto check = [&name](bool success, const oiio::ImageBuf& buf) {
        if (!success)
        {
            const std::string error = buf.geterror();
            ALICEVISION_THROW_ERROR("Failed to resize image '" << name << "': " << (error.empty() ? "unknown OpenImageIO error" : error));
        }
    };

    const double ratio = std::min(static_cast<double>(src.spec().width) / dst.spec().width,
                                  static_cast<double>(src.spec().height) / dst.spec().height);
    const int k = static_cast<int>(ratio / 2.0);
    if (k < 2)
    {
        check(oiio::ImageBufAlgo::resize(dst, src), dst);
        return;
    }

    // Box filter one pixel wide in the reduced image: average of k x k source pixels.
    oiio::ImageBuf reduced(resizedSpec(src.spec(), src.spec().width / k, src.spec().height / k), oiio::InitializePixels::No);
    check(oiio::ImageBufAlgo::resize(reduced, src, {{"filtername", "box"}, {"filterwidth", 1.0f}}), reduced);
    check(oiio::ImageBufAlgo::resize(dst, reduced), dst);
}

/**
 * @brief Resize an image buffer in place to the output size of the read options. Does nothing without one.
 */
void resizeToOutputSize(oiio::ImageBuf& buf, const std::string& name, const ImageReadOptions& imageReadOptions)
{
    const auto [width, height] = outputSize(buf.spec().width, buf.spec().height, imageReadOptions);
    if (width == buf.spec().width && height == buf.spec().height)
        return;

    oiio::ImageBuf resized(resizedSpec(buf.spec(), width, height), oiio::InitializePixels::No);
    resizePixels(resized, buf, name);
    buf.swap(resized);
}

/**
 * @brief Whether pixels in a color space must be converted to reach the working color space.
 */
bool needsColorConversion(const std::string& fromColorSpaceName, const ImageReadOptions& imageReadOptions)
{
    return (imageReadOptions.workingColorSpace != EImageColorSpace::NO_CONVERSION) &&
           (imageReadOptions.workingColorSpace != EImageColorSpace_stringToEnum(fromColorSpaceName));
}

/**
 * @brief Convert pixels to the working color space.
 * @param[out] dst Converted pixels. May be src (in place), or an initialized float buffer of the same size.
 * @param[in] src Source pixels.
 */
void convertColors(oiio::ImageBuf& dst, const oiio::ImageBuf& src, const std::string& fromColorSpaceName, const ImageReadOptions& imageReadOptions)
{
    if (EImageColorSpace_isSupportedOIIOEnum(imageReadOptions.workingColorSpace) &&
        EImageColorSpace_isSupportedOIIOEnum(EImageColorSpace_stringToEnum(fromColorSpaceName)))
    {
        // Shared config: building a ColorConfig parses the OCIO file and drops its processor cache.
        const oiio::ColorConfig& colorConfig = getGlobalColorConfigOCIO();
        oiio::ImageBufAlgo::colorconvert(
          dst, src, fromColorSpaceName, EImageColorSpace_enumToOIIOString(imageReadOptions.workingColorSpace), true, "", "", &colorConfig);
    }
    else
    {
        oiio::ImageBufAlgo::colorconvert(dst, src, fromColorSpaceName, EImageColorSpace_enumToOIIOString(imageReadOptions.workingColorSpace));
    }
}

/**
 * @brief Read an opened image straight into a float output image when it only needs a color conversion.
 * @note Applies when the output has the decoded channels and there is no raw, DCP or gamma processing.
 *       Saves exporting a copy of the image. Half images are decoded in half and converted to float by
 *       the (multithreaded) color conversion or copy, instead of by the (single-threaded) reader.
 * @return false, without reading, when the image needs the general read path.
 */
bool readIntoFloatOutput(oiio::ImageInput& in,
                         const std::string& name,
                         bool isRawImage,
                         const std::string& fromColorSpaceName,
                         oiio::TypeDesc format,
                         int nchannels,
                         const PixelAllocator& allocatePixels,
                         const ImageReadOptions& imageReadOptions)
{
    const oiio::ImageSpec& spec = in.spec();
    const int chend = usedChannels(spec);
    if (format != oiio::TypeDesc::FLOAT || isRawImage || chend != nchannels)
        return false;
    if (!imageReadOptions.colorProfileFileName.empty() && imageReadOptions.rawColorInterpretation == ERawColorInterpretation::DcpLinearProcessing)
        return false;  // DCP from the read options
    if (fromColorSpaceName.substr(0, 5) == "Gamma" || fromColorSpaceName == "no_conversion")
        return false;  // gamma removal or DCP from the metadata

    const bool sourceIsHalf = (spec.format == oiio::TypeDesc::HALF) &&
                              std::all_of(spec.channelformats.begin(), spec.channelformats.end(), [](const oiio::TypeDesc& t) {
                                  return t == oiio::TypeDesc::HALF;
                              });
    const bool convert = needsColorConversion(fromColorSpaceName, imageReadOptions);

    const auto [outWidth, outHeight] = outputSize(spec.width, spec.height, imageReadOptions);
    const bool needsResize = (outWidth != spec.width || outHeight != spec.height);

    const oiio::ImageSpec decoded = decodedSpec(in, oiio::TypeDesc::FLOAT, chend);
    const oiio::ImageSpec outSpec = needsResize ? resizedSpec(decoded, outWidth, outHeight) : decoded;
    oiio::ImageBuf outBuf(outSpec, allocatePixels(outSpec.width, outSpec.height));

    if (needsResize)
    {
        // Resize first: the color conversion then runs on the output pixels only.
        oiio::ImageBuf sourceBuf;
        readPixels(in, name, sourceIsHalf ? oiio::TypeDesc::HALF : oiio::TypeDesc::FLOAT, chend, sourceBuf);
        resizePixels(outBuf, sourceBuf, name);
        if (convert)
            convertColors(outBuf, outBuf, fromColorSpaceName, imageReadOptions);
        return true;
    }

    if (!sourceIsHalf)
    {
        decodePixels(in, name, oiio::TypeDesc::FLOAT, chend, outBuf.localpixels());
        if (convert)
            convertColors(outBuf, outBuf, fromColorSpaceName, imageReadOptions);
        return true;
    }

    oiio::ImageBuf halfBuf;
    readPixels(in, name, oiio::TypeDesc::HALF, chend, halfBuf);
    if (convert)
    {
        convertColors(outBuf, halfBuf, fromColorSpaceName, imageReadOptions);
    }
    else if (!oiio::ImageBufAlgo::copy(outBuf, halfBuf))
    {
        const std::string error = outBuf.geterror();
        ALICEVISION_THROW_ERROR("Failed to convert image '" << name << "' to float: " << (error.empty() ? "unknown OpenImageIO error" : error));
    }
    return true;
}

/**
 * @brief Color space in which the pixels of an image are encoded, as readImage interprets them.
 * @param[in] spec Image specification holding the metadata.
 * @param[in] path Source name, used in messages and to guess the default color space from its extension.
 * @param[in] isRawImage True when the source is a camera raw image.
 * @param[in] imageReadOptions Read options.
 * @throws std::runtime_error if no working color space is requested.
 */
std::string sourceColorSpace(const oiio::ImageSpec& spec, const std::string& path, bool isRawImage, const ImageReadOptions& imageReadOptions)
{
    if (imageReadOptions.workingColorSpace == EImageColorSpace::AUTO)
        ALICEVISION_THROW_ERROR("You must specify a requested color space for image file '" + path + "'.");

    std::string fromColorSpaceName;
    if (isRawImage)
    {
        fromColorSpaceName = (imageReadOptions.rawColorInterpretation == ERawColorInterpretation::DcpLinearProcessing) ? "aces2065-1" : "linear";
    }
    else if (imageReadOptions.inputColorSpace != EImageColorSpace::AUTO)
    {
        fromColorSpaceName = EImageColorSpace_enumToString(imageReadOptions.inputColorSpace);
    }
    else
    {
        // Default image color space is sRGB, linear for EXR.
        const std::string ext = boost::to_lower_copy(fs::path(path).extension().string());
        fromColorSpaceName = getImageColorSpace(spec, ext == ".exr" ? "linear" : "sRGB", path);
    }

    ALICEVISION_LOG_TRACE("Read image " << path << " (encoded in " << fromColorSpaceName << " colorspace).");
    return fromColorSpaceName;
}

/**
 * @brief Pixel type to read an image in: float, unless the output format can be read directly.
 * @note An 8-bit image is read in 8 bits for an 8-bit output when nothing needs float values:
 *       no DCP processing, no gamma removal and no color conversion. Grayscale and channel
 *       changes give the same bytes in 8 bits.
 */
oiio::TypeDesc readFormat(const oiio::ImageSpec& spec,
                          oiio::TypeDesc format,
                          bool isRawImage,
                          const std::string& fromColorSpaceName,
                          const ImageReadOptions& imageReadOptions)
{
    const bool sourceIs8Bits = (spec.format == oiio::TypeDesc::UINT8) &&
                               std::all_of(spec.channelformats.begin(), spec.channelformats.end(), [](const oiio::TypeDesc& t) {
                                   return t == oiio::TypeDesc::UINT8;
                               });
    if (format != oiio::TypeDesc::UINT8 || !sourceIs8Bits || isRawImage)
        return oiio::TypeDesc::FLOAT;
    if (!imageReadOptions.colorProfileFileName.empty() && imageReadOptions.rawColorInterpretation == ERawColorInterpretation::DcpLinearProcessing)
        return oiio::TypeDesc::FLOAT;  // DCP from the read options
    if (fromColorSpaceName.substr(0, 5) == "Gamma")
        return oiio::TypeDesc::FLOAT;  // gamma removal
    if (imageReadOptions.workingColorSpace == EImageColorSpace::NO_CONVERSION)
        return format;
    if (fromColorSpaceName == "no_conversion")
        return oiio::TypeDesc::FLOAT;  // DCP from the metadata
    return (imageReadOptions.workingColorSpace == EImageColorSpace_stringToEnum(fromColorSpaceName)) ? format : oiio::TypeDesc::FLOAT;
}

/**
 * @brief Whether OpenImageIO reads files with this extension as camera raw images.
 * @note Only the extension is checked, so that LibRaw can be configured before the file is opened.
 */
bool hasRawExtension(const std::string& path)
{
    static const std::set<std::string> rawExtensions = [] {
        std::set<std::string> extensions;
        const auto extensionMap = oiio::get_extension_map();
        const auto it = extensionMap.find("raw");
        if (it != extensionMap.end())
        {
            for (const auto& extension : it->second)
                extensions.insert(boost::to_lower_copy(extension));
        }
        return extensions;
    }();

    std::string extension = fs::path(path).extension().string();
    if (!extension.empty())
        extension.erase(0, 1);  // leading dot
    return rawExtensions.count(boost::to_lower_copy(extension)) > 0;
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
 * @param[in,out] inBuf Decoded image: in float, or in the output format when readFormat allows it.
 * @param[in] imgMetadata Metadata of the source image.
 * @param[in] path Source name, used in messages.
 * @param[in] sourceColorSpaceName Color space of the decoded pixels, from sourceColorSpace.
 * @param[in,out] neutral Camera neutral, updated when a DCP profile is applied from the metadata.
 * @param[in] format Pixel type of the output image.
 * @param[in] nchannels Number of channels of the output image.
 * @param[in] allocatePixels Allocates the output image.
 * @param[in] imageReadOptions Read options.
 */
void finalizeReadImage(oiio::ImageBuf& inBuf,
                       const oiio::ParamValueList& imgMetadata,
                       const std::string& path,
                       const std::string& sourceColorSpaceName,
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
    std::string fromColorSpaceName = sourceColorSpaceName;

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

    if (needsColorConversion(fromColorSpaceName, imageReadOptions))
    {
        // In place: avoids allocating and copying a second full float image.
        convertColors(inBuf, inBuf, fromColorSpaceName, imageReadOptions);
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
        inBuf.swap(grayscaleBuf);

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


    configSpec.attribute("raw:user_flip", 0);  // disable auto rotation of the image buffer but keep exif metadata orientation valid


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
    image::DCPProfile::Triple neutral = {1.0, 1.0, 1.0};

    // With an output size, or a scale <= 0.5, camera raw images are first decoded at half size: LibRaw then
    // skips the demosaicing and produces 4x fewer pixels. With an output size, they are reopened at full size
    // if that is too small.
    const bool useScale = (imageReadOptions.outputWidth <= 0 && imageReadOptions.outputHeight <= 0);
    const bool rawHalfSize = useScale ? (imageReadOptions.scale > 0.0 && imageReadOptions.scale <= 0.5) : true;

    // LibRaw is configured when the file is opened, so raw images are first recognized from their extension.
    if (hasRawExtension(path))
    {
        configureRawRead(path, imageReadOptions, configSpec, neutral);
        configSpec.attribute("raw:half_size", rawHalfSize ? 1 : 0);
    }

    std::unique_ptr<oiio::ImageInput> in = openImage(path, configSpec, nullptr);
    if (isRawInput(*in) && !hasRawExtension(path))
    {
        // Camera raw image without a raw extension: open it again with the LibRaw configuration.
        in.reset();
        configureRawRead(path, imageReadOptions, configSpec, neutral);
        configSpec.attribute("raw:half_size", rawHalfSize ? 1 : 0);
        in = openImage(path, configSpec, nullptr);
    }
    const bool isRawImage = isRawInput(*in);

    // Options used to resize the decoded image: a scale applies to the full size image.
    ImageReadOptions resizeOptions = imageReadOptions;
    if (isRawImage && rawHalfSize && useScale)
        resizeOptions.scale *= 2.0;
    else if (isRawImage && rawHalfSize)
    {
        const auto [outWidth, outHeight] = outputSize(in->spec().width, in->spec().height, imageReadOptions);
        if (outWidth > in->spec().width || outHeight > in->spec().height)
        {
            // The half size image is smaller than the output: decode at full size.
            in.reset();
            configSpec.attribute("raw:half_size", 0);
            in = openImage(path, configSpec, nullptr);
        }
    }
    const std::string fromColorSpaceName = sourceColorSpace(in->spec(), path, isRawImage, imageReadOptions);

    if (readIntoFloatOutput(*in, path, isRawImage, fromColorSpaceName, format, nchannels, allocatePixels, resizeOptions))
        return;

    oiio::ImageBuf inBuf;
    readPixels(*in, path, readFormat(in->spec(), format, isRawImage, fromColorSpaceName, imageReadOptions), usedChannels(in->spec()), inBuf);
    checkSourceChannels(inBuf, path);
    resizeToOutputSize(inBuf, path, resizeOptions);

    // Copy: inBuf is replaced below (mirroring) and its metadata changed by the color conversion.
    const oiio::ParamValueList imgMetadata = inBuf.spec().extra_attribs;
    if (isRawImage)
    {
        // Check orientation metadata. If image is mirrored, mirror it back and update orientation metadata
        int orientation = imgMetadata.get_int("orientation", -1);

        if (orientation == 2 || orientation == 4 || orientation == 5 || orientation == 7)
        {
            // horizontal mirroring
            inBuf = oiio::ImageBufAlgo::flop(inBuf);

            orientation += (orientation == 2 || orientation == 4) ? -1 : 1;
        }
    }

    finalizeReadImage(inBuf, imgMetadata, path, fromColorSpaceName, neutral, format, nchannels, allocatePixels, imageReadOptions);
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

    // The reader only accesses the encoded data before readPixels returns.
    oiio::Filesystem::IOMemReader memReader(data, size);
    std::unique_ptr<oiio::ImageInput> in = openImage(sourceName, oiio::ImageSpec(), &memReader);
    if (isRawInput(*in))
    {
        ALICEVISION_THROW_ERROR("Camera raw images cannot be read from memory. Image: '" << sourceName << "'.");
    }
    const std::string fromColorSpaceName = sourceColorSpace(in->spec(), sourceName, false, imageReadOptions);

    if (readIntoFloatOutput(*in, sourceName, false, fromColorSpaceName, format, nchannels, allocatePixels, imageReadOptions))
        return;

    oiio::ImageBuf inBuf;
    readPixels(*in, sourceName, readFormat(in->spec(), format, false, fromColorSpaceName, imageReadOptions), usedChannels(in->spec()), inBuf);
    checkSourceChannels(inBuf, sourceName);
    resizeToOutputSize(inBuf, sourceName, imageReadOptions);

    image::DCPProfile::Triple neutral = {1.0, 1.0, 1.0};
    const oiio::ParamValueList imgMetadata = inBuf.spec().extra_attribs;
    finalizeReadImage(inBuf, imgMetadata, sourceName, fromColorSpaceName, neutral, format, nchannels, allocatePixels, imageReadOptions);
}

/**
 * @brief Read a single-channel image in the given format, without any conversion.
 */
void readImageNoFloat(const std::string& path, oiio::TypeDesc format, const PixelAllocator& allocatePixels)
{
    std::unique_ptr<oiio::ImageInput> in = openImage(path, oiio::ImageSpec(), nullptr);
    oiio::ImageBuf inBuf;
    readPixels(*in, path, format, in->spec().nchannels, inBuf);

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
