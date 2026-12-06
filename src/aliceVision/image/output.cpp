// This file is part of the AliceVision project.
// Copyright (c) 2016 AliceVision contributors.
// Copyright (c) 2012 openMVG contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/image/output.hpp>
#include <aliceVision/image/input.hpp>

#include <aliceVision/image/Image.hpp>
#include <aliceVision/image/colorspace.hpp>
#include <aliceVision/half.hpp>
#include <aliceVision/system/Logger.hpp>
#include <aliceVision/utils/filesIO.hpp>

#include <OpenImageIO/imageio.h>
#include <OpenImageIO/imagebuf.h>
#include <OpenImageIO/imagebufalgo.h>
#include <OpenImageIO/color.h>

#include <boost/algorithm/string.hpp>

#include <algorithm>
#include <filesystem>
#include <stdexcept>
#include <iostream>

namespace aliceVision {
namespace image {

namespace fs = std::filesystem;

std::string EImageFileType_informations()
{
    return "Image file type :\n"
           "* jpg \n"
           "* png \n"
           "* tif \n"
           "* exr (half)";
}

EImageFileType EImageFileType_stringToEnum(const std::string& imageFileType)
{
    const std::string type = boost::to_lower_copy(imageFileType);

    if (type == "jpg" || type == "jpeg")
        return EImageFileType::JPEG;
    if (type == "png")
        return EImageFileType::PNG;
    if (type == "tif" || type == "tiff")
        return EImageFileType::TIFF;
    if (type == "exr")
        return EImageFileType::EXR;

    throw std::out_of_range("Invalid image file type: " + imageFileType);
}

std::string EImageFileType_enumToString(const EImageFileType imageFileType)
{
    switch (imageFileType)
    {
        case EImageFileType::JPEG:
            return "jpg";
        case EImageFileType::PNG:
            return "png";
        case EImageFileType::TIFF:
            return "tif";
        case EImageFileType::EXR:
            return "exr";
        case EImageFileType::NONE:
            return "none";
    }
    throw std::out_of_range("Invalid EImageType enum");
}

std::ostream& operator<<(std::ostream& os, EImageFileType imageFileType) { return os << EImageFileType_enumToString(imageFileType); }

std::istream& operator>>(std::istream& in, EImageFileType& imageFileType)
{
    std::string token(std::istreambuf_iterator<char>(in), {});
    imageFileType = EImageFileType_stringToEnum(token);
    return in;
}

std::string EStorageDataType_informations()
{
    return EStorageDataType_enumToString(EStorageDataType::Float) + ", " + EStorageDataType_enumToString(EStorageDataType::Half) + ", " +
           EStorageDataType_enumToString(EStorageDataType::HalfFinite) + ", " + EStorageDataType_enumToString(EStorageDataType::Auto) + ", " +
           EStorageDataType_enumToString(EStorageDataType::Undefined);
}

EStorageDataType EStorageDataType_stringToEnum(const std::string& dataType)
{
    std::string type = dataType;
    std::transform(type.begin(), type.end(), type.begin(), ::tolower);  // tolower

    if (type == "float")
        return EStorageDataType::Float;
    if (type == "half")
        return EStorageDataType::Half;
    if (type == "halffinite")
        return EStorageDataType::HalfFinite;
    if (type == "auto")
        return EStorageDataType::Auto;
    if (type == "undefined")
        return EStorageDataType::Undefined;

    throw std::out_of_range("Invalid EStorageDataType: " + dataType);
}

std::string EStorageDataType_enumToString(const EStorageDataType dataType)
{
    switch (dataType)
    {
        case EStorageDataType::Float:
            return "float";
        case EStorageDataType::Half:
            return "half";
        case EStorageDataType::HalfFinite:
            return "halfFinite";
        case EStorageDataType::Auto:
            return "auto";
        case EStorageDataType::Undefined:
            return "undefined";
    }
    throw std::out_of_range("Invalid EStorageDataType enum");
}

std::ostream& operator<<(std::ostream& os, EStorageDataType dataType) { return os << EStorageDataType_enumToString(dataType); }

std::istream& operator>>(std::istream& in, EStorageDataType& dataType)
{
    std::string token(std::istreambuf_iterator<char>(in), {});
    dataType = EStorageDataType_stringToEnum(token);
    return in;
}

std::string EImageExrCompression_informations()
{
    return EImageExrCompression_enumToString(EImageExrCompression::None) + ", " + EImageExrCompression_enumToString(EImageExrCompression::Auto) +
           ", " + EImageExrCompression_enumToString(EImageExrCompression::RLE) + ", " + EImageExrCompression_enumToString(EImageExrCompression::ZIP) +
           ", " + EImageExrCompression_enumToString(EImageExrCompression::ZIPS) + ", " +
           EImageExrCompression_enumToString(EImageExrCompression::PIZ) + ", " + EImageExrCompression_enumToString(EImageExrCompression::PXR24) +
           ", " + EImageExrCompression_enumToString(EImageExrCompression::B44) + ", " +
           EImageExrCompression_enumToString(EImageExrCompression::B44A) + ", " + EImageExrCompression_enumToString(EImageExrCompression::DWAA) +
           ", " + EImageExrCompression_enumToString(EImageExrCompression::DWAB);
}

EImageExrCompression EImageExrCompression_stringToEnum(const std::string& exrCompression)
{
    std::string type = exrCompression;
    std::transform(type.begin(), type.end(), type.begin(), ::tolower);  // tolower

    if (type == "none")
        return EImageExrCompression::None;
    if (type == "auto")
        return EImageExrCompression::Auto;
    if (type == "rle")
        return EImageExrCompression::RLE;
    if (type == "zip")
        return EImageExrCompression::ZIP;
    if (type == "zips")
        return EImageExrCompression::ZIPS;
    if (type == "piz")
        return EImageExrCompression::PIZ;
    if (type == "pxr24")
        return EImageExrCompression::PXR24;
    if (type == "b44")
        return EImageExrCompression::B44;
    if (type == "b44a")
        return EImageExrCompression::B44A;
    if (type == "dwaa")
        return EImageExrCompression::DWAA;
    if (type == "dwab")
        return EImageExrCompression::DWAB;

    throw std::out_of_range("Invalid EImageExrCompression: " + exrCompression);
}

std::string EImageExrCompression_enumToString(const EImageExrCompression exrCompression)
{
    switch (exrCompression)
    {
        case EImageExrCompression::None:
            return "none";
        case EImageExrCompression::Auto:
            return "auto";
        case EImageExrCompression::RLE:
            return "rle";
        case EImageExrCompression::ZIP:
            return "zip";
        case EImageExrCompression::ZIPS:
            return "zips";
        case EImageExrCompression::PIZ:
            return "piz";
        case EImageExrCompression::PXR24:
            return "pxr24";
        case EImageExrCompression::B44:
            return "b44";
        case EImageExrCompression::B44A:
            return "b44a";
        case EImageExrCompression::DWAA:
            return "dwaa";
        case EImageExrCompression::DWAB:
            return "dwab";
    }
    throw std::out_of_range("Invalid EImageExrCompression enum");
}

std::ostream& operator<<(std::ostream& os, EImageExrCompression exrCompression) { return os << EImageExrCompression_enumToString(exrCompression); }

std::istream& operator>>(std::istream& in, EImageExrCompression& exrCompression)
{
    std::string token(std::istreambuf_iterator<char>(in), {});
    exrCompression = EImageExrCompression_stringToEnum(token);
    return in;
}

std::string EImageQuality_informations()
{
    return "Image quality :\n"
           "* optimized \n"
           "* lossless ";
}

EImageQuality EImageQuality_stringToEnum(const std::string& imageQuality)
{
    std::string type = imageQuality;
    std::transform(type.begin(), type.end(), type.begin(), ::tolower);  // tolower

    if (type == "optimized")
        return EImageQuality::OPTIMIZED;
    if (type == "lossless")
        return EImageQuality::LOSSLESS;

    throw std::out_of_range("Invalid image quality : " + imageQuality);
}

std::string EImageQuality_enumToString(const EImageQuality imageQuality)
{
    switch (imageQuality)
    {
        case EImageQuality::OPTIMIZED:
            return "optimized";
        case EImageQuality::LOSSLESS:
            return "lossless";
    }
    throw std::out_of_range("Invalid EImageQuality enum");
}

std::ostream& operator<<(std::ostream& os, EImageQuality imageQuality) { return os << EImageQuality_enumToString(imageQuality); }

std::istream& operator>>(std::istream& in, EImageQuality& imageQuality)
{
    std::string token(std::istreambuf_iterator<char>(in), {});
    imageQuality = EImageQuality_stringToEnum(token);
    return in;
}

bool isSupportedUndistortFormat(const std::string& ext)
{
    static const std::array<std::string, 6> supportedExtensions = {".jpg", ".jpeg", ".png", ".tif", ".tiff", ".exr"};
    const auto start = supportedExtensions.begin();
    const auto end = supportedExtensions.end();
    return (std::find(start, end, boost::to_lower_copy(ext)) != end);
}

// Warning: type conversion problems from string to param value, we may lose some metadata with string maps
oiio::ParamValueList getMetadataFromMap(const std::map<std::string, std::string>& metadataMap)
{
    oiio::ParamValueList metadata;
    for (const auto& metadataPair : metadataMap)
    {   
        if (metadataPair.first == "version")
        {
            //OpenEXR may crash if version is not stored as an int.
            int version = 0;
            try 
            {
                version = std::stoi(metadataPair.second);
                metadata.push_back(oiio::ParamValue(metadataPair.first, version));
                continue;
            }
            catch (...)
            {
                //If not an int, then business as usual
            }
        }

        metadata.push_back(oiio::ParamValue(metadataPair.first, metadataPair.second));
    }

    return metadata;
}

template<typename T>
void getBufferFromImage(Image<T>& image, oiio::TypeDesc format, int nchannels, oiio::ImageBuf& buffer)
{
    const oiio::ImageSpec imageSpec(image.width(), image.height(), nchannels, format);
    oiio::ImageBuf imageBuf(imageSpec, image.data());
    buffer.swap(imageBuf);
}

void getBufferFromImage(Image<float>& image, oiio::ImageBuf& buffer) { getBufferFromImage(image, oiio::TypeDesc::FLOAT, 1, buffer); }

void getBufferFromImage(Image<unsigned char>& image, oiio::ImageBuf& buffer) { getBufferFromImage(image, oiio::TypeDesc::UINT8, 1, buffer); }

void getBufferFromImage(Image<RGBAfColor>& image, oiio::ImageBuf& buffer) { getBufferFromImage(image, oiio::TypeDesc::FLOAT, 4, buffer); }

void getBufferFromImage(Image<RGBAColor>& image, oiio::ImageBuf& buffer) { getBufferFromImage(image, oiio::TypeDesc::UINT8, 4, buffer); }

void getBufferFromImage(Image<RGBfColor>& image, oiio::ImageBuf& buffer) { getBufferFromImage(image, oiio::TypeDesc::FLOAT, 3, buffer); }

void getBufferFromImage(Image<RGBColor>& image, oiio::ImageBuf& buffer) { getBufferFromImage(image, oiio::TypeDesc::UINT8, 3, buffer); }

bool containsHalfFloatOverflow(const oiio::ImageBuf& image)
{
    auto stats = oiio::ImageBufAlgo::computePixelStats(image);

    for (auto maxValue : stats.max)
    {
        if (maxValue > HALF_MAX)
            return true;
    }
    for (auto minValue : stats.min)
    {
        if (minValue < -HALF_MAX)
            return true;
    }
    return false;
}

template<typename T>
void writeImage(const std::string& path,
                oiio::TypeDesc typeDesc,
                int nchannels,
                const Image<T>& image,
                const ImageWriteOptions& options,
                const oiio::ParamValueList& metadata = oiio::ParamValueList(),
                const oiio::ROI& displayRoi = oiio::ROI(),
                const oiio::ROI& pixelRoi = oiio::ROI())
{
    const fs::path bPath = fs::path(path);
    const std::string extension = boost::to_lower_copy(bPath.extension().string());
    const std::string tmpPath = (bPath.parent_path() / bPath.stem()).string() + "." + utils::generateUniqueFilename() + extension;
    const bool isEXR = (extension == ".exr");
    // const bool isTIF = (extension == ".tif");
    const bool isJPG = (extension == ".jpg");
    const bool isPNG = (extension == ".png");

    auto toColorSpace = options.getToColorSpace();
    auto fromColorSpace = options.getFromColorSpace();

    if (toColorSpace == EImageColorSpace::AUTO)
    {
        if (isJPG || isPNG)
            toColorSpace = EImageColorSpace::SRGB;
        else
            toColorSpace = EImageColorSpace::LINEAR;
    }

    ALICEVISION_LOG_DEBUG("[IO] Write Image: " << path << "\n"
                                               << "\t- width: " << image.width() << "\n"
                                               << "\t- height: " << image.height() << "\n"
                                               << "\t- channels: " << nchannels << "\n"
                                               << "\t- color space: " << EImageColorSpace_enumToOIIOString(toColorSpace));

    oiio::ImageSpec imageSpec(image.width(), image.height(), nchannels, typeDesc);
    imageSpec.extra_attribs = metadata;  // add custom metadata

    auto itversion = metadata.find("version");
    if (isEXR && itversion != metadata.end())
    {
        // The "version" metadata of exr images must be an integer, otherwise the exr image could be misinterpreted.
        if (itversion->type() != oiio::TypeDesc::INT)
        {
            imageSpec.attribute("version", itversion->get_int());
        }
    }

    imageSpec.attribute("jpeg:subsampling", "4:4:4");  // if possible, always subsampling 4:4:4 for jpeg

    std::string compressionMethod = "none";
    if (isEXR)
    {
        const std::string methodName = EImageExrCompression_enumToString(options.getExrCompressionMethod());
        const int compressionLevel = options.getExrCompressionLevel();
        std::string suffix = "";
        switch (options.getExrCompressionMethod())
        {
            case EImageExrCompression::Auto:
                compressionMethod = "zips";
                break;
            case EImageExrCompression::DWAA:
            case EImageExrCompression::DWAB:
                if (compressionLevel > 0)
                    suffix = ":" + std::to_string(compressionLevel);
                compressionMethod = methodName + suffix;
                break;
            case EImageExrCompression::ZIP:
            case EImageExrCompression::ZIPS:
                if (compressionLevel > 0)
                    suffix = ":" + std::to_string(std::min(compressionLevel, 9));
                compressionMethod = methodName + suffix;
                break;
            default:
                compressionMethod = methodName;
                break;
        }
    }
    else if (isJPG)
    {
        if (options.getJpegCompress())
        {
            compressionMethod = "jpeg:" + std::to_string(std::clamp(options.getJpegQuality(), 0, 100));
        }
    }

    imageSpec.attribute("compression", compressionMethod);

    if (displayRoi.defined() && isEXR)
    {
        imageSpec.set_roi_full(displayRoi);
    }

    if (pixelRoi.defined() && isEXR)
    {
        imageSpec.set_roi(pixelRoi);
    }

    imageSpec.attribute("AliceVision:ColorSpace",
                        (toColorSpace == EImageColorSpace::NO_CONVERSION) ? EImageColorSpace_enumToString(fromColorSpace)
                                                                          : EImageColorSpace_enumToString(toColorSpace));

    const oiio::ImageBuf imgBuf = oiio::ImageBuf(imageSpec, const_cast<T*>(image.data()));  // original image buffer
    const oiio::ImageBuf* outBuf = &imgBuf;                                                 // buffer to write

    oiio::ImageBuf colorspaceBuf = oiio::ImageBuf(imageSpec, const_cast<T*>(image.data()));  // buffer for image colorspace modification
    if ((fromColorSpace == toColorSpace) || (toColorSpace == EImageColorSpace::NO_CONVERSION))
    {
        // Do nothing. Note that calling imageAlgo::colorconvert() will copy the source buffer
        // even if no conversion is needed.
    }
    else if (EImageColorSpace_isSupportedOIIOEnum(fromColorSpace) && EImageColorSpace_isSupportedOIIOEnum(toColorSpace))
    {
        const auto colorConfigPath = getAliceVisionOCIOConfig();
        oiio::ColorConfig colorConfig(colorConfigPath);
        oiio::ImageBufAlgo::colorconvert(colorspaceBuf,
                                         *outBuf,
                                         EImageColorSpace_enumToOIIOString(fromColorSpace),
                                         EImageColorSpace_enumToOIIOString(toColorSpace),
                                         true,
                                         "",
                                         "",
                                         &colorConfig);
        outBuf = &colorspaceBuf;
    }
    else
    {
        oiio::ImageBufAlgo::colorconvert(
          colorspaceBuf, *outBuf, EImageColorSpace_enumToOIIOString(fromColorSpace), EImageColorSpace_enumToOIIOString(toColorSpace));
        outBuf = &colorspaceBuf;
    }

    oiio::ImageBuf formatBuf;  // buffer for image format modification
    if (isEXR)
    {
        // Storage data type may be saved as attributes to formats that support it and then come back
        // as metadata to this function. Therefore we store the storage data type to attributes if it
        // is set and load it from attributes if it isn't set.
        if (options.getStorageDataType() != EStorageDataType::Undefined)
        {
            imageSpec.attribute("AliceVision:storageDataType", EStorageDataType_enumToString(options.getStorageDataType()));
        }

        const std::string storageDataTypeStr =
          imageSpec.get_string_attribute("AliceVision:storageDataType", EStorageDataType_enumToString(EStorageDataType::HalfFinite));
        EStorageDataType storageDataType = EStorageDataType_stringToEnum(storageDataTypeStr);

        if (storageDataType == EStorageDataType::Auto)
        {
            if (containsHalfFloatOverflow(*outBuf))
            {
                storageDataType = EStorageDataType::Float;
            }
            else
            {
                storageDataType = EStorageDataType::Half;
            }
            ALICEVISION_LOG_DEBUG("writeImage storageDataTypeStr: " << storageDataType);
        }

        if (storageDataType == EStorageDataType::HalfFinite)
        {
            oiio::ImageBufAlgo::clamp(colorspaceBuf, *outBuf, -HALF_MAX, HALF_MAX);
            outBuf = &colorspaceBuf;
        }

        if (storageDataType == EStorageDataType::Half || storageDataType == EStorageDataType::HalfFinite)
        {
            formatBuf.copy(*outBuf, oiio::TypeDesc::HALF);  // override format, use half instead of float
            outBuf = &formatBuf;
        }
    }

    // write image
    if (!outBuf->write(tmpPath))
    {
        const std::string error = outBuf->geterror();
        ALICEVISION_THROW_ERROR("Can't write output image file '" << path << "': "
                                << (error.empty() ? "unknown OpenImageIO error" : error));
    }

    // rename temporary filename
    fs::rename(tmpPath, path);
}

template<typename T>
void writeImageNoFloat(const std::string& path,
                       oiio::TypeDesc typeDesc,
                       const Image<T>& image,
                       const ImageWriteOptions& options,
                       const oiio::ParamValueList& metadata = oiio::ParamValueList())
{
    const fs::path bPath = fs::path(path);
    const std::string extension = boost::to_lower_copy(bPath.extension().string());
    const std::string tmpPath = (bPath.parent_path() / bPath.stem()).string() + "." + utils::generateUniqueFilename() + extension;
    const bool isEXR = (extension == ".exr");
    // const bool isTIF = (extension == ".tif");
    const bool isJPG = (extension == ".jpg");
    const bool isPNG = (extension == ".png");

    auto imageColorSpace = options.getToColorSpace();
    if (imageColorSpace == EImageColorSpace::AUTO)
    {
        if (isJPG || isPNG)
            imageColorSpace = EImageColorSpace::SRGB;
        else
            imageColorSpace = EImageColorSpace::LINEAR;
    }

    oiio::ImageSpec imageSpec(image.width(), image.height(), 1, typeDesc);
    imageSpec.extra_attribs = metadata;  // add custom metadata

    auto itversion = metadata.find("version");
    if (isEXR && itversion != metadata.end())
    {
        // The "version" metadata of exr images must be an integer, otherwise the exr image could be misinterpreted.
        if (itversion->type() != oiio::TypeDesc::INT)
        {
            imageSpec.attribute("version", itversion->get_int());
        }
    }

    imageSpec.attribute("jpeg:subsampling", "4:4:4");             // if possible, always subsampling 4:4:4 for jpeg
    imageSpec.attribute("compression", isEXR ? "zips" : "none");  // if possible, set compression (zips for EXR, none for the other)

    const oiio::ImageBuf imgBuf = oiio::ImageBuf(imageSpec, const_cast<T*>(image.data()));  // original image buffer
    const oiio::ImageBuf* outBuf = &imgBuf;                                                 // buffer to write

    oiio::ImageBuf formatBuf;  // buffer for image format modification
    if (isEXR)
    {
        formatBuf.copy(*outBuf, typeDesc);  // override format, use half instead of float
        outBuf = &formatBuf;
    }

    // write image
    if (!outBuf->write(tmpPath))
    {
        const std::string error = outBuf->geterror();
        throw std::runtime_error("Can't write output image file '" + path + "': " + (error.empty() ? "unknown OpenImageIO error" : error));
    }

    // rename temporary filename
    fs::rename(tmpPath, path);
}

void writeImage(const std::string& path, const Image<unsigned char>& image, const ImageWriteOptions& options, const oiio::ParamValueList& metadata)
{
    writeImageNoFloat(path, oiio::TypeDesc::UINT8, image, options, metadata);
}

void writeImage(const std::string& path, const Image<int>& image, const ImageWriteOptions& options, const oiio::ParamValueList& metadata)
{
    writeImageNoFloat(path, oiio::TypeDesc::INT32, image, options, metadata);
}

void writeImage(const std::string& path, const Image<IndexT>& image, const ImageWriteOptions& options, const oiio::ParamValueList& metadata)
{
    writeImageNoFloat(path, oiio::TypeDesc::UINT32, image, options, metadata);
}

void writeImage(const std::string& path,
                const Image<float>& image,
                const ImageWriteOptions& options,
                const oiio::ParamValueList& metadata,
                const oiio::ROI& displayRoi,
                const oiio::ROI& pixelRoi)
{
    writeImage(path, oiio::TypeDesc::FLOAT, 1, image, options, metadata, displayRoi, pixelRoi);
}

void writeImage(const std::string& path,
                const Image<RGBAfColor>& image,
                const ImageWriteOptions& options,
                const oiio::ParamValueList& metadata,
                const oiio::ROI& displayRoi,
                const oiio::ROI& pixelRoi)
{
    writeImage(path, oiio::TypeDesc::FLOAT, 4, image, options, metadata, displayRoi, pixelRoi);
}

void writeImage(const std::string& path, const Image<RGBAColor>& image, const ImageWriteOptions& options, const oiio::ParamValueList& metadata)
{
    writeImage(path, oiio::TypeDesc::UINT8, 4, image, options, metadata);
}

void writeImage(const std::string& path,
                const Image<RGBfColor>& image,
                const ImageWriteOptions& options,
                const oiio::ParamValueList& metadata,
                const oiio::ROI& displayRoi,
                const oiio::ROI& pixelRoi)
{
    writeImage(path, oiio::TypeDesc::FLOAT, 3, image, options, metadata, displayRoi, pixelRoi);
}

void writeImage(const std::string& path, const Image<RGBColor>& image, const ImageWriteOptions& options, const oiio::ParamValueList& metadata)
{
    writeImage(path, oiio::TypeDesc::UINT8, 3, image, options, metadata);
}

void writeImageWithFloat(const std::string& path,
                         const Image<unsigned char>& image,
                         const ImageWriteOptions& options,
                         const oiio::ParamValueList& metadata)
{
    writeImage(path, oiio::TypeDesc::UINT8, 1, image, options, metadata);
}

void writeImageWithFloat(const std::string& path, const Image<int>& image, const ImageWriteOptions& options, const oiio::ParamValueList& metadata)
{
    writeImage(path, oiio::TypeDesc::INT32, 1, image, options, metadata);
}

void writeImageWithFloat(const std::string& path, const Image<IndexT>& image, const ImageWriteOptions& options, const oiio::ParamValueList& metadata)
{
    writeImage(path, oiio::TypeDesc::UINT32, 1, image, options, metadata);
}

}  // namespace image
}  // namespace aliceVision
