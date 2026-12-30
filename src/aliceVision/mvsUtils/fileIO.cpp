// This file is part of the AliceVision project.
// Copyright (c) 2017 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "fileIO.hpp"
#include <aliceVision/system/Logger.hpp>
#include <aliceVision/image/Image.hpp>
#include <aliceVision/image/imageAlgo.hpp>
#include <aliceVision/image/io.hpp>
#include <aliceVision/mvsUtils/common.hpp>
#include <aliceVision/mvsUtils/MultiViewParams.hpp>

#include <cmath>

namespace aliceVision {
namespace mvsUtils {

std::string getFileNameFromViewId(const MultiViewParams& mp,
                                  int viewId,
                                  EFileType fileType,
                                  const std::string& customSuffix,
                                  int tileBeginX,
                                  int tileBeginY)
{
    std::string folder = mp._imagesFolder;
    std::string suffix;
    std::string tileSuffix;
    std::string ext;

    if (tileBeginX >= 0 && tileBeginY >= 0)
    {
        tileSuffix = std::string("_" + std::to_string(tileBeginX) + "_" + std::to_string(tileBeginY));
    }

    switch (fileType)
    {
        case EFileType::P:
        {
            suffix = "_P";
            ext = "txt";
            break;
        }
        case EFileType::K:
        {
            suffix = "_K";
            ext = "txt";
            break;
        }
        case EFileType::iK:
        {
            suffix = "_iK";
            ext = "txt";
            break;
        }
        case EFileType::R:
        {
            suffix = "_R";
            ext = "txt";
            break;
        }
        case EFileType::iR:
        {
            suffix = "_iR";
            ext = "txt";
            break;
        }
        case EFileType::C:
        {
            suffix = "_C";
            ext = "txt";
            break;
        }
        case EFileType::iP:
        {
            suffix = "_iP";
            ext = "txt";
            break;
        }
        case EFileType::har:
        {
            suffix = "_har";
            ext = "bin";
            break;
        }
        case EFileType::prematched:
        {
            suffix = "_prematched";
            ext = "bin";
            break;
        }
        case EFileType::growed:
        {
            suffix = "_growed";
            ext = "bin";
            break;
        }
        case EFileType::occMap:
        {
            suffix = "_occMap";
            ext = "bin";
            break;
        }
        case EFileType::nearMap:
        {
            suffix = "_nearMap";
            ext = "bin";
            break;
        }
        case EFileType::op:
        {
            suffix = "_op";
            ext = "bin";
            break;
        }
        case EFileType::wshed:
        {
            suffix = "_wshed";
            ext = "bin";
            break;
        }
        case EFileType::img:
        {
            suffix = "_img";
            ext = "bin";
            break;
        }
        case EFileType::imgT:
        {
            suffix = "_imgT";
            ext = "bin";
            break;
        }
        case EFileType::graphCutMap:
        {
            suffix = "_graphCutMap";
            ext = "bin";
            break;
        }
        case EFileType::graphCutPts:
        {
            suffix = "_graphCutPts";
            ext = "bin";
            break;
        }
        case EFileType::growedMap:
        {
            suffix = "_growedMap";
            ext = "bin";
            break;
        }
        case EFileType::agreedMap:
        {
            suffix = "_agreedMap";
            ext = "bin";
            break;
        }
        case EFileType::agreedPts:
        {
            suffix = "_agreedPts";
            ext = "bin";
            break;
        }
        case EFileType::refinedMap:
        {
            suffix = "_refinedMap";
            ext = "bin";
            break;
        }
        case EFileType::seeds_sfm:
        {
            suffix = "_seeds_sfm";
            ext = "bin";
            break;
        }
        case EFileType::radial_disortion:
        {
            suffix = "_rd";
            ext = "bin";
            break;
        }
        case EFileType::graphCutMesh:
        {
            suffix = "_graphCutMesh";
            ext = "bin";
            break;
        }
        case EFileType::agreedMesh:
        {
            suffix = "_agreedMesh";
            ext = "bin";
            break;
        }
        case EFileType::nearestAgreedMap:
        {
            suffix = "_nearestAgreedMap";
            ext = "bin";
            break;
        }
        case EFileType::segPlanes:
        {
            suffix = "_segPlanes";
            ext = "bin";
            break;
        }
        case EFileType::agreedVisMap:
        {
            suffix = "_agreedVisMap";
            ext = "bin";
            break;
        }
        case EFileType::diskSizeMap:
        {
            suffix = "_diskSizeMap";
            ext = "bin";
            break;
        }
        case EFileType::depthMap:
        {
            folder = mp.getDepthMapsFolder();
            suffix = "_depthMap";
            ext = "exr";
            break;
        }
        case EFileType::depthMapFiltered:
        {
            folder = mp.getDepthMapsFilterFolder();
            suffix = "_depthMap";
            ext = "exr";
            break;
        }
        case EFileType::simMap:
        {
            folder = mp.getDepthMapsFolder();
            suffix = "_simMap";
            ext = "exr";
            break;
        }
        case EFileType::simMapFiltered:
        {
            folder = mp.getDepthMapsFilterFolder();
            suffix = "_simMap";
            ext = "exr";
            break;
        }
        case EFileType::normalMap:
        {
            folder = mp.getDepthMapsFolder();
            suffix = "_normalMap";
            ext = "exr";
            break;
        }
        case EFileType::normalMapFiltered:
        {
            folder = mp.getDepthMapsFilterFolder();
            suffix = "_normalMap";
            ext = "exr";
            break;
        }
        case EFileType::thicknessMap:
        {
            folder = mp.getDepthMapsFolder();
            suffix = "_thicknessMap";
            ext = "exr";
            break;
        }
        case EFileType::pixSizeMap:
        {
            folder = mp.getDepthMapsFolder();
            suffix = "_pixSizeMap";
            ext = "exr";
            break;
        }
        case EFileType::mapPtsTmp:
        {
            suffix = "_mapPts";
            ext = "tmp";
            break;
        }
        case EFileType::mapPtsSimsTmp:
        {
            suffix = "_mapPtsSims";
            ext = "tmp";
            break;
        }
        case EFileType::camMap:
        {
            suffix = "_camMap";
            ext = "bin";
            break;
        }
        case EFileType::nmodMap:
        {
            folder = mp.getDepthMapsFilterFolder();
            suffix = "_nmodMap";
            ext = "png";
            break;
        }
        case EFileType::D:
        {
            suffix = "_D";
            ext = "txt";
            break;
        }
        case EFileType::volume:
        {
            folder = mp.getDepthMapsFolder();
            suffix = "_volume";
            ext = "abc";
            break;
        }
        case EFileType::volumeCross:
        {
            folder = mp.getDepthMapsFolder();
            suffix = "_volumeCross";
            ext = "abc";
            break;
        }
        case EFileType::volumeTopographicCut:
        {
            folder = mp.getDepthMapsFolder();
            suffix = "_volumeTopographicCut";
            ext = "abc";
            break;
        }
        case EFileType::stats9p:
        {
            folder = mp.getDepthMapsFolder();
            suffix = "_9p";
            ext = "csv";
            break;
        }
        case EFileType::tilePattern:
        {
            folder = mp.getDepthMapsFolder();
            suffix = "_tilePattern";
            ext = "obj";
            break;
        }
        case EFileType::none:
        {
            ALICEVISION_THROW_ERROR("FileType is None");
        }
    }

    const std::string fileName = folder + std::to_string(viewId) + suffix + customSuffix + tileSuffix + "." + ext;

    return fileName;
}

std::string getFileNameFromIndex(const MultiViewParams& mp,
                                 int index,
                                 EFileType mv_file_type,
                                 const std::string& customSuffix,
                                 int tileBeginX,
                                 int tileBeginY)
{
    return getFileNameFromViewId(mp, mp.getViewId(index), mv_file_type, customSuffix, tileBeginX, tileBeginY);
}

Mat34 load3x4MatrixFromFile(std::istream& in)
{
    Mat34 m;

    // M[col*3 + row]
    float a, b, c, d;
    in >> a >> b >> c >> d;
    m(0, 0) = a;
    m(0, 1) = b;
    m(0, 2) = c;
    m(0, 3) = d;
    in >> a >> b >> c >> d;
    m(1, 0) = a;
    m(1, 1) = b;
    m(1, 2) = c;
    m(1, 3) = d;
    in >> a >> b >> c >> d;
    m(2, 0) = a;
    m(2, 1) = b;
    m(2, 2) = c;
    m(2, 3) = d;

    return m;
}

template<class Image>
void loadImage(const std::string& path, const MultiViewParams& mp, int camId, Image& img, image::EImageColorSpace colorspace, ECorrectEV correctEV)
{
    // check image size
    auto checkImageSize = [&path, &mp, camId, &img]() {
        if ((mp.getOriginalWidth(camId) != img.width()) || (mp.getOriginalHeight(camId) != img.height()))
        {
            std::stringstream s;
            s << "Bad image dimension for camera : " << camId << "\n";
            s << "\t- image path : " << path << "\n";
            s << "\t- expected dimension : " << mp.getOriginalWidth(camId) << "x" << mp.getOriginalHeight(camId) << "\n";
            s << "\t- real dimension : " << img.width() << "x" << img.height() << "\n";
            throw std::runtime_error(s.str());
        }
    };

    if (correctEV == ECorrectEV::NO_CORRECTION)
    {
        image::readImage(path, img, colorspace);
        checkImageSize();
    }
    // if exposure correction, apply it in linear colorspace and then convert colorspace
    else
    {
        image::readImage(path, img, image::EImageColorSpace::LINEAR);
        checkImageSize();

        const auto metadata = image::readImageMetadata(path);

        float exposureCompensation = metadata.get_float("AliceVision:EVComp", -1);

        if (exposureCompensation == -1)
        {
            exposureCompensation = 1.0f;
            ALICEVISION_LOG_INFO("Cannot compensate exposure. PrepareDenseScene needs to be update");
        }
        else if (!std::isfinite(exposureCompensation) || exposureCompensation <= 0.f)
        {
            // reject a degenerate compensation factor (-inf/nan/0/negative) that an upstream node may write when the
            // source images lack exposure metadata; applying it would crush the texture to black, so fall back to neutral
            ALICEVISION_LOG_WARNING("Invalid EV compensation (" << exposureCompensation << ") for image " << camId + 1
                                                                << "; resetting to neutral 1.0.");
            exposureCompensation = 1.0f;
        }
        else
        {
            ALICEVISION_LOG_INFO("  exposure compensation for image " << camId + 1 << ": " << exposureCompensation);

            for (std::size_t i = 0; i < img.size(); ++i)
            {
                img(i)[0] *= exposureCompensation;
                img(i)[1] *= exposureCompensation;
                img(i)[2] *= exposureCompensation;
            }
        }

        imageAlgo::colorconvert(img, image::EImageColorSpace::LINEAR, colorspace);
    }

    // scale chosen by the user and apply during the process
    const int processScale = mp.getProcessDownscale();

    if (processScale > 1)
    {
        ALICEVISION_LOG_DEBUG("Downscale (x" << processScale << ") image: " << mp.getViewId(camId) << ".");
        Image bmpr;
        imageAlgo::resizeImage(processScale, img, bmpr);
        img.swap(bmpr);
    }
}

template void loadImage<image::Image<image::RGBfColor>>(const std::string& path,
                                                        const MultiViewParams& mp,
                                                        int camId,
                                                        image::Image<image::RGBfColor>& img,
                                                        image::EImageColorSpace colorspace,
                                                        ECorrectEV correctEV);
template void loadImage<image::Image<image::RGBAfColor>>(const std::string& path,
                                                         const MultiViewParams& mp,
                                                         int camId,
                                                         image::Image<image::RGBAfColor>& img,
                                                         image::EImageColorSpace colorspace,
                                                         ECorrectEV correctEV);

}  // namespace mvsUtils
}  // namespace aliceVision
