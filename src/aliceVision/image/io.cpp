// This file is part of the AliceVision project.
// Copyright (c) 2016 AliceVision contributors.
// Copyright (c) 2012 openMVG contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/image/io.hpp>

#include <aliceVision/system/Logger.hpp>

#include <OpenImageIO/imageio.h>
#include <OpenImageIO/imagecache.h>

#include <boost/algorithm/string.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace aliceVision {
namespace image {

namespace fs = std::filesystem;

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

bool isSupportedUndistortFormat(const std::string& ext)
{
    static const std::array<std::string, 6> supportedExtensions = {".jpg", ".jpeg", ".png", ".tif", ".tiff", ".exr"};
    const auto start = supportedExtensions.begin();
    const auto end = supportedExtensions.end();
    return (std::find(start, end, boost::to_lower_copy(ext)) != end);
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
