// This file is part of the AliceVision project.
// Copyright (c) 2016 AliceVision contributors.
// Copyright (c) 2012 openMVG contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/image/input.hpp>
#include <aliceVision/image/output.hpp>

#include <string>
#include <vector>

namespace aliceVision {
namespace image {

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
 * @brief Test if the extension is supported for undistorted images.
 * @param[in] ext The extension with the dot (eg ".png")
 * @return \p true if the extension is supported.
 */
bool isSupportedUndistortFormat(const std::string& ext);

/**
 * @brief Check if an image file is a camera raw image, by opening it with OpenImageIO.
 * @param[in] path The image file path.
 * @return true if OpenImageIO reads the file with its raw plugin.
 * @throws std::runtime_error if the file cannot be opened.
 */
bool isRawFormat(const std::string& path);

/**
 * @brief log information about the memory usage of the OIIO default shared image cache
 */
void logOIIOImageCacheInfo();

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
