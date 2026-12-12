// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/feature/imageDescriberCommon.hpp>
#include <aliceVision/feature/ImageDescriber.hpp>
#include <aliceVision/feature/regionsFactory.hpp>
#include <aliceVision/types.hpp>

namespace aliceVision {
namespace feature {

/**
 * @brief Create an ImageDescriber interface for the ArUco markers detector of OpenCV
 *
 * Each detected marker gives 5 features: its center, then its 4 corners
 * (top-left, bottom-left, bottom-right, top-right in the marker frame, as for AprilTag).
 * The descriptor has one dimension per (point, marker id) pair: the dimension "markerId + pointIndex * nbIds" is set to 255
 * and all the other ones to 0, where nbIds is the number of markers of the dictionary (see getArucoNbIds).
 */
class ImageDescriber_ARUCO : public ImageDescriber
{
  public:
    /**
     * @brief Constructor
     * @param[in] dictionary The ArUco dictionary, as a describer type (see isAruco)
     */
    explicit ImageDescriber_ARUCO(EImageDescriberType dictionary);

    ~ImageDescriber_ARUCO() override = default;

    /**
     * @brief Check if the image describer use CUDA
     * @return True if the image describer use CUDA
     */
    bool useCuda() const override { return false; }

    /**
     * @brief Check if the image describer use float image
     * @return True if the image describer use float image
     */
    bool useFloatImage() const override { return false; }

    /**
     * @brief Get the corresponding EImageDescriberType
     * @return EImageDescriberType
     */
    EImageDescriberType getDescriberType() const override { return _dictionary; }

    /**
     * @brief Get the total amount of RAM needed for a
     * feature extraction of an image of the given dimension.
     * @param[in] width The image width
     * @param[in] height The image height
     * @return total amount of memory needed
     */
    std::size_t getMemoryConsumption(std::size_t width, std::size_t height) const override
    {
        // rough upper bound: the detector works on a few thresholded copies of the image
        return 4 * width * height * sizeof(unsigned char);
    }

    /**
     * @brief Use a preset to control the number of detected regions
     * @param[in] preset The preset configuration (unused)
     */
    void setConfigurationPreset([[maybe_unused]] ConfigurationPreset preset) override {}

    /**
     * @brief Detect regions on the 8-bit image and compute their attributes (description)
     * @param[in] image Image.
     * @param[out] regions The detected regions and attributes (the caller must delete the allocated data)
     * @param[in] mask 8-bit grayscale image for keypoint filtering (optional)
     *    Non-zero values depict the region of interest.
     * @return True if detection succeeded.
     */
    bool describe(const image::Image<unsigned char>& image,
                  std::unique_ptr<Regions>& regions,
                  const image::Image<unsigned char>* mask = nullptr) override;

    /**
     * @brief Allocate Regions type depending of the ImageDescriber
     * @param[in,out] regions
     */
    void allocate(std::unique_ptr<Regions>& regions) const override;

  private:
    // ArUco dictionary
    EImageDescriberType _dictionary;
};

}  // namespace feature
}  // namespace aliceVision
