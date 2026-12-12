// This file is part of the AliceVision project.
// Copyright (c) 2016 AliceVision contributors.
// Copyright (c) 2012 openMVG contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "ImageDescriber_APRILTAG.hpp"
#include <aliceVision/feature/squareMarker.hpp>
#include <aliceVision/gpu/gpu.hpp>
#include <aliceVision/system/Logger.hpp>

#include <apriltag/apriltag.h>
#include <apriltag/tag16h5.h>
#include <apriltag/tag25h9.h>
#include <apriltag/tag36h11.h>
#include <apriltag/tagCircle21h7.h>
#include <apriltag/tagStandard41h12.h>

#include <algorithm>
#include <memory>
#include <stdexcept>

namespace aliceVision {
namespace feature {

namespace {

using FamilyPtr = std::unique_ptr<apriltag_family_t, void (*)(apriltag_family_t*)>;

FamilyPtr createFamily(EImageDescriberType family)
{
    switch (family)
    {
        case EImageDescriberType::APRILTAG16H5:
            return FamilyPtr(tag16h5_create(), tag16h5_destroy);
        case EImageDescriberType::APRILTAG25H9:
            return FamilyPtr(tag25h9_create(), tag25h9_destroy);
        case EImageDescriberType::APRILTAG36H11:
            return FamilyPtr(tag36h11_create(), tag36h11_destroy);
        case EImageDescriberType::APRILTAGCIRCLE21H7:
            return FamilyPtr(tagCircle21h7_create(), tagCircle21h7_destroy);
        case EImageDescriberType::APRILTAGSTANDARD41H12:
            return FamilyPtr(tagStandard41h12_create(), tagStandard41h12_destroy);
        default:
            break;
    }
    throw std::out_of_range("Invalid AprilTag family: " + EImageDescriberType_enumToString(family));
}

/**
 * @brief Add the 5 features (center and 4 corners) of each detected tag to the regions
 */
template<class RegionsT>
void addDetections(RegionsT& regions, const zarray_t* detections, int maxHamming)
{
    for (int i = 0; i < zarray_size(detections); i++)
    {
        apriltag_detection_t* det;
        zarray_get(detections, i, &det);
        if (det->hamming > maxHamming || det->id < 0)
        {
            continue;
        }

        // note: AprilTag corner points are listed counter-clockwise:
        const Vec2 tl(det->p[0][0], det->p[0][1]);
        const Vec2 bl(det->p[1][0], det->p[1][1]);
        const Vec2 br(det->p[2][0], det->p[2][1]);
        const Vec2 tr(det->p[3][0], det->p[3][1]);
        if (addSquareMarker(regions, static_cast<std::size_t>(det->id), tl, bl, br, tr))
        {
            ALICEVISION_LOG_DEBUG(" New AprilTag: Id " << det->id << " ; Center location ( " << det->c[0] << " , " << det->c[1] << " )");
        }
    }
}

}  // namespace

void ImageDescriber_APRILTAG::AprilTagParameters::setPreset(EImageDescriberPreset preset) {}

ImageDescriber_APRILTAG::ImageDescriber_APRILTAG(EImageDescriberType family)
  : ImageDescriber(),
    _family(family)
{
    if (!isAprilTag(family))
    {
        throw std::out_of_range("Invalid AprilTag family: " + EImageDescriberType_enumToString(family));
    }
}

void ImageDescriber_APRILTAG::allocate(std::unique_ptr<Regions>& regions) const
{
    switch (_family)
    {
        case EImageDescriberType::APRILTAG16H5:
            regions.reset(new APRILTAG16H5_Regions);
            break;
        case EImageDescriberType::APRILTAG25H9:
            regions.reset(new APRILTAG25H9_Regions);
            break;
        case EImageDescriberType::APRILTAG36H11:
            regions.reset(new APRILTAG36H11_Regions);
            break;
        case EImageDescriberType::APRILTAGCIRCLE21H7:
            regions.reset(new APRILTAGCIRCLE21H7_Regions);
            break;
        case EImageDescriberType::APRILTAGSTANDARD41H12:
            regions.reset(new APRILTAGSTANDARD41H12_Regions);
            break;
        default:
            throw std::out_of_range("Invalid AprilTag family: " + EImageDescriberType_enumToString(_family));
    }
}

void ImageDescriber_APRILTAG::setConfigurationPreset(ConfigurationPreset preset)
{
    _params.setPreset(preset.descPreset);
    _params.quadDecimate = std::max(1.0f, preset.aprilTagQuadDecimate);
    // the size of the decoding table of the AprilTag library grows quickly with the number of corrected bits
    _params.maxHamming = std::clamp(preset.aprilTagMaxHamming, 0, 2);
}

EImageDescriberType ImageDescriber_APRILTAG::getDescriberType() const { return _family; }

bool ImageDescriber_APRILTAG::describe(const image::Image<unsigned char>& image,
                                       std::unique_ptr<Regions>& regions,
                                       const image::Image<unsigned char>* mask)
{
    allocate(regions);

    // The family and the detector are created for each image: the detector owns the decoding table
    // stored in the family, so they cannot be shared between threads.
    FamilyPtr tf = createFamily(_family);
    if (static_cast<std::size_t>(tf->ncodes) != getAprilTagNbIds(_family))
    {
        ALICEVISION_THROW_ERROR("Unexpected number of tags in the AprilTag family " << EImageDescriberType_enumToString(_family) << ": " << tf->ncodes
                                                                                    << " instead of " << getAprilTagNbIds(_family) << ".");
    }
    apriltag_detector_t* td = apriltag_detector_create();
    // only build the decoding table for the number of bit errors we accept
    apriltag_detector_add_family_bits(td, tf.get(), _params.maxHamming);
    td->quad_decimate = _params.quadDecimate;
    td->quad_sigma = 0.0;  // blur
    td->nthreads = 1;
    td->debug = 0;
    td->refine_edges = 1;

    // Make an image_u8_t header for the image
    image_u8_t im = {.width = image.width(), .height = image.height(), .stride = image.width(), .buf = (uint8_t*)image.data()};
    zarray_t* detections = apriltag_detector_detect(td, &im);

    switch (_family)
    {
        case EImageDescriberType::APRILTAG16H5:
            addDetections(static_cast<APRILTAG16H5_Regions&>(*regions), detections, _params.maxHamming);
            break;
        case EImageDescriberType::APRILTAG25H9:
            addDetections(static_cast<APRILTAG25H9_Regions&>(*regions), detections, _params.maxHamming);
            break;
        case EImageDescriberType::APRILTAG36H11:
            addDetections(static_cast<APRILTAG36H11_Regions&>(*regions), detections, _params.maxHamming);
            break;
        case EImageDescriberType::APRILTAGCIRCLE21H7:
            addDetections(static_cast<APRILTAGCIRCLE21H7_Regions&>(*regions), detections, _params.maxHamming);
            break;
        case EImageDescriberType::APRILTAGSTANDARD41H12:
            addDetections(static_cast<APRILTAGSTANDARD41H12_Regions&>(*regions), detections, _params.maxHamming);
            break;
        default:
            break;
    }

    apriltag_detections_destroy(detections);
    // also releases the decoding table of the family
    apriltag_detector_destroy(td);

    return true;
}

}  // namespace feature
}  // namespace aliceVision
