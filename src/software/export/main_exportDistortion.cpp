// This file is part of the AliceVision project.
// Copyright (c) 2023 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/cmdline/cmdline.hpp>
#include <aliceVision/system/Logger.hpp>
#include <aliceVision/system/main.hpp>
#include <aliceVision/camera/camera.hpp>
#include <aliceVision/sfmData/SfMData.hpp>
#include <aliceVision/sfmDataIO/sfmDataIO.hpp>
#include <aliceVision/image/all.hpp>
#include <aliceVision/camera/IntrinsicScaleOffsetDisto.hpp>
#include <aliceVision/camera/cameraUndistortImage.hpp>
#include <aliceVision/utils/convert.hpp>

#include <boost/program_options.hpp>

#include <algorithm>
#include <string>
#include <sstream>
#include <fstream>
#include <memory>
#include <iomanip>
#include <limits>

// These constants define the current software version.
// They must be updated when the command line is changed.
#define ALICEVISION_SOFTWARE_VERSION_MAJOR 1
#define ALICEVISION_SOFTWARE_VERSION_MINOR 0

namespace po = boost::program_options;

using namespace aliceVision;
using namespace aliceVision::camera;

/**
 * Convert the undistortion center offset (pixels, y down) to the 3DE lens center offset (filmback units, y up)
 * @param undistortion the undistortion object
 * @param filmbackWidth the filmback width written in the 3DE node
 * @param filmbackHeight the filmback height written in the 3DE node
 * @return the lens center offset in filmback units
*/
Vec2 getLensCenterOffset(const Undistortion & undistortion, double filmbackWidth, double filmbackHeight)
{
    const Vec2 offset = undistortion.getOffset();
    const Vec2 size = undistortion.getSize();

    return Vec2(offset.x() * filmbackWidth / size.x(), -offset.y() * filmbackHeight / size.y());
}

/**
 * Get the 3DE filmback size in centimeters, inverse of the 3DE lens import of applyCalibration
 * @param intrinsic the intrinsic (sensor size in millimeters)
 * @param undistortion the undistortion object
 * @return the filmback width and height in centimeters
*/
Vec2 getFilmbackSizeCm(const IntrinsicScaleOffsetDisto & intrinsic, const Undistortion & undistortion)
{
    const double pa = undistortion.getPixelAspectRatio();
    const double filmbackWidthMm = (undistortion.isDesqueezed()) ? intrinsic.sensorWidth() : intrinsic.sensorWidth() * pa;

    return Vec2(filmbackWidthMm, intrinsic.sensorHeight()) / 10.0;
}

/**
 * Get the focal length of the 3DE radial fisheye equidistant node equivalent to the F*tan(r/F) step
 * of the 3deanamorphic4fisheye model: F is in units of the undistortion diagonal.
 * @param undistortion the 3deanamorphic4fisheye undistortion object
 * @param filmbackWidth the filmback width written in the 3DE node (cm)
 * @return the fisheye focal length in cm
*/
double getFisheyeFocalCm(const Undistortion & undistortion, double filmbackWidth)
{
    const double F = undistortion.getParameters()[13];

    return F * undistortion.getDiagonal() * filmbackWidth / undistortion.getSize().x();
}

/**
 * Set the direction and the name of a 3DE node written with "direction undistort".
 * @param node the 3DE node
 * @param direction the Nuke direction, undistort or distort
 * @param name the node name
 * @return the node with the given direction and name
 */
std::string setNukeNodeDirection(const std::string & node, const std::string & direction, const std::string & name)
{
    const std::string from = "direction undistort \n";
    std::string result = node;
    const std::size_t pos = result.find(from);
    if (pos == std::string::npos)
    {
        ALICEVISION_THROW_ERROR("The 3DE node has no undistort direction.");
    }
    result.replace(pos, from.size(), "direction " + direction + " \nname " + name + " \n");
    return result;
}

/**
 * Wrap the 3DE anamorphic degree 4 node of the 3deanamorphic4fisheye model in a Nuke group,
 * with a 3DE radial fisheye equidistant node with zero coefficients (the F*tan(r/F) step).
 * The fisheye node shares the filmback, lens center offset and pixel aspect of the anamorphic node.
 *
 * The undistortion applies the anamorphic node, then the fisheye node: its inverse applies the inverse nodes in
 * the reverse order. The group holds both chains, and a "direction" knob (undistort or distort) selects one with a
 * Switch node, like the direction knob of a single 3DE node.
 * @param anamorphicNode the 3DE anamorphic degree 4 node, written with "direction undistort"
 * @param fisheyeFocalCm the fisheye focal length in cm (value or animation curve)
 * @param filmback the filmback size in cm
 * @param lensCenterX the lens center x offset in cm (value or animation curve)
 * @param lensCenterY the lens center y offset in cm (value or animation curve)
 * @param pa the pixel aspect ratio
 * @return the Nuke group
*/
std::string toNukeFisheyeGroup(const std::string & anamorphicNode,
                               const std::string & fisheyeFocalCm,
                               const Vec2 & filmback,
                               const std::string & lensCenterX,
                               const std::string & lensCenterY,
                               double pa)
{
    std::stringstream fisheye;
    fisheye << std::setprecision(std::numeric_limits<double>::max_digits10);
    fisheye << "LD_3DE4_Radial_Fisheye_Equidistant_Degree_8 {\n"
            << "direction undistort \n"
            << "tde4_focal_length_cm " << fisheyeFocalCm << " \n"
            << "tde4_custom_focus_distance_cm 1.0 \n"
            << "tde4_filmback_width_cm " << filmback.x() << " \n"
            << "tde4_filmback_height_cm " << filmback.y() << " \n"
            << "tde4_lens_center_offset_x_cm " << lensCenterX << " \n"
            << "tde4_lens_center_offset_y_cm " << lensCenterY << " \n"
            << "tde4_pixel_aspect " << pa << " \n"
            << "field_of_view_xa_unit 0.0000000 \n"
            << "field_of_view_xb_unit 1.0000000 \n"
            << "field_of_view_ya_unit 0.0000000 \n"
            << "field_of_view_yb_unit 1.0000000 \n"
            << "}\n";
    const std::string fisheyeNode = fisheye.str();

    // In a .nk file, a node takes its inputs from the stack, input 0 being the top:
    // the Switch input 0 (direction undistort) must be the last chain written.
    std::stringstream ss;
    ss << "Group {\n"
       << "name AV_3deanamorphic4fisheye\n"
       << "addUserKnob {20 AliceVision}\n"
       << "addUserKnob {4 direction M {undistort distort}}\n"
       << "}\n"
       << "Input {\n"
       << "inputs 0\n"
       << "name Input1\n"
       << "}\n"
       << "set AV_input [stack 0]\n"
       << setNukeNodeDirection(fisheyeNode, "distort", "Distort_Fisheye")
       << setNukeNodeDirection(anamorphicNode, "distort", "Distort_Anamorphic")
       << "push $AV_input\n"
       << setNukeNodeDirection(anamorphicNode, "undistort", "Undistort_Anamorphic")
       << setNukeNodeDirection(fisheyeNode, "undistort", "Undistort_Fisheye")
       << "Switch {\n"
       << "inputs 2\n"
       << "which {{parent.direction}}\n"
       << "name Direction\n"
       << "}\n"
       << "Output {\n"
       << "name Output1\n"
       << "}\n"
       << "end_group\n";

    return ss.str();
}

/**
 * Convert the undistortion parameters from the AliceVision convention to the 3DE/Nuke convention
 * AliceVision angles are in radians, 3DE angles are in degrees.
 * @param undistortion the undistortion object
 * @return the parameters to write in the Nuke node
*/
std::vector<double> getNukeParameters(const Undistortion & undistortion)
{
    std::vector<double> params = undistortion.getParameters();

    switch (undistortion.getType())
    {
        case EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4:
        case EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4FISHEYE:
            //Lens rotation (the y flip is handled in the model)
            params[10] = radianToDegree(params[10]);
            break;
        case EUNDISTORTION::UNDISTORTION_3DERADIAL4:
            //Phi cylindric direction (the y flip is handled in the model)
            params[6] = radianToDegree(params[6]);
            break;
        default:
            break;
    }

    return params;
}

/**
 * Build nuke animated distortion
 * @param content the output string
 * @param sfmData the input sfmData
 * @param sequence list of views with SAME sensor/image size/pixelaspectratio/undistortiontype
 * @return true if succeeded
*/
bool sequenceToNuke(std::string & content, const sfmData::SfMData & sfmData, const std::vector<sfmData::View::sptr> & sequence)
{
    if (sequence.size() == 0)
    {
        return false;
    }

    //Sort views by increasing frame ID
    std::vector<sfmData::View::sptr> sorted = sequence;
    std::sort(sorted.begin(), sorted.end(), [](const sfmData::View::sptr & v1, const sfmData::View::sptr & v2) 
    {
        return v1->getFrameId() < v2->getFrameId();
    });

    //A Nuke curve can only have one key per frame
    const auto duplicate = std::adjacent_find(sorted.begin(), sorted.end(), [](const sfmData::View::sptr & v1, const sfmData::View::sptr & v2)
    {
        return v1->getFrameId() == v2->getFrameId();
    });

    if (duplicate != sorted.end())
    {
        ALICEVISION_LOG_ERROR("Several views share the frame id " << (*duplicate)->getFrameId() << " in the sequence");
        return false;
    }

    std::string vecFocal, vecFisheyeFocal, vecOffsetx, vecOffsety, vecLensCenterx, vecLensCentery;
    std::vector<std::string> vecParams;
    bool first = true;
    camera::EUNDISTORTION commonType;
    Vec2 commonFilmback;
    double commonPixelAspect;
    Vec2 commonSize;

    //Build strings
    for (const auto & viewPtr: sorted)
    {
        IndexT idIntrinsic = viewPtr->getIntrinsicId();
        if (idIntrinsic == UndefinedIndexT)
        {
            continue;
        }

        const auto intrinsic = sfmData.getIntrinsicSharedPtr(idIntrinsic);
        const auto intrinsicDisto = std::dynamic_pointer_cast<IntrinsicScaleOffsetDisto>(intrinsic);
        if (!intrinsicDisto)
        {
            continue;
        }

        aliceVision::IndexT frameId = viewPtr->getFrameId();
        std::string sfid = "x" + std::to_string(frameId);

        const auto undistortion = intrinsicDisto->getUndistortion();
        if (!undistortion)
        {
            continue;
        }

        const double focalCm = intrinsicDisto->getFocalLength() / 10.0;
        const Vec2 filmback = getFilmbackSizeCm(*intrinsicDisto, *undistortion);
        const auto& size = undistortion->getSize();
        const double pa = undistortion->getPixelAspectRatio();
        const Vec2 offset = undistortion->getScaledOffset();
        const Vec2 lensCenterOffset = getLensCenterOffset(*undistortion, filmback.x(), filmback.y());

        const std::vector<double> params = getNukeParameters(*undistortion);
        
        if (first)
        {
            commonType = undistortion->getType();
            commonFilmback = filmback;
            commonSize = size;
            commonPixelAspect = pa;
            
            vecParams.resize(params.size());
        }
        else 
        {
            bool same = (commonType == undistortion->getType());
            same &= (commonFilmback == filmback);
            same &= (commonSize == size);
            same &= (commonPixelAspect == pa);
            
            if (!same)
            {
                ALICEVISION_LOG_ERROR("Unsupported change of image/sensor size in the sequence");
                return false;
            }
        }

        
        vecFocal += sfid + " " + utils::toStringFullPrecision(focalCm) + " ";
        if (undistortion->getType() == EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4FISHEYE)
        {
            vecFisheyeFocal += sfid + " " + utils::toStringFullPrecision(getFisheyeFocalCm(*undistortion, filmback.x())) + " ";
        }
        vecOffsetx += sfid + " " + utils::toStringFullPrecision(offset.x()) + " ";
        vecOffsety += sfid + " " + utils::toStringFullPrecision(-offset.y()) + " ";
        vecLensCenterx += sfid + " " + utils::toStringFullPrecision(lensCenterOffset.x()) + " ";
        vecLensCentery += sfid + " " + utils::toStringFullPrecision(lensCenterOffset.y()) + " ";

        for (int idParam = 0; idParam < params.size(); idParam++)
        {
            vecParams[idParam] += sfid + " " + utils::toStringFullPrecision(params[idParam]) + " ";
        }

        first = false;
    }

    for (int idParam = 0; idParam < vecParams.size(); idParam++)
    {
        vecParams[idParam] = "{{curve " + vecParams[idParam] + "}}";
    }

    vecFocal = "{{curve " + vecFocal + "}}";
    vecFisheyeFocal = "{{curve " + vecFisheyeFocal + "}}";
    std::string vecOffset = "{{curve "+ vecOffsetx+ "} {curve " + vecOffsety + "}}";
    vecLensCenterx = "{{curve " + vecLensCenterx + "}}";
    vecLensCentery = "{{curve " + vecLensCentery + "}}";

    std::stringstream ss;
    ss << std::setprecision(std::numeric_limits<double>::max_digits10);

    switch (commonType)
    {
        case EUNDISTORTION::UNDISTORTION_RADIALK3:
            ss << "LensDistortion2 {" << "\n"
               << "\n"
               << " distortionModelPreset Custom" << "\n"
               << " distortionNumerator0 " << vecParams[0] << "\n"
               << "\n"
               << " distortionNumerator1 " << vecParams[1] << "\n"
               << " distortionNumerator2 " << vecParams[2] << "\n"
               << " centre " << vecOffset << "\n"
               << " output Undistort" << "\n"
               << " distortionScalingType Format" << "\n"
               << " distortionScalingFormat \"" << commonSize(0) << " " << commonSize(1) << " 0 0 " << commonSize(0) << " " << commonSize(1) << " 1 AV_undist_fmt \""
               << "\n"
               << "\n"
               << " distortionOrder {3 0}" << "\n"
               << " normalisationType Diagonal" << "\n"
               << " distortInFisheyeSpace false" << "\n"
               << "}"
               << "\n";
            break;
        case EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4:
        case EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4FISHEYE:
            ss  << "LD_3DE4_Anamorphic_Standard_Degree_4 {\n"
                << "direction undistort \n"
                << "tde4_focal_length_cm " << vecFocal << " \n" 
                << "tde4_custom_focus_distance_cm 1.0 \n"
                << "tde4_filmback_width_cm " << commonFilmback.x() << " \n"
                << "tde4_filmback_height_cm " << commonFilmback.y() << " \n"
                << "tde4_lens_center_offset_x_cm " << vecLensCenterx << " \n"
                << "tde4_lens_center_offset_y_cm " << vecLensCentery << " \n"
                << "tde4_pixel_aspect " << commonPixelAspect << " \n"
                << "field_of_view_xa_unit 0.0000000 \n"
                << "field_of_view_xb_unit 1.0000000 \n"
                << "field_of_view_ya_unit 0.0000000 \n"
                << "field_of_view_yb_unit 1.0000000 \n"
                << "Cx02_Degree_2 " << vecParams[0] << " \n"
                << "Cy02_Degree_2 " << vecParams[1] << " \n"
                << "Cx22_Degree_2 " << vecParams[2] << " \n"
                << "Cy22_Degree_2 " << vecParams[3] << " \n"
                << "Cx04_Degree_4 " << vecParams[4] << " \n"
                << "Cy04_Degree_4 " << vecParams[5] << " \n"
                << "Cx24_Degree_4 " << vecParams[6] << " \n"
                << "Cy24_Degree_4 " << vecParams[7] << " \n"
                << "Cx44_Degree_4 " << vecParams[8] << " \n"
                << "Cy44_Degree_4 " << vecParams[9] << " \n"
                << "Lens_Rotation " << vecParams[10] << " \n"
                << "Squeeze_X " << vecParams[11] << "\n"
                << "Squeeze_Y " << vecParams[12] << "\n"
                << "}\n";
            break;
        case EUNDISTORTION::UNDISTORTION_3DERADIAL4:
            ss  << "LD_3DE4_Radial_Standard_Degree_4 {\n"
                << "direction undistort \n"
                << "tde4_focal_length_cm " << vecFocal << " \n" 
                << "tde4_custom_focus_distance_cm 1.0 \n"
                << "tde4_filmback_width_cm " << commonFilmback.x() << " \n"
                << "tde4_filmback_height_cm " << commonFilmback.y() << " \n"
                << "tde4_lens_center_offset_x_cm " << vecLensCenterx << " \n"
                << "tde4_lens_center_offset_y_cm " << vecLensCentery << " \n"
                << "tde4_pixel_aspect " << commonPixelAspect << " \n"
                << "field_of_view_xa_unit 0.0000000 \n"
                << "field_of_view_xb_unit 1.0000000 \n"
                << "field_of_view_ya_unit 0.0000000 \n"
                << "field_of_view_yb_unit 1.0000000 \n"
                << "Distortion_Degree_2 " << vecParams[0] << " \n"
                << "U_Degree_2 " << vecParams[1] << " \n"
                << "V_Degree_2 " << vecParams[2] << " \n"
                << "Quartic_Distortion_Degree_4 " << vecParams[3] << " \n"
                << "U_Degree_4 " << vecParams[4] << " \n"
                << "V_Degree_4 " << vecParams[5] << " \n"
                << "Phi_Cylindric_Direction " << vecParams[6] << " \n"
                << "B_Cylindric_Bending " << vecParams[7] << " \n"
                << "}\n";
            break;
        case EUNDISTORTION::UNDISTORTION_3DECLASSICLD:
            ss  << "LD_3DE_Classic_LD_Model {\n"
                << "direction undistort \n"
                << "tde4_focal_length_cm " << vecFocal << " \n" 
                << "tde4_custom_focus_distance_cm 1.0 \n"
                << "tde4_filmback_width_cm " << commonFilmback.x() << " \n"
                << "tde4_filmback_height_cm " << commonFilmback.y() << " \n"
                << "tde4_lens_center_offset_x_cm " << vecLensCenterx << " \n"
                << "tde4_lens_center_offset_y_cm " << vecLensCentery << " \n"
                << "tde4_pixel_aspect " << commonPixelAspect << " \n"
                << "field_of_view_xa_unit 0.0000000 \n"
                << "field_of_view_xb_unit 1.0000000 \n"
                << "field_of_view_ya_unit 0.0000000 \n"
                << "field_of_view_yb_unit 1.0000000 \n"
                << "Distortion " << vecParams[0] << " \n"
                << "Anamorphic_Squeeze " << vecParams[1] << " \n"
                << "Curvature_X " << vecParams[2] << " \n"
                << "Curvature_Y " << vecParams[3] << " \n"
                << "Quartic_Distortion " << vecParams[4] << " \n"
                << "}\n";
            break;
        default:
            ALICEVISION_LOG_ERROR("Unsupported intrinsic type for conversion to Nuke LensDistortion node: " << EUNDISTORTION_enumToString(commonType));
            return false;
    }

    content = ss.str();
    if (commonType == EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4FISHEYE)
    {
        content = toNukeFisheyeGroup(content, vecFisheyeFocal, commonFilmback, vecLensCenterx, vecLensCentery, commonPixelAspect);
    }

    return true;
}

std::string toNuke(std::shared_ptr<camera::IntrinsicScaleOffsetDisto> intrinsic)
{
    std::stringstream ss;
    ss << std::setprecision(std::numeric_limits<double>::max_digits10);

    const double focalCm = intrinsic->getFocalLength() / 10.0;
    
    const auto undistortion = intrinsic->getUndistortion();    
    const std::vector<double> params = getNukeParameters(*undistortion);
    const auto& size = undistortion->getSize();
    const Vec2 offset = undistortion->getScaledOffset();
    const double pa = undistortion->getPixelAspectRatio();
    const Vec2 filmback = getFilmbackSizeCm(*intrinsic, *undistortion);
    const Vec2 lensCenterOffset = getLensCenterOffset(*undistortion, filmback.x(), filmback.y());

    switch (undistortion->getType())
    {
        case EUNDISTORTION::UNDISTORTION_RADIALK3:
            ss << "LensDistortion2 {" << "\n"
               << "\n"
               << " distortionModelPreset Custom" << "\n"
               << " distortionNumerator0 " << params[0] << "\n"
               << "\n"
               << " distortionNumerator1 " << params[1] << "\n"
               << " distortionNumerator2 " << params[2] << "\n"
               << " centre {" << offset[0] << " " << -offset[1] << "}" << "\n"
               << " output Undistort" << "\n"
               << " distortionScalingType Format" << "\n"
               << " distortionScalingFormat \"" << size(0) << " " << size(1) << " 0 0 " << size(0) << " " << size(1) << " 1 AV_undist_fmt \""
               << "\n"
               << "\n"
               << " distortionOrder {3 0}" << "\n"
               << " normalisationType Diagonal" << "\n"
               << " distortInFisheyeSpace false" << "\n"
               << "}"
               << "\n";
            break;
        case EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4:
        case EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4FISHEYE:
            ss  << "LD_3DE4_Anamorphic_Standard_Degree_4 {\n"
                << "direction undistort \n"
                << "tde4_focal_length_cm " << focalCm << " \n" 
                << "tde4_custom_focus_distance_cm 1.0 \n"
                << "tde4_filmback_width_cm " << filmback.x() << " \n"
                << "tde4_filmback_height_cm " << filmback.y() << " \n"
                << "tde4_lens_center_offset_x_cm " << lensCenterOffset.x() << " \n"
                << "tde4_lens_center_offset_y_cm " << lensCenterOffset.y() << " \n"
                << "tde4_pixel_aspect " << pa << " \n"
                << "field_of_view_xa_unit 0.0000000 \n"
                << "field_of_view_xb_unit 1.0000000 \n"
                << "field_of_view_ya_unit 0.0000000 \n"
                << "field_of_view_yb_unit 1.0000000 \n"
                << "Cx02_Degree_2 " << params[0] << " \n"
                << "Cy02_Degree_2 " << params[1] << " \n"
                << "Cx22_Degree_2 " << params[2] << " \n"
                << "Cy22_Degree_2 " << params[3] << " \n"
                << "Cx04_Degree_4 " << params[4] << " \n"
                << "Cy04_Degree_4 " << params[5] << " \n"
                << "Cx24_Degree_4 " << params[6] << " \n"
                << "Cy24_Degree_4 " << params[7] << " \n"
                << "Cx44_Degree_4 " << params[8] << " \n"
                << "Cy44_Degree_4 " << params[9] << " \n"
                << "Lens_Rotation " << params[10] << " \n"
                << "Squeeze_X " << params[11] << "\n"
                << "Squeeze_Y " << params[12] << "\n"
                << "}\n";
            break;
        case EUNDISTORTION::UNDISTORTION_3DERADIAL4:
            ss  << "LD_3DE4_Radial_Standard_Degree_4 {\n"
                << "direction undistort \n"
                << "tde4_focal_length_cm " << focalCm << " \n" 
                << "tde4_custom_focus_distance_cm 1.0 \n"
                << "tde4_filmback_width_cm " << filmback.x() << " \n"
                << "tde4_filmback_height_cm " << filmback.y() << " \n"
                << "tde4_lens_center_offset_x_cm " << lensCenterOffset.x() << " \n"
                << "tde4_lens_center_offset_y_cm " << lensCenterOffset.y() << " \n"
                << "tde4_pixel_aspect " << pa << " \n"
                << "field_of_view_xa_unit 0.0000000 \n"
                << "field_of_view_xb_unit 1.0000000 \n"
                << "field_of_view_ya_unit 0.0000000 \n"
                << "field_of_view_yb_unit 1.0000000 \n"
                << "Distortion_Degree_2 " << params[0] << " \n"
                << "U_Degree_2 " << params[1] << " \n"
                << "V_Degree_2 " << params[2] << " \n"
                << "Quartic_Distortion_Degree_4 " << params[3] << " \n"
                << "U_Degree_4 " << params[4] << " \n"
                << "V_Degree_4 " << params[5] << " \n"
                << "Phi_Cylindric_Direction " << params[6] << " \n"
                << "B_Cylindric_Bending " << params[7] << " \n"
                << "}\n";
            break;
        case EUNDISTORTION::UNDISTORTION_3DECLASSICLD:
            ss  << "LD_3DE_Classic_LD_Model {\n"
                << "direction undistort \n"
                << "tde4_focal_length_cm " << focalCm << " \n" 
                << "tde4_custom_focus_distance_cm 1.0 \n"
                << "tde4_filmback_width_cm " << filmback.x() << " \n"
                << "tde4_filmback_height_cm " << filmback.y() << " \n"
                << "tde4_lens_center_offset_x_cm " << lensCenterOffset.x() << " \n"
                << "tde4_lens_center_offset_y_cm " << lensCenterOffset.y() << " \n"
                << "tde4_pixel_aspect " << pa << " \n"
                << "field_of_view_xa_unit 0.0000000 \n"
                << "field_of_view_xb_unit 1.0000000 \n"
                << "field_of_view_ya_unit 0.0000000 \n"
                << "field_of_view_yb_unit 1.0000000 \n"
                << "Distortion " << params[0] << " \n"
                << "Anamorphic_Squeeze " << params[1] << " \n"
                << "Curvature_X " << params[2] << " \n"
                << "Curvature_Y " << params[3] << " \n"
                << "Quartic_Distortion " << params[4] << " \n"
                << "}\n";
            break;
        default:
            ALICEVISION_THROW_ERROR(
              "Unsupported intrinsic type for conversion to Nuke LensDistortion node: " << EUNDISTORTION_enumToString(undistortion->getType()));
    }

    if (undistortion->getType() == EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4FISHEYE)
    {
        return toNukeFisheyeGroup(ss.str(),
                                  utils::toStringFullPrecision(getFisheyeFocalCm(*undistortion, filmback.x())),
                                  filmback,
                                  utils::toStringFullPrecision(lensCenterOffset.x()),
                                  utils::toStringFullPrecision(lensCenterOffset.y()),
                                  pa);
    }

    return ss.str();
}

/**
 * Compute an STMap
 * @return the number of pixels whose mapped position is not finite (e.g. 3deanamorphic4fisheye beyond 90 degrees)
 */
std::size_t toSTMap(image::Image<image::RGBAfColor>& stmap,
                    std::shared_ptr<camera::IntrinsicScaleOffsetDisto> intrinsic,
                    bool distort,
                    const oiio::ROI& roi = oiio::ROI())
{
    int widthRoi = intrinsic->w();
    int heightRoi = intrinsic->h();
    int xOffset = 0;
    int yOffset = 0;
    if (roi.defined())
    {
        widthRoi = roi.width();
        heightRoi = roi.height();
        xOffset = roi.xbegin;
        yOffset = roi.ybegin;
    }

    stmap.resize(widthRoi, heightRoi, true, image::RGBAfColor(0.0f));

    std::size_t invalidCount = 0;

#pragma omp parallel for reduction(+ : invalidCount)
    for (int i = 0; i < heightRoi; ++i)
    {
        for (int j = 0; j < widthRoi; ++j)
        {
            const Vec2 pix((j + xOffset), (i + yOffset));

            const Vec2 disto_pix = distort ? intrinsic->getUndistortedPixel(pix) : intrinsic->getDistortedPixel(pix);
            if (!disto_pix.allFinite())
            {
                ++invalidCount;
            }

            stmap(i, j).b() = disto_pix[0] / (static_cast<float>(intrinsic->w()) - 1.0f);
            stmap(i, j).a() = (static_cast<float>(intrinsic->h()) - 1.0f - disto_pix[1]) / (static_cast<float>(intrinsic->h()) - 1.0f);
            stmap(i, j).r() = stmap(i, j).b();
            stmap(i, j).g() = stmap(i, j).a();
        }
    }

    return invalidCount;
}

/**
 * Write an STMap, or reject it with an error if some of its pixels have no mapped position
 * @return true if the STMap was written
 */
bool writeSTMap(const std::string& path, const image::Image<image::RGBAfColor>& stmap, std::size_t invalidCount)
{
    if (invalidCount > 0)
    {
        const double percent = 100.0 * static_cast<double>(invalidCount) / static_cast<double>(stmap.width() * stmap.height());
        ALICEVISION_LOG_ERROR("STMap " << path << " not written: " << invalidCount << " pixels (" << percent
                                       << "%) have no mapped position. The undistortion model is not defined on the whole frame "
                                          "(3deanamorphic4fisheye: beyond 90 degrees from the optical axis, the calibrated F is too "
                                          "short for this frame). Check the calibration.");
        return false;
    }

    image::writeImage(path, stmap, image::ImageWriteOptions().storageDataType(image::EStorageDataType::Float));
    return true;
}

int aliceVision_main(int argc, char* argv[])
{
    std::string sfmInputDataFilepath;
    std::string outputFilePath;
    bool exportLensGridsUndistorted = true;
    bool exportNukeNode = true;
    bool exportSTMaps = true;
    bool exportAnimatedNukeNode = true;

    // Command line parameters
    // clang-format off
    po::options_description requiredParams("Required parameters");
    requiredParams.add_options()
        ("input,i", po::value<std::string>(&sfmInputDataFilepath)->required(), 
         "SfMData file input.")
        ("output,o", po::value<std::string>(&outputFilePath)->required(), 
         "Output directory.");

    po::options_description optionalParams("Optional parameters");
    optionalParams.add_options()
        ("exportNukeNode", po::value<bool>(&exportNukeNode)->default_value(exportNukeNode),
         "Export Nuke node as FILE.nk.")
        ("exportAnimatedNukeNode", po::value<bool>(&exportAnimatedNukeNode)->default_value(exportAnimatedNukeNode),
         "Export Nuke node as FILE.nk.")
        ("exportSTMaps", po::value<bool>(&exportSTMaps)->default_value(exportSTMaps),
         "Export STMaps.")
        ("exportLensGridsUndistorted,e", po::value<bool>(&exportLensGridsUndistorted)->default_value(exportLensGridsUndistorted),
         "Export lens grids undistorted for validation.");
    // clang-format on

    CmdLine cmdline("AliceVision exportDistortion");
    cmdline.add(requiredParams);
    cmdline.add(optionalParams);

    if (!cmdline.execute(argc, argv))
    {
        return EXIT_FAILURE;
    }

    sfmData::SfMData sfmData;
    if (!sfmDataIO::load(sfmData, sfmInputDataFilepath, sfmDataIO::ESfMData(sfmDataIO::VIEWS | sfmDataIO::INTRINSICS)))
    {
        ALICEVISION_LOG_ERROR("The input SfMData file '" << sfmInputDataFilepath << "' cannot be read.");
        return EXIT_FAILURE;
    }

    if (exportAnimatedNukeNode)
    {
        //Map is indexed by a tuple of :
        //Undistortion type
        //sensor width
        //sensor height
        //image width
        //image height
        //Pixel aspect ratio
        //Desqueezed flag
        //Rig id
        //Rig sub pose id
        typedef std::tuple<camera::EUNDISTORTION, double, double, double, double, double, bool, IndexT, IndexT> Descriptor;

        //Group views by unique descriptor
        std::map<Descriptor, std::vector<sfmData::View::sptr>> viewsPerUndistortionType;
        for (const auto& [viewId, viewPtr] : sfmData.getViews())
        {
            IndexT idIntrinsic = viewPtr->getIntrinsicId();
            if (idIntrinsic == UndefinedIndexT)
            {
                continue;
            }

            const auto intrinsic = sfmData.getIntrinsicSharedPtr(idIntrinsic);
            const auto intrinsicDisto = std::dynamic_pointer_cast<IntrinsicScaleOffsetDisto>(intrinsic);
            if (!intrinsicDisto)
            {
                ALICEVISION_LOG_INFO("Intrinsic " << idIntrinsic << " has incorrect format");
                continue;
            }

            const auto undistortion = intrinsicDisto->getUndistortion();
            if (!undistortion)
            {
                ALICEVISION_LOG_INFO("Intrinsic " << idIntrinsic << " is not exported as it has no undistortion object.");
                continue;
            }

            const double sensorWidth = intrinsicDisto->sensorWidth();
            const double sensorHeight = intrinsicDisto->sensorHeight();
            const auto& size = undistortion->getSize();
            const double pa = undistortion->getPixelAspectRatio();

            Descriptor d = {undistortion->getType(), sensorWidth, sensorHeight, size.x(), size.y(), pa,
                            undistortion->isDesqueezed(), viewPtr->getRigId(), viewPtr->getSubPoseId()};
            viewsPerUndistortionType[d].push_back(viewPtr);
        }

        for (const auto & [desc, vec]: viewsPerUndistortionType)
        {
            std::string nukeNodeStr;

            if (!sequenceToNuke(nukeNodeStr, sfmData, vec))
            {
                continue;
            }

            const std::string typeName = camera::EUNDISTORTION_enumToString(std::get<0>(desc));

            ALICEVISION_LOG_INFO("Writing Nuke animated LensDistortion node for " << typeName);
            
            
            //Create a unique filename
            std::stringstream ss;
            ss << outputFilePath << "/animated_";
            ss << typeName << "_";
            ss << std::get<1>(desc) << "_";
            ss << std::get<2>(desc) << "_";
            ss << std::get<3>(desc) << "_";
            ss << std::get<4>(desc) << "_";
            ss << std::get<5>(desc);
            if (std::get<6>(desc))
            {
                ss << "_desqueezed";
            }
            if (std::get<7>(desc) != UndefinedIndexT)
            {
                ss << "_rig" << std::get<7>(desc) << "_" << std::get<8>(desc);
            }
            ss << ".nk";

            //Store file
            std::ofstream of(ss.str());
            of << nukeNodeStr;
            of.close();
        }
    }

    // False if an STMap was rejected: the other outputs are still written, then the program fails
    bool stmapsValid = true;

    for (const auto& [intrinsicId, intrinsicPtr] : sfmData.getIntrinsics())
    {
        ALICEVISION_LOG_INFO("Exporting distortion for intrinsic " << intrinsicId);

        const auto intrinsicDisto = std::dynamic_pointer_cast<IntrinsicScaleOffsetDisto>(intrinsicPtr);
        if (!intrinsicDisto)
        {
            ALICEVISION_LOG_INFO("Intrinsic " << intrinsicId << " has incorrect format");
            continue;
        }

        const auto undistortion = intrinsicDisto->getUndistortion();
        if (!undistortion)
        {
            ALICEVISION_LOG_INFO("Intrinsic " << intrinsicId << " is not exported as it has no undistortion object.");
            continue;
        }

        if (exportNukeNode)
        {
            ALICEVISION_LOG_INFO("Computing Nuke LensDistortion node");

            const std::string nukeNodeStr = toNuke(intrinsicDisto);

            ALICEVISION_LOG_INFO("Writing Nuke LensDistortion node in " << intrinsicId << ".nk");
            std::stringstream ss;
            ss << outputFilePath << "/nukeLensDistortion_" << intrinsicId << ".nk";
            std::ofstream of(ss.str());
            of << nukeNodeStr;
            of.close();
        }

        if (exportSTMaps)
        {
            ALICEVISION_LOG_INFO("Computing STMaps");

            image::Image<image::RGBAfColor> stmap_distort;
            const std::size_t invalidDistort = toSTMap(stmap_distort, intrinsicDisto, true);

            image::Image<image::RGBAfColor> stmap_undistort;
            const std::size_t invalidUndistort = toSTMap(stmap_undistort, intrinsicDisto, false);

            {
                ALICEVISION_LOG_INFO("Export distortion STMap: stmap_" << intrinsicId << "_distort.exr");
                std::stringstream ss;
                ss << outputFilePath << "/stmap_" << intrinsicId << "_distort.exr";
                stmapsValid &= writeSTMap(ss.str(), stmap_distort, invalidDistort);
            }

            {
                ALICEVISION_LOG_INFO("Export undistortion STMap: stmap_" << intrinsicId << "_undistort.exr");
                std::stringstream ss;
                ss << outputFilePath << "/stmap_" << intrinsicId << "_undistort.exr";
                stmapsValid &= writeSTMap(ss.str(), stmap_undistort, invalidUndistort);
            }
        }

        if (exportLensGridsUndistorted)
        {
            for (const auto& pv : sfmData.getViews())
            {
                if (pv.second->getIntrinsicId() == intrinsicId)
                {
                    // Read image
                    image::Image<image::RGBfColor> image;
                    std::string path = pv.second->getImageInfo()->getImagePath();
                    image::readImage(path, image, image::EImageColorSpace::LINEAR);
                    oiio::ParamValueList metadata = image::readImageMetadata(path);

                    // Undistort
                    image::Image<image::RGBfColor> image_ud;
                    camera::UndistortImage(image, intrinsicPtr.get(), image_ud, image::FBLACK, false);

                    // Save undistorted
                    std::stringstream ss;
                    ss << outputFilePath << "/lensgrid_" << pv.first << "_undistort.exr";
                    ALICEVISION_LOG_INFO("Export lens grid undistorted (Source image: " << path << ", Undistorted image: " << ss.str() << ").");
                    image::writeImage(ss.str(), image_ud, image::ImageWriteOptions(), metadata);
                }
            }
        }
    }

    if (!stmapsValid)
    {
        ALICEVISION_LOG_ERROR("Some STMaps were rejected (see above).");
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
