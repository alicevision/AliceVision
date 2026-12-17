// This file is part of the AliceVision project.
// Copyright (c) 2017 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/sfmData/SfMData.hpp>
#include <aliceVision/sfmDataIO/sfmDataIO.hpp>
#include <aliceVision/sfm/utils/alignment.hpp>
#include <aliceVision/sfm/utils/preprocess.hpp>
#include <aliceVision/sfm/pipeline/regionsIO.hpp>
#include <aliceVision/system/Logger.hpp>
#include <aliceVision/cmdline/cmdline.hpp>
#include <aliceVision/system/main.hpp>
#include <aliceVision/track/TracksHandler.hpp>
#include <aliceVision/geometry/Pose3.hpp>
#include <aliceVision/mesh/MeshIntersection.hpp>
#include <aliceVision/sfm/pipeline/expanding/ExpansionProcess.hpp>
#include <aliceVision/config.hpp>
#include <fstream>

#include <boost/program_options.hpp>
#include <boost/json.hpp>

#include <iomanip>
#include <string>
#include <sstream>
#include <random>
#include <vector>
#include <fstream>






// These constants define the current software version.
// They must be updated when the command line is changed.
#define ALICEVISION_SOFTWARE_VERSION_MAJOR 3
#define ALICEVISION_SOFTWARE_VERSION_MINOR 4

using namespace aliceVision;

namespace po = boost::program_options;

namespace {

/**
 * @brief Alignment method enum
 */
enum class EAlignmentMethod : unsigned char
{
    TRANSFORMATION = 0,
    MANUAL,
    AUTO,
    AUTO_FROM_CAMERAS,
    AUTO_FROM_CAMERAS_X_AXIS,
    AUTO_FROM_LANDMARKS,
    FROM_SINGLE_CAMERA,
    FROM_CENTER_CAMERA,
    FROM_MARKERS,
    FROM_MARKERS_SIZE,
    FROM_MARKERS_DISTANCES,
    FROM_GPS,
    FROM_LINEUP,
    ALIGN_GROUND,
    FROM_DEPTHMAPS
};

/**
 * @brief Convert an EAlignmentMethod enum to its corresponding string
 * @param[in] alignmentMethod The given EAlignmentMethod enum
 * @return string
 */
std::string EAlignmentMethod_enumToString(EAlignmentMethod alignmentMethod)
{
    switch (alignmentMethod)
    {
        case EAlignmentMethod::TRANSFORMATION:
            return "transformation";
        case EAlignmentMethod::MANUAL:
            return "manual";
        case EAlignmentMethod::AUTO:
            return "auto";
        case EAlignmentMethod::AUTO_FROM_CAMERAS:
            return "auto_from_cameras";
        case EAlignmentMethod::AUTO_FROM_CAMERAS_X_AXIS:
            return "auto_from_cameras_x_axis";
        case EAlignmentMethod::AUTO_FROM_LANDMARKS:
            return "auto_from_landmarks";
        case EAlignmentMethod::FROM_SINGLE_CAMERA:
            return "from_single_camera";
        case EAlignmentMethod::FROM_CENTER_CAMERA:
            return "from_center_camera";
        case EAlignmentMethod::FROM_MARKERS:
            return "from_markers";
        case EAlignmentMethod::FROM_MARKERS_SIZE:
            return "from_markers_size";
        case EAlignmentMethod::FROM_MARKERS_DISTANCES:
            return "from_markers_distances";
        case EAlignmentMethod::FROM_GPS:
            return "from_gps";
        case EAlignmentMethod::FROM_LINEUP:
            return "from_lineup";
        case EAlignmentMethod::ALIGN_GROUND:
            return "align_ground";
        case EAlignmentMethod::FROM_DEPTHMAPS:
            return "from_depthmaps";
    }
    throw std::out_of_range("Invalid EAlignmentMethod enum");
}

/**
 * @brief Convert a string to its corresponding EAlignmentMethod enum
 * @param[in] alignmentMethod The given string
 * @return EAlignmentMethod enum
 */
EAlignmentMethod EAlignmentMethod_stringToEnum(const std::string& alignmentMethod)
{
    std::string method = alignmentMethod;
    std::transform(method.begin(), method.end(), method.begin(), ::tolower);  // tolower

    if (method == "transformation")
        return EAlignmentMethod::TRANSFORMATION;
    if (method == "manual")
        return EAlignmentMethod::MANUAL;
    if (method == "auto")
        return EAlignmentMethod::AUTO;
    if (method == "auto_from_cameras")
        return EAlignmentMethod::AUTO_FROM_CAMERAS;
    if (method == "auto_from_cameras_x_axis")
        return EAlignmentMethod::AUTO_FROM_CAMERAS_X_AXIS;
    if (method == "auto_from_landmarks")
        return EAlignmentMethod::AUTO_FROM_LANDMARKS;
    if (method == "from_single_camera")
        return EAlignmentMethod::FROM_SINGLE_CAMERA;
    if (method == "from_center_camera")
        return EAlignmentMethod::FROM_CENTER_CAMERA;
    if (method == "from_markers")
        return EAlignmentMethod::FROM_MARKERS;
    if (method == "from_markers_size")
        return EAlignmentMethod::FROM_MARKERS_SIZE;
    if (method == "from_markers_distances")
        return EAlignmentMethod::FROM_MARKERS_DISTANCES;
    if (method == "from_gps")
        return EAlignmentMethod::FROM_GPS;
    if (method == "from_lineup")
        return EAlignmentMethod::FROM_LINEUP;
    if (method == "align_ground")
        return EAlignmentMethod::ALIGN_GROUND;
    if (method == "from_depthmaps")
        return EAlignmentMethod::FROM_DEPTHMAPS;
    throw std::out_of_range("Invalid SfM alignment method : " + alignmentMethod);
}

inline std::istream& operator>>(std::istream& in, EAlignmentMethod& alignment)
{
    std::string token(std::istreambuf_iterator<char>(in), {});
    alignment = EAlignmentMethod_stringToEnum(token);
    return in;
}

inline std::ostream& operator<<(std::ostream& os, EAlignmentMethod e) { return os << EAlignmentMethod_enumToString(e); }

static bool parseAlignScale(const std::string& alignScale, double& S, Mat3& R, Vec3& t)
{
    double rx, ry, rz, rr;

    {
        char delim[4];
        std::istringstream iss(alignScale);
        if (!(iss >> rx >> delim[0] >> ry >> delim[1] >> rz >> delim[2] >> rr >> delim[3] >> S))
            return false;
        if (delim[0] != ',' || delim[1] != ',' || delim[2] != ';' || delim[3] != ';')
            return false;
    }

    auto q = Eigen::Quaterniond::FromTwoVectors(Vec3(rx, ry, rz), Vec3::UnitY());
    auto r = Eigen::AngleAxisd(rr * M_PI / 180, Vec3::UnitY());

    R = r * q.toRotationMatrix();
    t = Vec3::Zero();

    return true;
}

static void parseManualTransform(const std::string& manualTransform, double& S, Mat3& R, Vec3& t)
{
    // Parse the string
    std::vector<std::string> dataStr;
    boost::split(dataStr, manualTransform, boost::is_any_of(","));
    if (dataStr.size() != 7)
    {
        throw std::runtime_error("Invalid number of values for manual transformation with ZXY Euler: tx,ty,tz,rx,ry,rz,s.");
    }

    std::vector<double> data;
    data.reserve(7);
    for (const std::string& elt : dataStr)
    {
        data.push_back(boost::lexical_cast<double>(elt));
    }

    // Assignments
    t << data[0], data[1], data[2];  // Assign Translation
    S = data[6];                     // Assign Scale

    Vec3 eulerAngles(data[3], data[4], data[5]);  // Temporary eulerAngles vector

    // Compute the rotation matrix from quaternion made with Euler angles in that order: ZXY (same as Qt algorithm)
    Mat3 rotateMat = Mat3::Identity();
    {
        double pitch = eulerAngles.x() * M_PI / 180;
        double yaw = eulerAngles.y() * M_PI / 180;
        double roll = eulerAngles.z() * M_PI / 180;

        pitch *= 0.5;
        yaw *= 0.5;
        roll *= 0.5;

        const double cy = std::cos(yaw);
        const double sy = std::sin(yaw);
        const double cr = std::cos(roll);
        const double sr = std::sin(roll);
        const double cp = std::cos(pitch);
        const double sp = std::sin(pitch);
        const double cycr = cy * cr;
        const double sysr = sy * sr;

        const double w = cycr * cp + sysr * sp;
        const double x = cycr * sp + sysr * cp;
        const double y = sy * cr * cp - cy * sr * sp;
        const double z = cy * sr * cp - sy * cr * sp;

        Eigen::Quaterniond quaternion(w, x, y, z);
        rotateMat = quaternion.matrix();
    }
    R = rotateMat;  // Assign Rotation

    Eigen::Matrix3d M = Eigen::Matrix3d::Identity();
    M(1, 1) = -1;
    M(2, 2) = -1;

    R = M * R * M;
    t = M * t;
}

}  // namespace

IndexT getReferenceViewId(const sfmData::SfMData& sfmData, const std::string& transform)
{
    IndexT refViewId;
    try
    {
        refViewId = sfm::getViewIdFromExpression(sfmData, transform);
        if (!sfmData.isPoseAndIntrinsicDefined(refViewId))
        {
            return UndefinedIndexT;
        }
    }
    catch (...)
    {
        refViewId = UndefinedIndexT;
    }

    // Default to select the view given timestamp
    if (refViewId == UndefinedIndexT)
    {
        // Sort views with poses per timestamps
        std::vector<std::pair<int64_t, IndexT>> sorted_views;
        for (auto v : sfmData.getViews())
        {
            if (!sfmData.isPoseAndIntrinsicDefined(v.first))
            {
                continue;
            }

            int64_t t = v.second->getImage().getMetadataDateTimestamp();
            sorted_views.push_back(std::make_pair(t, v.first));
        }
        std::sort(sorted_views.begin(), sorted_views.end());

        if (sorted_views.size() == 0)
        {
            return UndefinedIndexT;
        }

        // Get the view which was taken at the middle of the sequence
        int median = sorted_views.size() / 2;
        refViewId = sorted_views[sorted_views.size() - 1].second;
    }

    return refViewId;
}

bool getPoseFromJson(const std::string & lineUpFilename, Eigen::Matrix4d & T, IndexT & frameId)
{
    std::ifstream inputfile(lineUpFilename);
    if (!inputfile.is_open())
    {
        return false;
    }

    std::stringstream buffer;
    buffer << inputfile.rdbuf();
    boost::json::value jv = boost::json::parse(buffer.str());

    const boost::json::object& obj = jv.as_object();

    //Reading information from lineup
    const double rx = degreeToRadian(boost::json::value_to<double>(obj.at("rx")));
    const double ry = degreeToRadian(boost::json::value_to<double>(obj.at("ry")));
    const double rz = degreeToRadian(boost::json::value_to<double>(obj.at("rz")));
    const double tx = boost::json::value_to<double>(obj.at("tx"));
    const double ty = boost::json::value_to<double>(obj.at("ty"));
    const double tz = boost::json::value_to<double>(obj.at("tz"));
    
    frameId = boost::json::value_to<IndexT>(obj.at("frame_no"));

    Eigen::AngleAxisd Rx(rx, Eigen::Vector3d::UnitX());
    Eigen::AngleAxisd Ry(ry, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd Rz(rz, Eigen::Vector3d::UnitZ());

    Eigen::Matrix3d R = Ry.toRotationMatrix() * Rx.toRotationMatrix() * Rz.toRotationMatrix();   

    Eigen::Vector3d t;
    t.x() = tx;
    t.y() = ty;
    t.z() = tz;

    T = Eigen::Matrix4d::Identity();
    T.block<3, 3>(0, 0) = R;
    T.block<3, 1>(0, 3) = t;

    return true;
}

bool computeNewScaleFromDepths(const std::string & tracksFilename, sfmData::SfMData& sfmData, double & S)
{
    // Load tracks
    ALICEVISION_LOG_INFO("Load tracks");
    track::TracksHandler tracksHandler;
    if (!tracksHandler.load(tracksFilename, sfmData.getValidViews()))
    {
        ALICEVISION_LOG_ERROR("The input tracks file '" + tracksFilename + "' cannot be read.");
        return false;
    }

    sfm::ExpansionProcess::remapExistingLandmarks(sfmData, tracksHandler);

    const track::TracksMap & tracks = tracksHandler.getAllTracks();

    std::vector<double> ratios;
    for (const auto & [lid, landmark] : sfmData.getLandmarks())
    {
        const track::Track & track = tracks.at(lid);

        for (const auto & [viewId, observation] : landmark.getObservations())
        {
            const sfmData::View & v = sfmData.getView(viewId);
            const sfmData::CameraPose cp = sfmData.getPose(v);

            Vec3 pt = cp.getTransform()(landmark.getX());
            if (pt.z() < 1e-12)
            {
                continue;
            }

            double fz = track.featPerView.at(viewId).depth;
            if (fz < 1e-12)
            {
                continue;
            }
            
            //Ratio between the depth from sfm, and the depth from depthmap
            double ratio = fz / pt.z();
            ratios.push_back(ratio);
        }
    }

    if (ratios.size() == 0)
    {
        return false;
    }

    // Compute median
    const auto medianIterator = ratios.begin() + ratios.size() / 2 - 1;
    std::nth_element(ratios.begin(), medianIterator, ratios.end());
    S = *medianIterator;

    return true;
}


bool parseLineUp(const std::string & lineUpFilename, const std::string & tracksFilename, const std::string & objectFilename, sfmData::SfMData& sfmData, std::mt19937 & randomNumberGenerator, double & S, Eigen::Matrix3d &  R, Eigen::Vector3d & t)
{
    // Load new pose from file and the lined up frame id
    IndexT frameId = UndefinedIndexT;
    Eigen::Matrix4d inputTransform;
    if (!getPoseFromJson(lineUpFilename, inputTransform, frameId))
    {
        return false;
    }

    //Find in the sfmData the view with the given frame id
    IndexT viewId = UndefinedIndexT;
    IndexT poseId = UndefinedIndexT;
    IndexT intrinsicId = UndefinedIndexT;
    for (const auto & pv : sfmData.getViews())
    {
        if (pv.second->getFrameId() == frameId)
        {
            viewId = pv.first;
            intrinsicId = pv.second->getIntrinsicId();
            poseId = pv.second->getPoseId();
        }
    }

    // Make sure some view has been found
    if (viewId == UndefinedIndexT)
    {
        ALICEVISION_LOG_INFO("Frame Number not found amongst views");
        return false;
    }

    // Make sure the associated view has both pose and intrinsics calibrated
    if (!sfmData.isPoseAndIntrinsicDefined(viewId))
    {
        ALICEVISION_LOG_INFO("View has not been reconstructed, can't lineup");
        return false;
    }

    // Load tracks
    ALICEVISION_LOG_INFO("Load tracks");
    track::TracksHandler tracksHandler;
    if (!tracksHandler.load(tracksFilename, sfmData.getValidViews()))
    {
        ALICEVISION_LOG_ERROR("The input tracks file '" + tracksFilename + "' cannot be read.");
        return false;
    }

    //Get all tracks for lineup view
    const auto & tpv = tracksHandler.getTracksPerView();
    const auto & tracks = tracksHandler.getAllTracks();
    const auto & trackRefs = tpv.at(viewId);

    //Make sure landmarks are correctly identified
    sfm::remapLandmarkIdsToTrackIds(sfmData, tracks);

    //Retrieve camera intrinsics
    const auto & intrinsic = sfmData.getIntrinsics().at(intrinsicId);
    
    //Get transform in av coordinates
    Eigen::Matrix4d aliceTinput = Eigen::Matrix4d::Identity();
    aliceTinput(1, 1) = -1;
    aliceTinput(1, 2) = 0;
    aliceTinput(2, 1) = 0;
    aliceTinput(2, 2) = -1;

    const Eigen::Matrix4d newworld_T_frame = aliceTinput * inputTransform * aliceTinput.inverse();
    const Eigen::Matrix4d frame_T_newworld = newworld_T_frame.inverse();

    auto & landmarks = sfmData.getLandmarks();    

    mesh::MeshIntersection meshIntersection;
    if (!meshIntersection.initialize(objectFilename))
    {
        return false;
    }

    meshIntersection.setPose(frame_T_newworld);

    // Keep only tracks with reconstructed landmark observed in lineup view
    std::vector<Vec3> landmarkCoordinates;
    std::vector<Vec3> meshCoordinates;
    for (auto trackId: trackRefs)
    {
        if (landmarks.find(trackId) == landmarks.end())
        {
            continue;
        }

        auto & l = landmarks.at(trackId);
        if (l.getObservations().find(viewId) == l.getObservations().end())
        {
            continue;
        }

        const auto & track = tracks.at(trackId);
        const auto & trackitem = track.featPerView.at(viewId);
        const Vec2 & imageCoords = trackitem.coords;

        Vec3 pt3d;
        if (!meshIntersection.pickPoint(pt3d, *intrinsic, imageCoords))
        {
            continue;
        }

        landmarkCoordinates.push_back(landmarks.at(trackId).getX());
        meshCoordinates.push_back(pt3d);
    }


    if (!sfm::computeSimilarityFromPairs(landmarkCoordinates, meshCoordinates, randomNumberGenerator, &S, &R, &t))
    {
        return false;
    }

    return true;
}

/**
 * @brief Get the describer type of the markers to use, among the ones selected by the user.
 * @param[in] sfmData The scene
 * @param[in] landmarksDescriberTypesName The describer types selected by the user
 * @param[out] out_descType The describer type of the markers
 * @return false if the selection does not contain exactly one describer type of markers used in the scene
 */
bool getMarkersDescType(const sfmData::SfMData& sfmData, const std::string& landmarksDescriberTypesName, feature::EImageDescriberType& out_descType)
{
    std::vector<feature::EImageDescriberType> markersDescTypes = {
#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_CCTAG)
        feature::EImageDescriberType::CCTAG3,
        feature::EImageDescriberType::CCTAG4,
#endif
#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_APRILTAG)
        feature::EImageDescriberType::APRILTAG16H5,
#endif
    };
    std::set<feature::EImageDescriberType> usedDescTypes = sfmData.getLandmarkDescTypes();

    std::vector<feature::EImageDescriberType> usedMarkersDescTypes;
    std::set_intersection(
      usedDescTypes.begin(), usedDescTypes.end(), markersDescTypes.begin(), markersDescTypes.end(), std::back_inserter(usedMarkersDescTypes));
    std::vector<feature::EImageDescriberType> inDescTypes = feature::EImageDescriberType_stringToEnums(landmarksDescriberTypesName);

    std::vector<feature::EImageDescriberType> vDescTypes;
    std::set_intersection(
      usedMarkersDescTypes.begin(), usedMarkersDescTypes.end(), inDescTypes.begin(), inDescTypes.end(), std::back_inserter(vDescTypes));
    if (vDescTypes.size() != 1)
    {
        ALICEVISION_LOG_ERROR("Alignment from markers: Invalid number of image describer types: " << vDescTypes.size());
        for (auto d : vDescTypes)
        {
            ALICEVISION_LOG_ERROR(" - " << feature::EImageDescriberType_enumToString(d));
        }
        ALICEVISION_LOG_ERROR("Select the describer type of the markers with --landmarksDescriberTypes.");
        return false;
    }
    out_descType = vDescTypes.front();
    return true;
}

/**
 * @brief Retrieve the 3D position of the markers reconstructed in the scene, identified from their descriptors.
 * @param[in] sfmData The scene
 * @param[in] featuresFolders The folders containing the extracted features, in addition to the ones of the scene
 * @param[in] descType The describer type of the markers
 * @param[out] out_markersPositions The 3D position per marker ID
 * @return false if the descriptors of the markers cannot be loaded
 */
bool loadMarkersPositions(const sfmData::SfMData& sfmData,
                          const std::vector<std::string>& featuresFolders,
                          feature::EImageDescriberType descType,
                          std::map<int, Vec3>& out_markersPositions)
{
    // Only the views observing markers are needed
    std::set<IndexT> viewIds;
    for (const auto& [landmarkId, landmark] : sfmData.getLandmarks())
    {
        if (landmark.getDescType() != descType)
            continue;
        for (const auto& [viewId, observation] : landmark.getObservations())
            viewIds.insert(viewId);
    }
    if (viewIds.empty())
    {
        ALICEVISION_LOG_ERROR("No landmark with observations for the describer type '" << feature::EImageDescriberType_enumToString(descType)
                                                                                       << "'.");
        return false;
    }

    if (featuresFolders.empty() && sfmData.getFeaturesFolders().empty())
    {
        ALICEVISION_LOG_ERROR("The SfMData does not contain the features folders: set them with --featuresFolders.");
        return false;
    }

    feature::RegionsPerView regionsPerView;
    if (!sfm::loadRegionsPerView(regionsPerView, sfmData, featuresFolders, {descType}, viewIds))
    {
        ALICEVISION_LOG_ERROR("Failed to load the features of the markers, check the features folders (--featuresFolders).");
        return false;
    }

    out_markersPositions = sfm::getMarkersPositions(sfmData, regionsPerView, descType);
    ALICEVISION_LOG_INFO(out_markersPositions.size() << " markers points found in the scene.");
    return true;
}

int aliceVision_main(int argc, char** argv)
{
    // command-line parameters
    std::string sfmDataFilename;
    std::string outSfMDataFilename;
    EAlignmentMethod alignmentMethod = EAlignmentMethod::AUTO_FROM_CAMERAS;

    // user optional parameters
    std::string transform;
    std::string landmarksDescriberTypesName;
    double userScale = 1;
    bool applyScale = true;
    bool applyRotation = true;
    bool applyTranslation = true;
    std::vector<sfm::MarkerWithCoord> markers;
    double markerSize = 0.0;
    std::vector<sfm::MarkerDistance> markersDistances;
    std::vector<std::string> featuresFolders;
    std::string outputViewsAndPosesFilepath;

    std::string manualTransform;
    std::string lineUpFilename = "";
    std::string tracksFilename = "";
    int randomSeed = std::mt19937::default_seed;
    std::string objectFilename = "";

    // clang-format off
    po::options_description requiredParams("Required parameters");
    requiredParams.add_options()
        ("input,i", po::value<std::string>(&sfmDataFilename)->required(),
         "SfMData file to align.")
        ("output,o", po::value<std::string>(&outSfMDataFilename)->required(),
         "Output SfMData scene.");

    po::options_description optionalParams("Optional parameters");
    optionalParams.add_options()
        ("method", po::value<EAlignmentMethod>(&alignmentMethod)->default_value(alignmentMethod),
         "Transform Method:\n"
         "\t- transformation: Apply a given transformation.\n"
         "\t- manual: Apply the gizmo transformation.\n"
         "\t- auto: Determines scene orientation from the cameras' X axis, auto-scaling from GPS information if available, and defines ground level from the point cloud.\n"
         "\t- auto_from_cameras: Defines coordinate system from cameras.\n"
         "\t- auto_from_cameras_x_axis: Determines scene orientation from the cameras' X axis.\n"
         "\t- auto_from_landmarks: Defines coordinate system from landmarks.\n"
         "\t- from_single_camera: Refines the coordinate system from the camera specified by --tranformation.\n"
         "\t- from_markers: Refines the coordinate system from markers specified by --markers.\n"
         "\t- from_markers_size: Scale the scene from the size of the AprilTag markers specified by --markerSize.\n"
         "\t- from_markers_distances: Scale the scene from the distances between markers specified by --markersDistances.\n"
         "\t- from_gps: Redefines coordinate system from GPS metadata.\n"
         "\t- align_ground: defines ground level from the point cloud density. It assumes that the scene is oriented.\n"
         "\t- from_depthmaps: Scale given injected depthmaps.\n")
        ("transformation", po::value<std::string>(&transform)->default_value(transform),
         "Required only for 'transformation' and 'single camera' methods:\n"
         "Transformation: Align [X,Y,Z] to +Y-axis, rotate around Y by R deg, scale by S; syntax: X,Y,Z;R;S.\n"
         "Single camera: camera UID or image filename.")
        ("manualTransform", po::value<std::string>(&manualTransform),
         "Translation, rotation and scale defined with the manual mode.")
        ("landmarksDescriberTypes,d", po::value<std::string>(&landmarksDescriberTypesName)->default_value(landmarksDescriberTypesName),
         ("Optional for 'landmarks' method:\n"
         "Image describer types used to compute the mean of the point cloud.\n"
         "Use all of them if empty\n" + feature::EImageDescriberType_informations()).c_str())
        ("scale", po::value<double>(&userScale)->default_value(userScale),
         "Additional scale to apply.")
        ("applyScale", po::value<bool>(&applyScale)->default_value(applyScale),
         "Apply scale transformation.")
        ("applyRotation", po::value<bool>(&applyRotation)->default_value(applyRotation),
         "Apply rotation transformation.")
        ("applyTranslation", po::value<bool>(&applyTranslation)->default_value(applyTranslation),
         "Apply translation transformation.")
        ("markers", po::value<std::vector<sfm::MarkerWithCoord>>(&markers)->multitoken(),
         "Markers ID and target coordinates 'ID:x,y,z'.")
        ("markerSize", po::value<double>(&markerSize)->default_value(markerSize),
         "Required only for the 'from_markers_size' method:\n"
         "Real length of the side of the AprilTag markers (side of the black square). "
         "The scene is scaled to the unit of this length.")
        ("markersDistances", po::value<std::vector<sfm::MarkerDistance>>(&markersDistances)->multitoken(),
         "Required only for the 'from_markers_distances' method:\n"
         "Real distances between pairs of markers 'IDA:IDB:distance'. "
         "The scene is scaled to the unit of these distances.")
        ("featuresFolders,f", po::value<std::vector<std::string>>(&featuresFolders)->multitoken(),
         "Path to folder(s) containing the extracted features, used by the 'from_markers_size' and "
         "'from_markers_distances' methods to identify the markers. "
         "Optional if the SfMData already contains the features folders.")
        ("lineUp", po::value<std::string>(&lineUpFilename)->default_value(lineUpFilename),
         "LineUp file used as information.")
        ("tracksFile", po::value<std::string>(&tracksFilename)->default_value(tracksFilename),
         "tracks file used as information for lineup.")
        ("objectFile", po::value<std::string>(&objectFilename)->default_value(objectFilename),
         "object file used as information for lineup.")
        ("outputViewsAndPoses", po::value<std::string>(&outputViewsAndPosesFilepath),
         "Path of the output SfMData file.")
        ("randomSeed", po::value<int>(&randomSeed)->default_value(randomSeed),
         "This seed value will generate a sequence using a linear random generator. Set -1 to use a random seed.");
    // clang-format on

    CmdLine cmdline("AliceVision sfmTransform");
    cmdline.add(requiredParams);
    cmdline.add(optionalParams);
    if (!cmdline.execute(argc, argv))
    {
        return EXIT_FAILURE;
    }

    std::mt19937 randomNumberGenerator(randomSeed == -1 ? std::random_device()() : randomSeed);

    if (alignmentMethod == EAlignmentMethod::FROM_MARKERS && markers.empty())
    {
        ALICEVISION_LOG_ERROR("Missing --markers option");
        return EXIT_FAILURE;
    }

    if (alignmentMethod == EAlignmentMethod::FROM_MARKERS_SIZE && markerSize <= 0.0)
    {
        ALICEVISION_LOG_ERROR("Missing --markerSize option");
        return EXIT_FAILURE;
    }

    if (alignmentMethod == EAlignmentMethod::FROM_MARKERS_DISTANCES && markersDistances.empty())
    {
        ALICEVISION_LOG_ERROR("Missing --markersDistances option");
        return EXIT_FAILURE;
    }

    // Load input scene
    sfmData::SfMData sfmData;
    if (!sfmDataIO::load(sfmData, sfmDataFilename, sfmDataIO::ESfMData::ALL))
    {
        ALICEVISION_LOG_ERROR("The input SfMData file '" << sfmDataFilename << "' cannot be read");
        return EXIT_FAILURE;
    }

    // Check that at least one view has a defined pose
    int count = 0;
    for (const auto p : sfmData.getViews())
    {
        if (sfmData.isPoseAndIntrinsicDefined(p.first))
        {
            count++;
        }
    }

    if (count == 0)
    {
        ALICEVISION_LOG_ERROR("The input SfMData file '" << sfmDataFilename << "' has no valid views with estimated poses");
        return EXIT_FAILURE;
    }

    double S = 1.0;
    Mat3 R = Mat3::Identity();
    Vec3 t = Vec3::Zero();

    switch (alignmentMethod)
    {
        case EAlignmentMethod::TRANSFORMATION:
        {
            if (transform.empty())
            {
                ALICEVISION_LOG_WARNING("No transformation option set, so the transform will be identity.");
            }
            else
            {
                if (!parseAlignScale(transform, S, R, t))
                {
                    ALICEVISION_LOG_ERROR("Failed to parse align/scale argument");
                    return EXIT_FAILURE;
                }
            }
        }
        break;

        case EAlignmentMethod::MANUAL:
        {
            if (manualTransform.empty())
                ALICEVISION_LOG_WARNING("No manualTransform option set, so the transform will be identity.");
            else
                parseManualTransform(manualTransform, S, R, t);
        }
        break;

        case EAlignmentMethod::AUTO_FROM_CAMERAS:
            sfm::computeNewCoordinateSystemFromCameras(sfmData, S, R, t);
            break;

        case EAlignmentMethod::AUTO:
        {
            sfm::computeNewCoordinateSystemAuto(sfmData, S, R, t);
        }
        break;

        case EAlignmentMethod::AUTO_FROM_CAMERAS_X_AXIS:
        {
            // Align with x axis
            sfm::computeNewCoordinateSystemFromCamerasXAxis(sfmData, S, R, t);

            const IndexT refViewId = getReferenceViewId(sfmData, transform);

            const Eigen::Matrix3d ref_R_world = sfmData.getPose(sfmData.getView(refViewId)).getTransform().rotation();

            // Apply x axis alignment before doing the y alignment
            const Eigen::Matrix3d refcam_R_updatedWorld = ref_R_world * R.transpose();

            Eigen::Matrix3d zeroX_R_world;
            sfm::getRotationNullifyX(zeroX_R_world, refcam_R_updatedWorld);
            R = zeroX_R_world * R;
        }
        break;

        case EAlignmentMethod::AUTO_FROM_LANDMARKS:
            sfm::computeNewCoordinateSystemFromLandmarks(sfmData, feature::EImageDescriberType_stringToEnums(landmarksDescriberTypesName), S, R, t);
            break;

        case EAlignmentMethod::FROM_SINGLE_CAMERA:
            if (transform.empty())
            {
                ALICEVISION_LOG_WARNING("No transformation option set, so the transform will be identity.");
            }
            else
            {
                const IndexT viewId = sfm::getViewIdFromExpression(sfmData, transform);
                sfm::computeNewCoordinateSystemFromSingleCamera(sfmData, viewId, S, R, t);
            }
            break;

        case EAlignmentMethod::FROM_CENTER_CAMERA:
        {
            const IndexT centerViewId = sfm::getCenterCameraView(sfmData);
            sfm::computeNewCoordinateSystemFromSingleCamera(sfmData, centerViewId, S, R, t);
            break;
        }

        case EAlignmentMethod::FROM_MARKERS:
        {
            feature::EImageDescriberType markersDescType;
            if (!getMarkersDescType(sfmData, landmarksDescriberTypesName, markersDescType))
            {
                return EXIT_FAILURE;
            }
            const bool success = sfm::computeNewCoordinateSystemFromSpecificMarkers(sfmData, markersDescType, markers, applyScale, S, R, t);
            if (!success)
            {
                ALICEVISION_LOG_ERROR("Failed to find a valid transformation for these " << markers.size() << " markers.");
                return EXIT_FAILURE;
            }
            break;
        }
        case EAlignmentMethod::FROM_MARKERS_SIZE:
        {
#if ALICEVISION_IS_DEFINED(ALICEVISION_HAVE_APRILTAG)
            std::map<int, Vec3> markersPositions;
            if (!loadMarkersPositions(sfmData, featuresFolders, feature::EImageDescriberType::APRILTAG16H5, markersPositions) ||
                !sfm::computeScaleFromMarkersSize(markersPositions, markerSize, S))
            {
                ALICEVISION_LOG_ERROR("Failed to compute the scale from the size of the markers.");
                return EXIT_FAILURE;
            }
            break;
#else
            ALICEVISION_LOG_ERROR("The method 'from_markers_size' requires AliceVision to be built with AprilTag.");
            return EXIT_FAILURE;
#endif
        }
        case EAlignmentMethod::FROM_MARKERS_DISTANCES:
        {
            feature::EImageDescriberType markersDescType;
            if (!getMarkersDescType(sfmData, landmarksDescriberTypesName, markersDescType))
            {
                return EXIT_FAILURE;
            }
            std::map<int, Vec3> markersPositions;
            if (!loadMarkersPositions(sfmData, featuresFolders, markersDescType, markersPositions) ||
                !sfm::computeScaleFromMarkersDistances(markersPositions, markersDistances, S))
            {
                ALICEVISION_LOG_ERROR("Failed to compute the scale from the distances between markers.");
                return EXIT_FAILURE;
            }
            break;
        }
        case EAlignmentMethod::FROM_GPS:
        {
            if (!sfm::computeNewCoordinateSystemFromGpsData(sfmData, randomNumberGenerator, S, R, t))
            {
                ALICEVISION_LOG_ERROR("Failed to find a valid transformation from the GPS metadata.");
                return EXIT_FAILURE;
            }
            break;
        }
        case EAlignmentMethod::FROM_LINEUP:
        {
            if (!parseLineUp(lineUpFilename, tracksFilename, objectFilename, sfmData, randomNumberGenerator, S, R, t))
            {
                ALICEVISION_LOG_ERROR("Failed to use given lineup");
                return EXIT_FAILURE;
            }
            break;
        }
        case EAlignmentMethod::FROM_DEPTHMAPS:
        {
            R.setIdentity();
            t.fill(0.0);

            if (!computeNewScaleFromDepths(tracksFilename, sfmData, S))
            {
                ALICEVISION_LOG_ERROR("Failed to use depths");
                return EXIT_FAILURE;
            }
            break;
        }
        case EAlignmentMethod::ALIGN_GROUND:
        {
            sfm::computeNewCoordinateSystemGroundAuto(sfmData, t);
            break;
        }
    }

    if (!applyRotation)
    {
        // remove rotation from translation
        t = R.transpose() * t;
        // remove rotation
        R = Mat3::Identity();
    }
    if (applyScale)
    {
        // apply user scale
        S *= userScale;
        t *= userScale;
    }
    else
    {
        // remove scale from translation
        if (std::abs(S) > 0.00001)
        {
            t /= S;
        }
        // reset scale to 1
        S = 1.0;
    }
    if (!applyTranslation)
    {
        // remove translation
        t = Vec3::Zero();
    }

    {
        ALICEVISION_LOG_INFO(std::setprecision(17) << "Transformation:" << std::endl
                                                   << "\t- Scale: " << S << std::endl
                                                   << "\t- Rotation:\n"
                                                   << R << std::endl
                                                   << "\t- Translate: " << t.transpose());
    }

    sfm::applyTransform(sfmData, S, R, t);

    // In AUTO mode, ground detection and alignment is performed as a post-process
    if (alignmentMethod == EAlignmentMethod::AUTO && applyTranslation)
    {
        sfm::computeNewCoordinateSystemGroundAuto(sfmData, t);
        sfm::applyTransform(sfmData, 1.0, Eigen::Matrix3d::Identity(), t);
    }

    ALICEVISION_LOG_INFO("Save into '" << outSfMDataFilename << "'");

    // Export the SfMData scene in the expected format
    if (!sfmDataIO::save(sfmData, outSfMDataFilename, sfmDataIO::ESfMData::ALL))
    {
        ALICEVISION_LOG_ERROR("An error occurred while trying to save '" << outSfMDataFilename << "'");
        return EXIT_FAILURE;
    }

    if (!outputViewsAndPosesFilepath.empty())
    {
        sfmDataIO::save(sfmData, outputViewsAndPosesFilepath, sfmDataIO::ESfMData(sfmDataIO::VIEWS | sfmDataIO::EXTRINSICS | sfmDataIO::INTRINSICS));
    }

    return EXIT_SUCCESS;
}
