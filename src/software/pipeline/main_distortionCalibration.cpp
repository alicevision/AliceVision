// This file is part of the AliceVision project.
// Copyright (c) 2022 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

// This application tries to estimate the distortion of a set of images.
// It is assumed that for each image we have a result of the checkerboard detector.

// The constraint for this calibration is that we may not know :
// - the checkerboard size
// - the squares sizes
// - the checkerboard relative poses

// We may only have only one image per distortion to estimate.

// The idea is is to calibrate distortion parameters without estimating the pose or the intrinsics.
// This algorithms groups the corners by lines and minimize a distance between corners and lines using distortion.

#include <aliceVision/cmdline/cmdline.hpp>
#include <aliceVision/system/Logger.hpp>
#include <aliceVision/system/main.hpp>

#include <aliceVision/sfmData/SfMData.hpp>
#include <aliceVision/sfmDataIO/sfmDataIO.hpp>

#include <aliceVision/calibration/checkerDetector.hpp>
#include <aliceVision/calibration/checkerDetector_io.hpp>
#include <aliceVision/calibration/distortionEstimationLine.hpp>
#include <aliceVision/calibration/distortionEstimationGeometry.hpp>

#include <aliceVision/camera/Undistortion3DEA4.hpp>

#include <boost/program_options.hpp>
#include <boost/property_tree/json_parser.hpp>
#include <boost/math/constants/constants.hpp>

#include <fstream>

// These constants define the current software version.
// They must be updated when the command line is changed.
#define ALICEVISION_SOFTWARE_VERSION_MAJOR 6
#define ALICEVISION_SOFTWARE_VERSION_MINOR 1

namespace po = boost::program_options;
using namespace aliceVision;

/**
 * @brief Estimate the squeeze (and refine the distortion) from the geometry of the checkerboards.
 * For each view, the board is matched to a regular grid; all views share the same undistortion.
 * The estimation runs in two stages: first the anamorphic rotation and the horizontal squeeze, then all the
 * parameters but the vertical squeeze (and, for the fisheye model, F in the second stage only).
 * @param[in] boardsAllImages the checkerboard detections, indexed by view id; every view must hold exactly
 *            one board
 * @param[in,out] undistortion the undistortion to refine, initialized by the line estimation
 * @param[out] statistics the residual statistics of the last stage
 * @param[in] lockCenter keep the optical center fixed
 * @return false if a view does not hold exactly one board or a stage failed
 */
bool processPerspective(const std::map<IndexT, calibration::CheckerDetector> & boardsAllImages,        
                        std::shared_ptr<camera::Undistortion> & undistortion,  
                        calibration::Statistics & statistics,
                        const bool lockCenter)
{
    std::vector<bool> sharedParameters(undistortion->getParameters().size(), true);
    //Shared squeeze X
    sharedParameters[11] = false;
    calibration::DistortionEstimationGeometry estimator(sharedParameters);

    for (const auto & pdetector : boardsAllImages)
    {
        const calibration::CheckerDetector & detector = pdetector.second; 
        const std::vector<calibration::CheckerDetector::CheckerBoardCorner>& corners = detector.getCorners();
        const std::vector<calibration::CheckerDetector::CheckerBoard>& boards = detector.getBoards();

        if (boards.size() != 1)
        {
            ALICEVISION_LOG_ERROR("Squeeze estimation: view " << pdetector.first << " has " << boards.size()
                                                              << " checkerboards, exactly one is supported.");
            return false;
        }
        const auto & board = boards.front();

        std::vector<calibration::PointPair> pointPairs;

        Eigen::Vector2d centerBoard;
        centerBoard.x() = double(board.cols()) * 0.5;
        centerBoard.y() = double(board.rows()) * 0.5;

        double board_scale = double(std::max(board.cols(), board.rows()));


        for (int i = 0; i < board.rows(); i++)
        {
            for (int j = 0; j < board.cols(); j++)
            {
                IndexT idx = board(i, j);
                if (idx == UndefinedIndexT)
                {
                    continue;
                }

                Vec2 pt = corners[idx].center;

                calibration::PointPair pp;           
                pp.undistortedPoint.x() = (double(j) - centerBoard.x()) / board_scale;
                pp.undistortedPoint.y() = (double(i) - centerBoard.y()) / board_scale;
                pp.distortedPoint.x() = pt.x();
                pp.distortedPoint.y() = pt.y();
                pp.scale = corners[idx].scale;

                pointPairs.push_back(pp);
            }
        }

        estimator.addView(undistortion, pointPairs);
    }

    std::vector<bool> locksStep1 = {true, true, true, true, true, true, true, true, true, true, false, false, true};
    std::vector<bool> locksStep2 = {false, false, false, false, false, false, false, false, false, false, false, false, true};

    if (undistortion->getType() == camera::EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4FISHEYE)
    {
        // F (equidistant to rectilinear step): estimated with the polynomial
        locksStep1.push_back(true);
        locksStep2.push_back(false);
    }

    const auto runStage = [&](const std::vector<bool>& locks, const int stage) -> bool {
        if (!estimator.compute(statistics, lockCenter, locks))
        {
            ALICEVISION_LOG_ERROR("Squeeze estimation failed at stage " << stage << ".");
            return false;
        }

        ALICEVISION_LOG_INFO("Result quality of calibration: ");
        ALICEVISION_LOG_INFO("Mean of error (stddev): " << statistics.mean << "(" << statistics.stddev << ")");
        ALICEVISION_LOG_INFO("Median of error: " << statistics.median);
        ALICEVISION_LOG_INFO("Last decile of error: " << statistics.lastDecile);
        ALICEVISION_LOG_INFO("Max of error: " << statistics.max);
        return true;
    };

    return runStage(locksStep1, 1) && runStage(locksStep2, 2);
}

/**
 * @brief Create lines of points by iterating over a board's cells in a given order.
 * Lines with less than 5 detected corners are discarded.
 * @param[in] corners the detected corners, indexed by the board cells
 * @param[in] board the board, giving for each cell the index of its corner (or UndefinedIndexT)
 * @param[in] exploreByRow one line per board row if true, per board column otherwise
 * @param[in] replaceRowWithSum use the sum of the two indices as the row index (diagonal lines)
 * @param[in] replaceColWithSum use the sum of the two indices as the column index (diagonal lines)
 * @param[in] flipRow mirror the row index (anti-diagonal lines)
 * @param[in] flipCol mirror the column index (anti-diagonal lines)
 * @return the lines, with a default line initialization
 */
std::vector<calibration::LineWithPoints> createLines(
                const std::vector<calibration::CheckerDetector::CheckerBoardCorner> & corners,
                const calibration::CheckerDetector::CheckerBoard& board,
                bool exploreByRow,
                bool replaceRowWithSum,
                bool replaceColWithSum,
                bool flipRow,
                bool flipCol)
{
    std::vector<calibration::LineWithPoints> lines;

    const std::size_t minPointsPerLine = 5;

    int dim1 = exploreByRow ? board.rows() : board.cols();
    int dim2 = exploreByRow ? board.cols() : board.rows();

    for (int i = 0; i < dim1; ++i)
    {
        // Random init
        calibration::LineWithPoints line;
        line.dist = i;
        line.angle = M_PI_4;

        for (int j = 0; j < dim2; ++j)
        {
            int i_cell = replaceRowWithSum ? i + j : (exploreByRow ? i : j);
            i_cell = flipRow ? board.rows() - 1 - i_cell : i_cell;

            int j_cell = replaceColWithSum ? i + j : (exploreByRow ? j : i);
            j_cell = flipCol ? board.cols() - 1 - j_cell : j_cell;

            if (i_cell < 0 || i_cell >= board.rows() || j_cell < 0 || j_cell >= board.cols())
                continue;

            const IndexT idx = board(i_cell, j_cell);
            if (idx == UndefinedIndexT)
                continue;

            const calibration::CheckerDetector::CheckerBoardCorner& p = corners[idx];

            calibration::PointWithScale pws;
            pws.center = p.center;
            pws.scale = p.scale;

            line.points.push_back(pws);
        }

        // Check that we don't have a too small line which won't be easy to estimate
        if (line.points.size() < minPointsPerLine)
            continue;

        lines.push_back(line);
    }

    return lines;
}

/**
 * @brief Create the lines (rows, columns and diagonals) of all the boards of a checkerboard detection.
 * @param[out] lineWithPoints the vector the lines are appended to
 * @param[in] detect the checkerboard detection of one view
 * @return true if more than one line is available
 */
bool retrieveLines(std::vector<calibration::LineWithPoints>& lineWithPoints, const calibration::CheckerDetector& detect)
{
    const std::vector<calibration::CheckerDetector::CheckerBoardCorner>& corners = detect.getCorners();
    const std::vector<calibration::CheckerDetector::CheckerBoard>& boards = detect.getBoards();
    
    for (auto& b : boards)
    {
        std::vector<calibration::LineWithPoints> items;
        
        items = createLines(corners, b, true, false, false, false, false);
        lineWithPoints.insert(lineWithPoints.end(), items.begin(), items.end());
        items = createLines(corners, b, false, false, false, false, false);     
        lineWithPoints.insert(lineWithPoints.end(), items.begin(), items.end());  
        items = createLines(corners, b, true, true, false, false, false);
        lineWithPoints.insert(lineWithPoints.end(), items.begin(), items.end());
        items = createLines(corners, b, true, true, false, true, false);
        lineWithPoints.insert(lineWithPoints.end(), items.begin(), items.end());
        items = createLines(corners, b, false, false, true, false, false);
        lineWithPoints.insert(lineWithPoints.end(), items.begin(), items.end());
        items = createLines(corners, b, false, false, true, true, false);
        lineWithPoints.insert(lineWithPoints.end(), items.begin(), items.end());
    }

    // Check that enough lines have been generated
    return lineWithPoints.size() > 1;
}

/**
 * @brief One stage of the line based distortion estimation.
 */
struct MinimizationStep
{
    /// For each undistortion parameter, true if it is kept fixed in this stage
    std::vector<bool> locks;
    /// Keep the line angles fixed in this stage
    bool lockAngles;
};

/**
 * @brief Estimate the undistortion parameters from lines, running the minimization steps in order.
 * The optical center is locked in every step but the last one, where lockCenterLastStep applies.
 * @param[in,out] undistortion the undistortion to estimate, reset to initialParams first
 * @param[out] statistics the residual statistics of the last step
 * @param[in,out] lines the lines of points, whose line parameters are estimated too
 * @param[in] initialParams the initial undistortion parameters
 * @param[in] steps the minimization steps
 * @param[in] lockCenterLastStep keep the optical center fixed in the last step
 * @return false if a step failed
 */
bool estimateDistortionMultiStep(std::shared_ptr<camera::Undistortion> undistortion,
                                 calibration::Statistics& statistics,
                                 std::vector<calibration::LineWithPoints>& lines,
                                 const std::vector<double> initialParams,
                                 const std::vector<MinimizationStep> steps,
                                 const bool lockCenterLastStep)
{
    undistortion->setParameters(initialParams);

    for (std::size_t i = 0; i < steps.size(); ++i)
    {
        // The first steps start far from the solution: a free center would drift away.
        // It is only released, if requested, once the distortion is mostly estimated.
        const bool lockCenter = (i + 1 == steps.size()) ? lockCenterLastStep : true;

        if (!calibration::estimate(undistortion, 
                                    statistics, 
                                    lines,
                                    lockCenter, 
                                    steps[i].lockAngles, 
                                    steps[i].locks))
        {
            ALICEVISION_LOG_ERROR("Failed to calibrate at step " << i);
            return false;
        }

        ALICEVISION_LOG_INFO("Result quality of calibration: ");
        ALICEVISION_LOG_INFO("Mean of error (stddev): " << statistics.mean << "(" << statistics.stddev << ")");
        ALICEVISION_LOG_INFO("Median of error: " << statistics.median);
        ALICEVISION_LOG_INFO("Last decile of error: " << statistics.lastDecile);
        ALICEVISION_LOG_INFO("Max of error: " << statistics.max);
    }

    return true;
}

/**
 * @brief Load the detected checkerboards of every view of the SfMData.
 * Views without a "checkers_<viewId>.json" file in the folder are skipped.
 * @param[in] sfmData the SfMData whose views are looked up
 * @param[in] checkerBoardsPath the folder holding the checkerboard json files
 * @return the checkerboards, indexed by view id
 */
std::map<IndexT, calibration::CheckerDetector> loadCheckerboards(const sfmData::SfMData& sfmData, const std::string& checkerBoardsPath)
{
    std::map<IndexT, calibration::CheckerDetector> boardsAllImages;
    for (const auto& pv : sfmData.getViews())
    {
        const IndexT viewId = pv.first;

        // Read the json file
        std::stringstream ss;
        ss << checkerBoardsPath << "/"
           << "checkers_" << viewId << ".json";
        std::ifstream inputfile(ss.str());
        if (!inputfile.is_open())
        {
            continue;
        }

        std::stringstream buffer;
        buffer << inputfile.rdbuf();
        boost::json::value jv = boost::json::parse(buffer.str());

        // Store the checkerboard
        boardsAllImages[viewId] = boost::json::value_to<calibration::CheckerDetector>(jv);
    }

    return boardsAllImages;
}

/**
 * @brief Select the views used to calibrate an intrinsic.
 * @param[in] sfmData the SfMData holding the views
 * @param[in] boardsAllImages the checkerboard detections, indexed by view id; with bestOnly, a view without
 *            detection is never selected
 * @param[in] intrinsicId the id of the intrinsic
 * @param[in] bestOnly select only the view with the best checkerboard score, instead of all the views
 * @return the ids of the selected views, empty if none
 */
std::set<IndexT> selectViews(const sfmData::SfMData& sfmData,
                             const std::map<IndexT, calibration::CheckerDetector>& boardsAllImages,
                             const IndexT intrinsicId,
                             const bool bestOnly)
{
    std::set<IndexT> usedViews;

    if (!bestOnly)
    {
        //Keep all boards from the same intrinsic
        for (auto& [viewId, view] : sfmData.getViews())
        {
            if (view->getIntrinsicId() != intrinsicId)
            {
                continue;
            }

            usedViews.insert(viewId);
        }
    }
    else 
    {
        IndexT bestView = UndefinedIndexT;
        double bestScore = 0.0;

        for (auto& [viewId, view] : sfmData.getViews())
        {
            if (view->getIntrinsicId() != intrinsicId)
            {
                continue;
            }

            const auto it = boardsAllImages.find(viewId);
            if (it == boardsAllImages.end())
            {
                continue;
            }

            const double score = it->second.getScore();
            if (score > bestScore)
            {
                bestView = viewId;
                bestScore = score;
            }
        }
        
        
        if (bestView != UndefinedIndexT)
        {
            ALICEVISION_LOG_INFO("Selecting view #" << bestView << " for intrinsic #" << intrinsicId << ".");
            usedViews.insert(bestView);
        }
    }

    return usedViews;
}

/**
 * @brief Estimate the undistortion of one intrinsic from the checkerboards of its views.
 * On success, the intrinsic is replaced by a pinhole camera holding the estimated undistortion.
 * An intrinsic without any checkerboard is left unchanged.
 * @param[in] sfmData the SfMData holding the views of the intrinsic
 * @param[in] boardsAllImages the checkerboard detections, indexed by view id
 * @param[in] intrinsicId the id of the intrinsic to calibrate
 * @param[in,out] intrinsicPtr the intrinsic to calibrate, replaced by the calibrated camera on success
 * @param[in] undistortionModel the undistortion model to estimate
 * @param[in] forcedPixelAspectRatio the pixel aspect ratio overriding the metadata, ignored if <= 0
 * @param[in] isDesqueezed true if the images are already desqueezed
 * @param[in] bestOnly use only the view with the best checkerboard score, instead of all the views
 * @param[in] handleSqueeze estimate the squeeze after the distortion (anamorphic models only)
 * @param[in] lockOpticalCenter keep the optical center at the image center
 * @return false if the calibration failed
 */
bool calibrateIntrinsic(const sfmData::SfMData& sfmData,
                        const std::map<IndexT, calibration::CheckerDetector>& boardsAllImages,
                        const IndexT intrinsicId,
                        std::shared_ptr<camera::IntrinsicBase>& intrinsicPtr,
                        const camera::EUNDISTORTION undistortionModel,
                        const double forcedPixelAspectRatio,
                        const bool isDesqueezed,
                        const bool bestOnly,
                        const bool handleSqueeze,
                        const bool lockOpticalCenter)
{
    //Make sure we have only one aspect ratio per intrinsics
    std::set<double> pa;
    for (auto& [viewId, viewPtr] : sfmData.getViews())
    {
        if (viewPtr->getIntrinsicId() == intrinsicId)
        {
            pa.insert(viewPtr->getImage().getDoubleMetadata({"PixelAspectRatio"}));
        }
    }
    
    if (pa.size() != 1)
    {
        ALICEVISION_LOG_ERROR("An intrinsic has multiple views with different Pixel Aspect Ratios");
        return false;
    }

    double pixelAspectRatio = *pa.begin();

    if (forcedPixelAspectRatio > 0.0)
    {
        pixelAspectRatio = forcedPixelAspectRatio;
        ALICEVISION_LOG_INFO("A parameters has overriden the pixel aspect ratio to " << forcedPixelAspectRatio);
    }

    // Convert to pinhole
    std::shared_ptr<camera::Pinhole> cameraIn = std::dynamic_pointer_cast<camera::Pinhole>(intrinsicPtr);

    // Create new camera corresponding to given model
    std::shared_ptr<camera::Pinhole> cameraOut =
        std::dynamic_pointer_cast<camera::Pinhole>(
            camera::createIntrinsic(
                camera::EINTRINSIC::PINHOLE_CAMERA,
                camera::EDISTORTION::DISTORTION_NONE,
                undistortionModel,
                cameraIn->w(), 
                cameraIn->h()
            )
        );

    if (!cameraIn || !cameraOut)
    {
        ALICEVISION_LOG_ERROR("Only work for pinhole cameras");
        return false;
    }

    ALICEVISION_LOG_INFO("Processing Intrinsic " << intrinsicId);

    // Copy internal data from input camera to output camera
    cameraOut->setSensorWidth(cameraIn->sensorWidth());
    cameraOut->setSensorHeight(cameraIn->sensorHeight());
    cameraOut->setSerialNumber(cameraIn->serialNumber());
    cameraOut->setScale(cameraIn->getScale());
    cameraOut->setOffset(cameraIn->getOffset());

    // Change distortion initialization mode to calibrated
    cameraOut->setDistortionInitializationMode(camera::EInitMode::CALIBRATED);

    // Retrieve undistortion object
    std::shared_ptr<camera::Undistortion> undistortion = cameraOut->getUndistortion();
    if (!undistortion)
    {
        ALICEVISION_LOG_ERROR("Only work for cameras that support undistortion");
        return false;
    }

    undistortion->setPixelAspectRatio(pixelAspectRatio);
    undistortion->setDesqueezed(isDesqueezed);
    
    const std::set<IndexT> usedViews = selectViews(sfmData, boardsAllImages, intrinsicId, bestOnly);

    if (usedViews.size() == 0)
    {
        ALICEVISION_LOG_INFO("An intrinsic has no associated checkerboard.");
        return true;
    }

    // Detections of the selected views which found a board: the squeeze estimation uses them only
    std::map<IndexT, calibration::CheckerDetector> usedBoards;
    for (const IndexT viewId : usedViews)
    {
        const auto it = boardsAllImages.find(viewId);
        if (it != boardsAllImages.end() && !it->second.getBoards().empty())
        {
            usedBoards.insert(*it);
        }
    }

    // Transform checkerboards to line With points
    std::vector<calibration::LineWithPoints> allLinesWithPoints;
    for (const IndexT viewId : usedViews)
    {
        const auto it = boardsAllImages.find(viewId);
        if (it == boardsAllImages.end())
        {
            continue;
        }

        std::vector<calibration::LineWithPoints> linesWithPoints;
        if (!retrieveLines(linesWithPoints, it->second))
        {
            continue;
        }

        allLinesWithPoints.insert(allLinesWithPoints.end(), linesWithPoints.begin(), linesWithPoints.end());
    }

    calibration::Statistics statistics;
    std::vector<double> initialParams;
    std::vector<MinimizationStep> steps;

    if (undistortionModel == camera::EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4)
    { 
        initialParams = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0};
        steps = {
                {
                    //First, lock everything but lines parameters
                    {true, true, true, true, true, true, true, true, true, true, true, true, true},
                    false
                },
                {
                    //Unlock 4th first monomials coefficients
                    {false, false, false, false, true, true, true, true, true, true, true, true, true},
                    false
                },
                {
                    //Unlock all monomials coefficients
                    {false, false, false, false, false, false, false, false, false, false, true, true, true},
                    false
                },
                {
                    //Unlock shear
                    {false, false, false, false, false, false, false, false, false, false, false, true, true},
                    false
                }
            };
    }
    else if (undistortionModel == camera::EUNDISTORTION::UNDISTORTION_3DECLASSICLD)
    {
        initialParams = {0.0, 1.0, 0.0, 0.0, 0.0};
        steps = {
                    {
                        //First, lock everything but lines 
                        {true, true, true, true, true},
                        false
                    },
                    {
                        //Unlock everything but anamorphic part
                        {false, true, false, false, false},
                        false
                    },
                    {
                        //Unlock everything
                        {false, false, false, false, false},
                        false
                    }
                };
    }
    else if (undistortionModel == camera::EUNDISTORTION::UNDISTORTION_3DERADIAL4)
    {
        initialParams = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        steps = {
                    {
                        {true, true, true, true, true, true, true, true},
                        false
                    },
                    {
                        //lock everything but lines and first coefficient 
                        {false, true, true, true, true, true, true, true},
                        false
                    },
                    {
                        // Unlock radial and decentering parameters (keep cylindrical parameters locked)
                        {false, false, false, false, false, false, true, true},
                        false
                    }
                };
    }
    else if (undistortionModel == camera::EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4FISHEYE)
    {
        // Initial F: the lens focal in horizontal pixels, in the units of the model (pixels divided by the half
        // diagonal). As in IntrinsicScaleOffset, the sensor width spans the largest image dimension, and the
        // filmback width is the desqueezed sensor width: the sensor width for a desqueezed plate, the sensor
        // width times the squeeze otherwise.
        const double focalMm = cameraIn->getInitialFocalLength();
        const double sensorWidthMm = cameraIn->sensorWidth();
        double initialF = 1.0;
        if (focalMm > 0.0 && sensorWidthMm > 0.0)
        {
            const double filmbackWidthMm = isDesqueezed ? sensorWidthMm : sensorWidthMm * pixelAspectRatio;
            const double maxSize = static_cast<double>(std::max(cameraIn->w(), cameraIn->h()));
            const double focalPixels = focalMm / filmbackWidthMm * maxSize;
            initialF = focalPixels / undistortion->getDiagonal();
            ALICEVISION_LOG_INFO("Initial F from the metadata (focal " << focalMm << "mm, sensor width " << sensorWidthMm
                                                                      << "mm): " << initialF);
        }
        else
        {
            ALICEVISION_LOG_WARNING("Unknown focal length or sensor width: initial F set to " << initialF
                                                                                             << " (about 115 degrees on the image diagonal).");
        }

        // With the initial parameters, every point must have a rectilinear image (below 90 degrees, with a margin)
        const double minimalF = calibration::minimalInitialF(*undistortion, allLinesWithPoints, 0.8 * M_PI_2);
        if (initialF < minimalF)
        {
            ALICEVISION_LOG_WARNING("Initial F " << initialF << " puts lens grid points beyond 90 degrees: initial F set to " << minimalF);
            initialF = minimalF;
        }

        // As 3deanamorphic4, F estimated with all the polynomial coefficients
        initialParams = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, initialF};
        steps = {
                {
                    //First, lock everything but lines parameters
                    {true, true, true, true, true, true, true, true, true, true, true, true, true, true},
                    false
                },
                {
                    //Unlock 4th first monomials coefficients
                    {false, false, false, false, true, true, true, true, true, true, true, true, true, true},
                    false
                },
                {
                    //Unlock all monomials coefficients and F
                    {false, false, false, false, false, false, false, false, false, false, true, true, true, false},
                    false
                },
                {
                    //Unlock shear
                    {false, false, false, false, false, false, false, false, false, false, false, true, true, false},
                    false
                }
            };
    }
    else
    {
        ALICEVISION_LOG_ERROR("Unsupported camera model for undistortion.");
        return false;
    }
    
    ALICEVISION_LOG_INFO("Estimate distortion parameters");
    if (!estimateDistortionMultiStep(undistortion, statistics, 
                                    allLinesWithPoints, 
                                    initialParams, steps, lockOpticalCenter))
    {
        ALICEVISION_LOG_ERROR("Error estimating distortion");
        return false;
    }

    if (undistortionModel == camera::EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4 ||
        undistortionModel == camera::EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4FISHEYE)
    {
        if (handleSqueeze)
        {
            if (!processPerspective(usedBoards, undistortion, statistics, lockOpticalCenter))
            {
                ALICEVISION_LOG_ERROR("Error estimating the squeeze");
                return false;
            }
        }
    }

    if (statistics.lastDecile > 1.0)
    {
        ALICEVISION_LOG_ERROR("Quality seems off for the calibration");
    }

    if (undistortionModel == camera::EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4FISHEYE)
    {
        const double F = undistortion->getParameters()[13];
        std::stringstream ss;
        ss << "Estimated F: " << F;
        if (cameraIn->sensorWidth() > 0.0)
        {
            // Inverse of the initial value formula
            const double filmbackWidthMm = isDesqueezed ? cameraIn->sensorWidth() : cameraIn->sensorWidth() * pixelAspectRatio;
            const double maxSize = static_cast<double>(std::max(cameraIn->w(), cameraIn->h()));
            const double focalMm = F * undistortion->getDiagonal() / maxSize * filmbackWidthMm;
            ss << " (equivalent lens focal " << focalMm << "mm)";
        }
        ALICEVISION_LOG_INFO(ss.str());
    }

    if (!lockOpticalCenter)
    {
        const Vec2 offset = undistortion->getOffset();
        ALICEVISION_LOG_INFO("Estimated optical center offset: (" << offset.x() << ", " << offset.y() << ") pixels");

        // A large offset is more likely a drift than a real lens property
        if (offset.norm() > 0.02 * undistortion->getSize().norm())
        {
            ALICEVISION_LOG_WARNING("The estimated optical center is far from the image center: "
                                    "check the result, or lock the optical center (lockOpticalCenter).");
        }
    }

    // Override input intrinsic with output camera
    intrinsicPtr = cameraOut;

    return true;
}

int aliceVision_main(int argc, char* argv[])
{
    std::string sfmInputDataFilepath;
    std::string checkerBoardsPath;
    std::string sfmOutputDataFilepath;
    bool handleSqueeze = true;
    bool isDesqueezed = false;
    bool bestOnly = false;
    double forcedPixelAspectRatio = 0.0;
    bool lockOpticalCenter = true;

    std::string undistortionModelName = "3deanamorphic4";

    // clang-format off
    po::options_description requiredParams("Required parameters");
    requiredParams.add_options()
        ("input,i", po::value<std::string>(&sfmInputDataFilepath)->required(),
         "SfMData file input.")
        ("checkerboards", po::value<std::string>(&checkerBoardsPath)->required(),
         "Checkerboards json files directory.")
        ("output,o", po::value<std::string>(&sfmOutputDataFilepath)->required(),
         "SfMData file output.");
    
    po::options_description optionalParams("Optional parameters");
    optionalParams.add_options()
        ("undistortionModelName", po::value<std::string>(&undistortionModelName)->default_value(undistortionModelName),
         "Distortion model used for estimating undistortion.")
        ("handleSqueeze", po::value<bool>(&handleSqueeze)->default_value(handleSqueeze),
         "Estimate squeeze after estimating distortion")
        ("isDesqueezed", po::value<bool>(&isDesqueezed)->default_value(isDesqueezed),
         "Is the image already desqueezed")
        ("bestOnly", po::value<bool>(&bestOnly)->default_value(bestOnly),
         "All detected checkerboards are grouped by intrinsic. Distortion parameters are estimated per intrinsic. "
         "The default behavior is to use all the detected checkerboards in all the images sharing the same intrinsic"
         " to calibrate the distortion. By checking this option, the application will only keep one image per intrinsic."
         " This unique image will be selected automatically based on a quality score.")
        ("forcedPixelAspectRatio", po::value<double>(&forcedPixelAspectRatio)->default_value(forcedPixelAspectRatio),
         "Force pixel aspect ratio value, overriding metadatas. Ignored if less than or equal 0.0.")
        ("lockOpticalCenter", po::value<bool>(&lockOpticalCenter)->default_value(lockOpticalCenter),
         "Keep the optical center (distortion center) at the image center. If disabled, it is estimated "
         "in the last line estimation step and in the squeeze estimation.");
    // clang-format on

    CmdLine cmdline("This program calibrates camera distortion.\n"
                    "AliceVision distortionCalibration");
    cmdline.add(requiredParams);
    cmdline.add(optionalParams);
    if (!cmdline.execute(argc, argv))
    {
        return EXIT_FAILURE;
    }

    // Load sfmData from disk
    sfmData::SfMData sfmData;
    if (!sfmDataIO::load(sfmData, sfmInputDataFilepath, sfmDataIO::ESfMData(sfmDataIO::ALL)))
    {
        ALICEVISION_LOG_ERROR("The input SfMData file '" << sfmInputDataFilepath << "' cannot be read.");
        return EXIT_FAILURE;
    }

    // Load the checkerboards
    const std::map<IndexT, calibration::CheckerDetector> boardsAllImages = loadCheckerboards(sfmData, checkerBoardsPath);

    // Retrieve camera model
    camera::EUNDISTORTION undistortionModel = camera::EUNDISTORTION_stringToEnum(undistortionModelName);

    // Calibrate each intrinsic independently
    for (auto& [intrinsicId, intrinsicPtr] : sfmData.getIntrinsics())
    {
        if (!calibrateIntrinsic(sfmData,
                                boardsAllImages,
                                intrinsicId,
                                intrinsicPtr,
                                undistortionModel,
                                forcedPixelAspectRatio,
                                isDesqueezed,
                                bestOnly,
                                handleSqueeze,
                                lockOpticalCenter))
        {
            return EXIT_FAILURE;
        }
    }

    // Save sfmData to disk
    if (!sfmDataIO::save(sfmData, sfmOutputDataFilepath, sfmDataIO::ESfMData(sfmDataIO::ALL)))
    {
        ALICEVISION_LOG_ERROR("The output SfMData file '" << sfmOutputDataFilepath << "' cannot be written.");
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
