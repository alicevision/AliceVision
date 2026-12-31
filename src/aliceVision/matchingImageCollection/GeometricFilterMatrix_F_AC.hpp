// This file is part of the AliceVision project.
// Copyright (c) 2016 AliceVision contributors.
// Copyright (c) 2012 openMVG contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/matching/MatchesCollections.hpp>
#include <aliceVision/matchingImageCollection/GeometricFilterMatrix.hpp>
#include <aliceVision/matchingImageCollection/geometricFilterUtils.hpp>
#include <aliceVision/robustEstimation/estimators.hpp>
#include <aliceVision/robustEstimation/ACRansac.hpp>
#include <aliceVision/robustEstimation/LORansac.hpp>
#include <aliceVision/robustEstimation/ScoreEvaluator.hpp>
#include <aliceVision/robustEstimation/conditioning.hpp>
#include <aliceVision/matching/guidedMatching.hpp>
#include <aliceVision/matching/supportEstimation.hpp>
#include <aliceVision/multiview/essential.hpp>
#include <aliceVision/multiview/relativePose/Fundamental7PSolver.hpp>
#include <aliceVision/multiview/relativePose/Fundamental8PSolver.hpp>
#include <aliceVision/multiview/relativePose/Fundamental10PSolver.hpp>
#include <aliceVision/multiview/relativePose/FundamentalError.hpp>
#include <aliceVision/multiview/RelativePoseKernel.hpp>
#include <aliceVision/multiview/Unnormalizer.hpp>
#include <aliceVision/feature/RegionsPerView.hpp>
#include <aliceVision/sfmData/SfMData.hpp>
#include <aliceVision/camera/Equidistant.hpp>

#include <type_traits>

namespace aliceVision {
namespace matchingImageCollection {

/**
 * @brief A contrario fundamental matrix estimation template functor used for filter pair of putative correspondences
 */
struct GeometricFilterMatrix_F_AC : public GeometricFilterMatrix
{
    /**
     * @param[in] dPrecision Upper bound of the error, in pixels
     * @param[in] iteration Maximum number of iterations
     * @param[in] estimator Robust estimator
     * @param[in] estimateDistortion Estimate a radial distortion with the fundamental matrix
     * @param[in] refitModel Refit the fundamental matrix on all its inliers. Only used by ACRANSAC,
     *            without distortion estimation. Not implemented for equidistant cameras: the estimation throws.
     */
    GeometricFilterMatrix_F_AC(double dPrecision = std::numeric_limits<double>::infinity(),
                               std::size_t iteration = 1024,
                               robustEstimation::ERobustEstimator estimator = robustEstimation::ERobustEstimator::ACRANSAC,
                               bool estimateDistortion = false,
                               bool refitModel = false)
      : GeometricFilterMatrix(dPrecision, std::numeric_limits<double>::infinity(), iteration),
        m_F(Mat3::Identity()),
        m_estimator(estimator),
        m_estimateDistortion(estimateDistortion),
        m_refitModel(refitModel)
    {}

    /**
     * @brief Given two sets of image points, it estimates the fundamental matrix
     * relating them using a robust method (like A Contrario Ransac).
     */
    template<class Regions_or_Features_ProviderT>
    EstimationStatus geometricEstimation(const sfmData::SfMData& sfmData,
                                         const Regions_or_Features_ProviderT& regionsPerView,
                                         const Pair& pairIndex,
                                         const matching::MatchesPerDescType& putativeMatchesPerType,
                                         std::mt19937& randomNumberGenerator,
                                         matching::MatchesPerDescType& out_geometricInliersPerType)
    {
        out_geometricInliersPerType.clear();

        // get back corresponding view index
        const IndexT I = pairIndex.first;
        const IndexT J = pairIndex.second;

        const sfmData::View& viewI = sfmData.getView(I);
        const sfmData::View& viewJ = sfmData.getView(J);

        const camera::IntrinsicBase* camI = sfmData.getIntrinsicPtr(viewI.getIntrinsicId());
        const camera::IntrinsicBase* camJ = sfmData.getIntrinsicPtr(viewJ.getIntrinsicId());

        const std::pair<std::size_t, std::size_t> imageSizeI(viewI.getImage().getWidth(), viewI.getImage().getHeight());
        const std::pair<std::size_t, std::size_t> imageSizeJ(viewJ.getImage().getWidth(), viewJ.getImage().getHeight());

        return geometricEstimation(regionsPerView.getDataPerDesc(pairIndex.first),
                                   regionsPerView.getDataPerDesc(pairIndex.second),
                                   camI,
                                   camJ,
                                   imageSizeI,
                                   imageSizeJ,
                                   putativeMatchesPerType,
                                   randomNumberGenerator,
                                   out_geometricInliersPerType);
    }

    /**
     * @brief Given two sets of image points, it estimates the fundamental matrix
     * relating them using a robust method (like A Contrario Ransac).
     */
    template<class MapFeatOrRegionsPerDesc>
    EstimationStatus geometricEstimation(const MapFeatOrRegionsPerDesc& regionI,
                                         const MapFeatOrRegionsPerDesc& regionJ,
                                         const camera::IntrinsicBase* camI,
                                         const camera::IntrinsicBase* camJ,
                                         const std::pair<std::size_t, std::size_t>& imageSizeI,  // size of the first image
                                         const std::pair<std::size_t, std::size_t>& imageSizeJ,  // size of the second image
                                         const matching::MatchesPerDescType& putativeMatchesPerType,
                                         std::mt19937& randomNumberGenerator,
                                         matching::MatchesPerDescType& out_geometricInliersPerType)
    {
        out_geometricInliersPerType.clear();

        const std::vector<feature::EImageDescriberType> descTypes = getCommonDescTypes(regionI, regionJ);

        if (descTypes.empty())
            return EstimationStatus(false, false);

        // retrieve all 2D features as undistorted positions into flat arrays
        Mat xI, xJ;
        fillMatricesWithUndistortFeaturesMatches(putativeMatchesPerType, camI, camJ, regionI, regionJ, descTypes, xI, xJ);

        std::vector<std::size_t> inliers;
        const camera::Equidistant* cam_I_equidistant = dynamic_cast<const camera::Equidistant*>(camI);
        const camera::Equidistant* cam_J_equidistant = dynamic_cast<const camera::Equidistant*>(camJ);
        std::pair<bool, std::size_t> estimationPair;

        if (m_refitModel && (cam_I_equidistant || cam_J_equidistant))
        {
            throw std::runtime_error("[" + std::string(__func__) + "] Refitting the fundamental matrix is not implemented for equidistant cameras");
        }

        switch (m_estimator)
        {
            case robustEstimation::ERobustEstimator::ACRANSAC:
            {
                if (cam_I_equidistant && cam_J_equidistant)
                {
                    estimationPair = geometricEstimation_Spherical_Mat(
                      xI, xJ, cam_I_equidistant, cam_J_equidistant, imageSizeI, imageSizeJ, randomNumberGenerator, inliers);
                }
                else if (m_estimateDistortion)
                {
                    estimationPair =
                      geometricEstimation_Mat_ACRANSAC<multiview::relativePose::Fundamental10PSolver, multiview::relativePose::Fundamental10PModel>(
                        xI, xJ, imageSizeI, imageSizeJ, randomNumberGenerator, inliers);
                }
                else
                {
                    estimationPair = geometricEstimation_Mat_ACRANSAC<multiview::relativePose::Fundamental7PSolver, robustEstimation::Mat3Model>(
                      xI, xJ, imageSizeI, imageSizeJ, randomNumberGenerator, inliers);
                }
            }
            break;
            case robustEstimation::ERobustEstimator::LORANSAC:
            {
                if (m_estimateDistortion)
                {
                    throw std::invalid_argument("[" + std::string(__func__) +
                                                "] Using fundamental matrix and f10 solver with LO_RANSAC is not yet implemented");
                }
                if (cam_I_equidistant && cam_J_equidistant)
                {
                    throw std::invalid_argument("[" + std::string(__func__) +
                                                "] Using fundamental matrix and equidistant cameras solver with LO_RANSAC is not yet implemented");
                }

                estimationPair =
                  geometricEstimation_Mat_LORANSAC<multiview::relativePose::Fundamental7PSolver, multiview::relativePose::Fundamental8PSolver>(
                    xI, xJ, imageSizeI, imageSizeJ, randomNumberGenerator, inliers);
            }
            break;

            default:
                throw std::runtime_error("[" + std::string(__func__) + "] only ACRansac and LORansac are supported!");
        }

        if (!estimationPair.first)  // estimation is not valid
        {
            assert(inliers.empty());
            return EstimationStatus(false, false);
        }

        // fill geometricInliersPerType with inliers from putativeMatchesPerType
        copyInlierMatches(inliers, putativeMatchesPerType, descTypes, out_geometricInliersPerType);

        // have matches has strong support
        const bool hasStrongSupport = matching::hasStrongSupport(out_geometricInliersPerType, estimationPair.second);

        return EstimationStatus(true, hasStrongSupport);
    }

    /**
     * @brief Given two sets of image points, it estimates the fundamental matrix
     *        For ACRANSAC estimator
     * @param[in] xI The first set of points
     * @param[in] xJ The second set of points
     * @param[in] imageSizeI The size of the first image (used for normalizing the points)
     * @param[in] imageSizeJ The size of the second image
     * @param[out] geometric_inliers A vector containing the indices of the inliers
     * @return true if geometric_inliers is not empty
     */
    std::pair<bool, std::size_t> geometricEstimation_Spherical_Mat(const Mat& xI,  // points of the first image
                                                                   const Mat& xJ,  // points of the second image
                                                                   const camera::Equidistant* cam_I,
                                                                   const camera::Equidistant* cam_J,
                                                                   const std::pair<size_t, size_t>& imageSizeI,  // size of the first image
                                                                   const std::pair<size_t, size_t>& imageSizeJ,  // size of the first image
                                                                   std::mt19937& randomNumberGenerator,
                                                                   std::vector<size_t>& out_inliers)
    {
        using namespace aliceVision;
        using namespace aliceVision::robustEstimation;
        out_inliers.clear();

        if (m_estimator != ERobustEstimator::ACRANSAC)
        {
            throw std::runtime_error("[GeometricFilterMatrix_F_AC_AC::geometricEstimation_Spherical_Mat] only ACRansac "
                                     "and LORansac are supported!");
        }

        // define the AContrario adapted Fundamental matrix solver
        using KernelT = multiview::RelativePoseSphericalKernel<multiview::relativePose::Fundamental7PSphericalSolver,
                                                               multiview::relativePose::EpipolarSphericalDistanceError,
                                                               robustEstimation::Mat3Model>;

        // TODO FACA: move normalization into the kernel?

        // Lift points
        Mat xI_lifted(3, xI.cols());
        for (int i = 0; i < xI.cols(); ++i)
        {
            Vec2 src;
            src(0) = xI(0, i);
            src(1) = xI(1, i);
            Vec3 dst = cam_I->toUnitSphere(cam_I->removeDistortion(cam_I->ima2cam(src)));
            xI_lifted(0, i) = dst(0);
            xI_lifted(1, i) = dst(1);
            xI_lifted(2, i) = dst(2);
        }
        Mat xJ_lifted(3, xJ.cols());
        for (int i = 0; i < xJ.cols(); ++i)
        {
            Vec2 src;
            src(0) = xJ(0, i);
            src(1) = xJ(1, i);
            Vec3 dst = cam_J->toUnitSphere(cam_J->removeDistortion(cam_J->ima2cam(src)));
            xJ_lifted(0, i) = dst(0);
            xJ_lifted(1, i) = dst(1);
            xJ_lifted(2, i) = dst(2);
        }

        const KernelT kernel(xI_lifted, xJ_lifted);

        // Robustly estimate the Fundamental matrix with A Contrario ransac
        const double upper_bound_precision = m_dPrecision;

        robustEstimation::Mat3Model model;
        const std::pair<double, double> ACRansacOut =
          ACRANSAC(kernel, randomNumberGenerator, out_inliers, m_stIteration, &model, upper_bound_precision);

        m_F = model.getMatrix();

        if (out_inliers.empty())
            return std::make_pair(false, kernel.getMinimumNbRequiredSamples());

        m_dPrecision_robust = ACRansacOut.first;

        return std::make_pair(true, kernel.getMinimumNbRequiredSamples());
    }

    /**
     * @brief Given two sets of image points, it estimates the fundamental matrix
     * relating them using a robust method (like A Contrario Ransac).
     *
     * @param[in] xI The first set of points
     * @param[in] xJ The second set of points
     * @param[in] imageSizeI The size of the first image (used for normalizing the points)
     * @param[in] imageSizeJ The size of the second image
     * @param[out] geometric_inliers A vector containing the indices of the inliers
     * @return true if geometric_inliers is not empty
     */
    template<class SolverT_, class ModelT_>
    std::pair<bool, std::size_t> geometricEstimation_Mat_ACRANSAC(const Mat& xI,  // points of the first image
                                                                  const Mat& xJ,  // points of the second image
                                                                  const std::pair<std::size_t, std::size_t>& imageSizeI,  // size of the first image
                                                                  const std::pair<std::size_t, std::size_t>& imageSizeJ,  // size of the first image
                                                                  std::mt19937 randomNumberGenerator,
                                                                  std::vector<std::size_t>& out_inliers)
    {
        out_inliers.clear();

        // define the AContrario adapted Fundamental matrix solver
        using KernelT = multiview::RelativePoseKernel<SolverT_,
                                                      multiview::relativePose::FundamentalEpipolarDistanceError,
                                                      // multiview::relativePose::FundamentalSymmetricEpipolarDistanceError,
                                                      multiview::UnnormalizerT,
                                                      ModelT_>;

        const KernelT kernel(xI, imageSizeI.first, imageSizeI.second, xJ, imageSizeJ.first, imageSizeJ.second, true);

        // robustly estimate the Fundamental matrix with A Contrario ransac
        const double upperBoundPrecision = m_dPrecision;

        ModelT_ model;
        const std::pair<double, double> ACRansacOut =
          robustEstimation::ACRANSAC(kernel, randomNumberGenerator, out_inliers, m_stIteration, &model, upperBoundPrecision);
        m_F = model.getMatrix();

        if (out_inliers.empty())
            return std::make_pair(false, kernel.getMinimumNbRequiredSamples());

        m_dPrecision_robust = ACRansacOut.first;

        if constexpr (std::is_same_v<ModelT_, robustEstimation::Mat3Model>)
        {
            if (m_refitModel)
            {
                refitFundamental(xI, xJ, imageSizeI, imageSizeJ, m_dPrecision_robust, m_F, out_inliers);
            }
        }

        return std::make_pair(true, kernel.getMinimumNbRequiredSamples());
    }

    /**
     * @brief Refit a fundamental matrix on all its inliers.
     *
     * The model returned by ACRANSAC only fits a minimal sample of 7 points. It is refitted with the 8 points
     * algorithm, repeated on the updated inliers, then with a non linear minimization of the Sampson error.
     * Each step is only kept if it decreases the sum of the squared Sampson errors, truncated at the threshold.
     * The inliers are selected with the same epipolar distance as in ACRANSAC.
     *
     * @param[in] xI The first set of points
     * @param[in] xJ The second set of points
     * @param[in] imageSizeI The size of the first image (used for normalizing the points)
     * @param[in] imageSizeJ The size of the second image
     * @param[in] threshold The maximum error of an inlier, in pixels
     * @param[in,out] F The fundamental matrix, unchanged if no refit is better
     * @param[in,out] inliers The indices of the inliers of F
     */
    static void refitFundamental(const Mat& xI,
                                 const Mat& xJ,
                                 const std::pair<std::size_t, std::size_t>& imageSizeI,
                                 const std::pair<std::size_t, std::size_t>& imageSizeJ,
                                 double threshold,
                                 Mat3& F,
                                 std::vector<std::size_t>& inliers)
    {
        const int maxRefits = 10;
        const double squaredThreshold = Square(threshold);
        const multiview::relativePose::Fundamental8PSolver solver;
        const multiview::relativePose::FundamentalEpipolarDistanceError inlierErrorEstimator;
        const multiview::relativePose::FundamentalSampsonError errorEstimator;

        Mat xIn, xJn;
        Mat3 NI, NJ;
        robustEstimation::normalizePointsFromImageSize(xI, &xIn, &NI, imageSizeI.first, imageSizeI.second);
        robustEstimation::normalizePointsFromImageSize(xJ, &xJn, &NJ, imageSizeJ.first, imageSizeJ.second);

        const auto evaluate = [&](const Mat3& candidate, std::vector<std::size_t>& candidateInliers) {
            const robustEstimation::Mat3Model model(candidate);
            candidateInliers.clear();
            double cost = 0.0;
            for (Mat::Index i = 0; i < xI.cols(); ++i)
            {
                if (inlierErrorEstimator.error(model, xI.col(i), xJ.col(i)) <= squaredThreshold)
                {
                    // never greater than the epipolar distance
                    cost += errorEstimator.error(model, xI.col(i), xJ.col(i));
                    candidateInliers.push_back(static_cast<std::size_t>(i));
                }
                else
                {
                    // An outlier (or an undefined error) costs the maximum error of an inlier.
                    // The sum is over all the matches, so losing an inlier never decreases the cost.
                    cost += squaredThreshold;
                }
            }
            return cost;
        };

        std::vector<std::size_t> candidateInliers;
        double bestCost = evaluate(F, candidateInliers);

        // The solver needs more than its minimal number of samples to return a matrix of rank 2
        for (int refit = 0; refit < maxRefits && inliers.size() > solver.getMinimumNbRequiredSamples(); ++refit)
        {
            std::vector<robustEstimation::Mat3Model> models;
            solver.solve(buildSubsetMatrix(xIn, inliers), buildSubsetMatrix(xJn, inliers), models);

            Mat3 candidate = models.front().getMatrix();
            multiview::UnnormalizerT::unnormalize(NI, NJ, &candidate);

            const double cost = evaluate(candidate, candidateInliers);
            if (!(cost < bestCost))
            {
                break;
            }

            // The next refit would give the same model if the inliers did not change
            const bool converged = (candidateInliers == inliers);

            bestCost = cost;
            F = candidate;
            inliers = candidateInliers;

            if (converged)
            {
                break;
            }
        }

        // Non linear refinement: the 8 points algorithm minimizes an algebraic error
        if (inliers.size() > solver.getMinimumNbRequiredSamples())
        {
            Mat3 candidate = F;
            if (refineFundamental(buildSubsetMatrix(xI, inliers), buildSubsetMatrix(xJ, inliers), NI, NJ, 0.5 * threshold, candidate) &&
                evaluate(candidate, candidateInliers) < bestCost)
            {
                F = candidate;
                inliers = candidateInliers;
            }
        }
    }

    /**
     * @brief Given two sets of image points, it estimates the fundamental matrix
     *        For LORANSAC estimator
     * @param[in] xI The first set of points
     * @param[in] xJ The second set of points
     * @param[in] imageSizeI The size of the first image (used for normalizing the points)
     * @param[in] imageSizeJ The size of the second image
     * @param[out] geometric_inliers A vector containing the indices of the inliers
     * @return true if geometric_inliers is not empty
     */
    template<class SolverT_, class SolverLsT_>
    std::pair<bool, std::size_t> geometricEstimation_Mat_LORANSAC(const Mat& xI,  // points of the first image
                                                                  const Mat& xJ,  // points of the second image
                                                                  const std::pair<std::size_t, std::size_t>& imageSizeI,  // size of the first image
                                                                  const std::pair<std::size_t, std::size_t>& imageSizeJ,  // size of the first image
                                                                  std::mt19937& randomNumberGenerator,
                                                                  std::vector<std::size_t>& out_inliers)
    {
        out_inliers.clear();

        // just a safeguard
        if (m_dPrecision == std::numeric_limits<double>::infinity())
            throw std::invalid_argument("[" + std::string(__func__) + "] the threshold of the LORANSAC is set to infinity!");

        using KernelT = multiview::RelativePoseKernel<SolverT_,
                                                      multiview::relativePose::FundamentalSymmetricEpipolarDistanceError,
                                                      multiview::UnnormalizerT,
                                                      robustEstimation::Mat3Model,
                                                      SolverLsT_>;

        const KernelT kernel(xI, imageSizeI.first, imageSizeI.second, xJ, imageSizeJ.first, imageSizeJ.second, true);

        //@fixme scorer should be using the pixel error, not the squared version, refactoring needed
        const double normalizedThreshold = Square(m_dPrecision * kernel.thresholdNormalizer());
        robustEstimation::ScoreEvaluator<KernelT> scorer(normalizedThreshold);

        robustEstimation::Mat3Model model = robustEstimation::LO_RANSAC(kernel, scorer, randomNumberGenerator, &out_inliers);
        m_F = model.getMatrix();

        if (out_inliers.empty())
            return std::make_pair(false, kernel.getMinimumNbRequiredSamples());

        m_dPrecision_robust = m_dPrecision;

        return std::make_pair(true, kernel.getMinimumNbRequiredSamples());
    }

    /**
     * @brief Geometry_guided_matching
     * @param sfmData
     * @param regionsPerView
     * @param imagesPair
     * @param dDistanceRatio
     * @param matches
     * @return
     */
    bool Geometry_guided_matching(const sfmData::SfMData& sfmData,
                                  const feature::RegionsPerView& regionsPerView,
                                  const Pair imageIdsPair,
                                  const double dDistanceRatio,
                                  matching::MatchesPerDescType& matches) override
    {
        if (m_dPrecision_robust != std::numeric_limits<double>::infinity())
        {
            // get back corresponding view index
            const IndexT I = imageIdsPair.first;
            const IndexT J = imageIdsPair.second;

            const sfmData::View& viewI = sfmData.getView(I);
            const sfmData::View& viewJ = sfmData.getView(J);

            // retrieve corresponding pair camera intrinsic if any
            const camera::IntrinsicBase* camI =
              sfmData.getIntrinsics().count(viewI.getIntrinsicId()) ? sfmData.getIntrinsics().at(viewI.getIntrinsicId()).get() : nullptr;
            const camera::IntrinsicBase* camJ =
              sfmData.getIntrinsics().count(viewJ.getIntrinsicId()) ? sfmData.getIntrinsics().at(viewJ.getIntrinsicId()).get() : nullptr;

            robustEstimation::Mat3Model model(m_F);

            // check the features correspondences that agree in the geometric and photometric domain
            matching::guidedMatching<robustEstimation::Mat3Model, multiview::relativePose::FundamentalEpipolarDistanceError>(
              model,
              camI,                             // camera::IntrinsicBase
              regionsPerView.getAllRegions(I),  // feature::Regions
              camJ,                             // camera::IntrinsicBase
              regionsPerView.getAllRegions(J),  // feature::Regions
              Square(m_dPrecision_robust),
              Square(dDistanceRatio),
              matches);
        }
        return matches.getNbAllMatches() != 0;
    }

    Eigen::Matrix3d getMatrix() { return m_F; }

    /**
     * @return geometric filter type represented by this class
     */
    EGeometricFilterType getType()
    {
        if (m_estimateDistortion)
        {
            return EGeometricFilterType::FUNDAMENTAL_WITH_DISTORTION;
        }

        return EGeometricFilterType::FUNDAMENTAL_MATRIX;
    }

    // Stored data
    Mat3 m_F;
    robustEstimation::ERobustEstimator m_estimator;
    bool m_estimateDistortion;
    bool m_refitModel;
};

}  // namespace matchingImageCollection
}  // namespace aliceVision
