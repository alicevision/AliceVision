// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "FocalLengthEstimator.hpp"

#include <aliceVision/alicevision_omp.hpp>
#include <aliceVision/system/Logger.hpp>

#include <ceres/ceres.h>
#include <ceres/rotation.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <set>
#include <sstream>
#include <tuple>

namespace aliceVision {
namespace sfm {

namespace {

// In this file, the points and the focal length are divided by the half diagonal of the image.
// The distortion is defined in the image: distorted = undistorted * (1 + kappa * r^2), so it does not depend on the focal length
// and the two parameters are less correlated.

// Diagonal field of view from 143 to 1.9 degrees
constexpr double minFocal = 0.33;
constexpr double maxFocal = 60.0;
// The distortion is invertible up to the corners (r = 1) if kappa > -4/27
constexpr double minKappa = -0.14;
constexpr double maxKappa = 0.5;
// Weak prior on the distortion: standard deviation of kappa
constexpr double kappaPrior = 0.1;

constexpr std::size_t minMatchesPerPair = 20;

// A pair is ignored if too many of its matches barely move: the camera is static, or almost. The remaining motion comes from
// the noise, from vibrations or from moving objects, and it may give a wrong focal length with a low uncertainty
constexpr double minDisplacement = 5.0;  // pixels
constexpr double maxStaticRatio = 0.25;

// Maximum relative error of the focal length due to a distortion which is detected but not estimated
constexpr double maxDistortionBias = 0.01;

// Standard deviation of each coordinate of the principal point, relative to the half diagonal: about 1% of the width
constexpr double principalPointDeviation = 0.015;

// Loops of three views: a match followed through the three pairs must come back to the same feature
constexpr int minLoops = 5;
constexpr int maxLoops = 100;
constexpr double minClosedLoops = 0.5;
// Minimum number of connected views if most of the pairs are removed by the loops
constexpr std::size_t minConsistentViews = 5;

/// Pair with normalized points
struct PairData
{
    IndexT viewI;
    IndexT viewJ;
    Mat3 F;
    Mat2X xI;
    Mat2X xJ;
    double threshold;
    std::vector<int> inliers;
    double score = 0.0;
    /// From 0 to 1: how much the loops of views confirm this pair
    double confidence = 0.0;
    /// Index in the list given to the fit, before the removal of the wrong pairs
    std::size_t index = 0;
};

/// Values estimated by the joint fit
struct Model
{
    double logFocal = 0.0;
    double kappa = 0.0;
    /// Rotation from the world to the camera (w, x, y, z)
    std::map<IndexT, std::array<double, 4>> rotations;
    /// Direction of translation of each pair
    std::vector<Vec3> translations;
};

inline double toDouble(double value) { return value; }

template<typename T, int N>
inline double toDouble(const ceres::Jet<T, N>& value)
{
    return value.a;
}

/// Undistorted radius: solution of r + kappa * r^3 = radius, by the Newton method
inline double undistortRadius(double radius, double kappa)
{
    double r = radius;
    for (int i = 0; i < 20; ++i)
    {
        const double derivative = std::max(1.0 + 3.0 * kappa * r * r, 1e-3);
        const double step = (r + kappa * r * r * r - radius) / derivative;
        r -= step;
        if (std::abs(step) < 1e-14)
        {
            break;
        }
    }
    return r;
}

/// Point without distortion, and derivatives of the distorted radius to apply to a gradient
template<typename T>
struct UndistortedPoint
{
    UndistortedPoint(const Vec2& distorted, const T& kappa)
    {
        const double radius = distorted.norm();
        if (radius < 1e-12)
        {
            point = distorted.cast<T>();
            direction = Vec2(1.0, 0.0);
            radial = T(1.0);
            tangential = T(1.0);
            return;
        }
        direction = distorted / radius;
        const double r0 = undistortRadius(radius, toDouble(kappa));
        // One more Newton step, to get the derivatives relative to kappa
        const T r = T(r0) - (T(r0) + kappa * T(r0 * r0 * r0) - T(radius)) / (T(1.0) + T(3.0 * r0 * r0) * kappa);
        point = direction.cast<T>() * r;
        radial = T(1.0) + T(3.0) * kappa * r * r;
        tangential = T(1.0) + kappa * r * r;
    }

    /// Squared norm of the gradient relative to the distorted point, given the gradient relative to the undistorted point
    T squaredGradient(const T& gx, const T& gy) const
    {
        const T alongRadius = (gx * T(direction.x()) + gy * T(direction.y())) / radial;
        const T acrossRadius = (gy * T(direction.x()) - gx * T(direction.y())) / tangential;
        return alongRadius * alongRadius + acrossRadius * acrossRadius;
    }

    Eigen::Matrix<T, 2, 1> point;
    Vec2 direction;
    T radial;
    T tangential;
};

/// Sampson error in the distorted images, in pixels
struct FocalLengthCostFunctor
{
    FocalLengthCostFunctor(const Vec2& xI, const Vec2& xJ, double pixels)
      : _xI(xI),
        _xJ(xJ),
        _pixels(pixels)
    {}

    template<typename T>
    bool operator()(const T* const logFocal,
                    const T* const kappa,
                    const T* const rotationI,
                    const T* const rotationJ,
                    const T* const translation,
                    T* residual) const
    {
        using Vec3T = Eigen::Matrix<T, 3, 1>;

        const T focal = ceres::exp(logFocal[0]);
        const UndistortedPoint<T> pI(_xI, kappa[0]);
        const UndistortedPoint<T> pJ(_xJ, kappa[0]);
        const Vec3T rayI(pI.point(0), pI.point(1), focal);
        const Vec3T rayJ(pJ.point(0), pJ.point(1), focal);

        // Work in the world frame. The translation is expressed in the frame of the view J: E = [t]x * RJ * RI^T
        const T inverseI[4] = {rotationI[0], -rotationI[1], -rotationI[2], -rotationI[3]};
        const T inverseJ[4] = {rotationJ[0], -rotationJ[1], -rotationJ[2], -rotationJ[3]};
        Vec3T world, rotatedI;
        ceres::QuaternionRotatePoint(inverseI, rayI.data(), world.data());
        ceres::QuaternionRotatePoint(rotationJ, world.data(), rotatedI.data());

        const Eigen::Map<const Vec3T> t(translation);
        const Vec3T lineJ = t.cross(rotatedI);
        const Vec3T lineIinJ = rayJ.cross(t);
        Vec3T lineI;
        ceres::QuaternionRotatePoint(inverseJ, lineIinJ.data(), world.data());
        ceres::QuaternionRotatePoint(rotationI, world.data(), lineI.data());

        const T squaredNorm = pI.squaredGradient(lineI(0), lineI(1)) + pJ.squaredGradient(lineJ(0), lineJ(1));
        if (!(squaredNorm > T(1e-30)))
        {
            // Points on the epipoles: there is no constraint
            residual[0] = T(0.0);
            return true;
        }

        residual[0] = T(_pixels) * rayJ.dot(lineJ) / ceres::sqrt(squaredNorm);
        return true;
    }

    Vec2 _xI;
    Vec2 _xJ;
    double _pixels;
};

/// Weak prior on the distortion
struct KappaPriorFunctor
{
    explicit KappaPriorFunctor(double weight)
      : _weight(weight)
    {}

    template<typename T>
    bool operator()(const T* const kappa, T* residual) const
    {
        residual[0] = T(_weight) * kappa[0];
        return true;
    }

    double _weight;
};

using FocalLengthCost = ceres::AutoDiffCostFunction<FocalLengthCostFunctor, 1, 1, 1, 4, 4, 3>;

double median(std::vector<double> values)
{
    if (values.empty())
    {
        return 0.0;
    }
    const auto middle = values.begin() + values.size() / 2;
    std::nth_element(values.begin(), middle, values.end());
    return *middle;
}

double sampsonError(const Mat3& F, const Vec2& xI, const Vec2& xJ)
{
    const Vec3 lineJ = F * xI.homogeneous();
    const Vec3 lineI = F.transpose() * xJ.homogeneous();
    const double squaredNorm = lineJ.head<2>().squaredNorm() + lineI.head<2>().squaredNorm();
    if (!(squaredNorm > 0.0))
    {
        return std::numeric_limits<double>::infinity();
    }
    return std::abs(xJ.homogeneous().dot(lineJ)) / std::sqrt(squaredNorm);
}

/// How far the matrix is from an essential matrix, for a focal length. The two singular values of an essential matrix are equal
double essentialCost(const Mat3& F, double focal)
{
    const Vec3 K(focal, focal, 1.0);
    const Eigen::JacobiSVD<Mat3> svd(Mat3(K.asDiagonal() * F * K.asDiagonal()));
    const Vec3 s = svd.singularValues();
    const double difference = Square(s(0) - s(1)) / (2.0 * (Square(s(0)) + Square(s(1))));
    return std::log1p(difference / 1e-4);
}

/// Rotation and direction of translation between two views, for a focal length
void decomposeFundamental(const PairData& pair, double focal, Mat3& R, Vec3& t)
{
    const Vec3 K(focal, focal, 1.0);
    const Eigen::JacobiSVD<Mat3> svd(Mat3(K.asDiagonal() * pair.F * K.asDiagonal()), Eigen::ComputeFullU | Eigen::ComputeFullV);
    Mat3 W;
    W << 0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0;
    t = svd.matrixU().col(2);

    double bestScore = -std::numeric_limits<double>::infinity();
    for (const Mat3& w : {W, Mat3(W.transpose())})
    {
        Mat3 candidate = svd.matrixU() * w * svd.matrixV().transpose();
        candidate *= (candidate.determinant() < 0.0) ? -1.0 : 1.0;

        // The two rotations differ by half a turn around the translation. With the correct one, the rays of a match are
        // almost parallel. Contrary to the usual test on the sign of the depths, it is still valid for a pure rotation.
        double score = 0.0;
        for (const int i : pair.inliers)
        {
            const Vec3 rayI = Vec3(pair.xI(0, i), pair.xI(1, i), focal).normalized();
            const Vec3 rayJ = Vec3(pair.xJ(0, i), pair.xJ(1, i), focal).normalized();
            score += rayJ.dot(candidate * rayI);
        }
        if (score > bestScore)
        {
            bestScore = score;
            R = candidate;
        }
    }
}

/// Initial model for a focal length. The rotations are propagated on the pairs with the most inliers
Model initializeModel(const std::vector<PairData>& pairs, double focal)
{
    Model model;
    model.logFocal = std::log(focal);
    model.translations.resize(pairs.size());

    std::vector<Mat3> relative(pairs.size());
    for (std::size_t i = 0; i < pairs.size(); ++i)
    {
        decomposeFundamental(pairs[i], focal, relative[i], model.translations[i]);
    }

    // Start with the most reliable pairs: an error is propagated to all the next views
    const auto treeScore = [](const PairData& pair) { return pair.confidence * static_cast<double>(pair.inliers.size()); };
    std::vector<std::size_t> order(pairs.size());
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(
      order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return treeScore(pairs[a]) > treeScore(pairs[b]); });

    std::map<IndexT, Mat3> rotations;
    // The graph may have several connected components: the first view of each one is the identity
    for (const std::size_t first : order)
    {
        if (!rotations.emplace(pairs[first].viewI, Mat3::Identity()).second)
        {
            continue;
        }
        bool found = true;
        while (found)
        {
            found = false;
            for (const std::size_t i : order)
            {
                const auto itI = rotations.find(pairs[i].viewI);
                const auto itJ = rotations.find(pairs[i].viewJ);
                if ((itI == rotations.end()) == (itJ == rotations.end()))
                {
                    continue;
                }
                if (itJ == rotations.end())
                {
                    rotations.emplace(pairs[i].viewJ, Mat3(relative[i] * itI->second));
                }
                else
                {
                    rotations.emplace(pairs[i].viewI, Mat3(relative[i].transpose() * itJ->second));
                }
                found = true;
                break;
            }
        }
    }

    for (const auto& [viewId, R] : rotations)
    {
        ceres::RotationMatrixToQuaternion(R.data(), model.rotations[viewId].data());
    }
    return model;
}

/// Signed Sampson error of a match, in pixels
double modelError(const PairData& pair, const Model& model, std::size_t pairIndex, int match, double pixels)
{
    double residual = 0.0;
    const FocalLengthCostFunctor functor(pair.xI.col(match), pair.xJ.col(match), pixels);
    functor(&model.logFocal,
            &model.kappa,
            model.rotations.at(pair.viewI).data(),
            model.rotations.at(pair.viewJ).data(),
            model.translations[pairIndex].data(),
            &residual);
    return residual;
}

/// The joint fit of the model on the inliers of the pairs
class JointFit
{
  public:
    JointFit(const std::vector<PairData>& pairs, Model& model, std::size_t maxMatches, double pixels, double lossScale, bool estimateDistortion)
      : _pairs(pairs),
        _model(model),
        _lossScale(lossScale),
        _estimateDistortion(estimateDistortion),
        _loss(lossScale),
        _problem(getProblemOptions())
    {
        _problem.AddParameterBlock(&model.logFocal, 1);
        _problem.SetParameterLowerBound(&model.logFocal, 0, std::log(minFocal));
        _problem.SetParameterUpperBound(&model.logFocal, 0, std::log(maxFocal));

        _problem.AddParameterBlock(&model.kappa, 1);
        if (estimateDistortion)
        {
            _problem.SetParameterLowerBound(&model.kappa, 0, minKappa);
            _problem.SetParameterUpperBound(&model.kappa, 0, maxKappa);
        }
        else
        {
            _problem.SetParameterBlockConstant(&model.kappa);
        }

        for (std::size_t i = 0; i < pairs.size(); ++i)
        {
            const PairData& pair = pairs[i];
            for (const IndexT viewId : {pair.viewI, pair.viewJ})
            {
                double* rotation = model.rotations.at(viewId).data();
                if (!_problem.HasParameterBlock(rotation))
                {
                    _problem.AddParameterBlock(rotation, 4, new ceres::QuaternionManifold());
                    _views.push_back(viewId);
                }
            }
            _problem.AddParameterBlock(model.translations[i].data(), 3, new ceres::SphereManifold<3>());

            // The inliers are in a random order, so the first ones are a random subset
            const std::size_t count = std::min(pair.inliers.size(), maxMatches);
            for (std::size_t k = 0; k < count; ++k)
            {
                const int match = pair.inliers[k];
                auto* cost = new FocalLengthCost(new FocalLengthCostFunctor(pair.xI.col(match), pair.xJ.col(match), pixels));
                _residuals.push_back(_problem.AddResidualBlock(cost,
                                                               &_loss,
                                                               &model.logFocal,
                                                               &model.kappa,
                                                               model.rotations.at(pair.viewI).data(),
                                                               model.rotations.at(pair.viewJ).data(),
                                                               model.translations[i].data()));
                _residualPairs.push_back(i);
            }
        }

        // One fixed rotation per connected component
        std::map<IndexT, IndexT> parents;
        for (const IndexT viewId : _views)
        {
            parents[viewId] = viewId;
        }
        const auto root = [&](IndexT viewId) {
            while (parents.at(viewId) != viewId)
            {
                viewId = parents.at(viewId);
            }
            return viewId;
        };
        for (const PairData& pair : pairs)
        {
            parents[root(pair.viewI)] = root(pair.viewJ);
        }
        for (const IndexT viewId : _views)
        {
            if (parents.at(viewId) == viewId)
            {
                _problem.SetParameterBlockConstant(model.rotations.at(viewId).data());
            }
        }

        if (estimateDistortion)
        {
            auto* prior = new ceres::AutoDiffCostFunction<KappaPriorFunctor, 1, 1>(new KappaPriorFunctor(lossScale / kappaPrior));
            _problem.AddResidualBlock(prior, nullptr, &model.kappa);
        }
    }

    bool solve(int maxIterations, double tolerance)
    {
        ceres::Solver::Options options;
        options.max_num_iterations = maxIterations;
        options.function_tolerance = tolerance;
        options.num_threads = omp_get_max_threads();
        options.logging_type = ceres::SILENT;

        // Each translation is only seen by its pair: eliminate them first
        const bool sparse = _views.size() > 100 && ceres::IsSparseLinearAlgebraLibraryTypeAvailable(options.sparse_linear_algebra_library_type);
        options.linear_solver_type = sparse ? ceres::SPARSE_SCHUR : ceres::DENSE_SCHUR;
        auto ordering = std::make_shared<ceres::ParameterBlockOrdering>();
        for (Vec3& translation : _model.translations)
        {
            ordering->AddElementToGroup(translation.data(), 0);
        }
        ordering->AddElementToGroup(&_model.logFocal, 1);
        ordering->AddElementToGroup(&_model.kappa, 1);
        for (const IndexT viewId : _views)
        {
            ordering->AddElementToGroup(_model.rotations.at(viewId).data(), 1);
        }
        options.linear_solver_ordering = ordering;

        ceres::Solver::Summary summary;
        ceres::Solve(options, &_problem, &summary);
        _cost = summary.final_cost;
        return summary.IsSolutionUsable() && std::isfinite(_cost) && std::isfinite(_model.logFocal) && std::isfinite(_model.kappa);
    }

    double getCost() const { return _cost; }

    /**
     * @brief Standard deviations of the log of the focal length and of kappa, all the other parameters being unknown
     * @return false if they can't be computed
     */
    bool computeUncertainty(double& logFocalDeviation, double& kappaDeviation)
    {
        // Raw errors: variance of the noise for a robust estimator
        std::vector<double> errors;
        ceres::Problem::EvaluateOptions options;
        options.residual_blocks = _residuals;
        options.apply_loss_function = false;
        options.num_threads = omp_get_max_threads();
        if (!_problem.Evaluate(options, nullptr, &errors, nullptr, nullptr))
        {
            return false;
        }
        double sumWeights = 0.0;
        double sumSquares = 0.0;
        for (const double error : errors)
        {
            const double weight = 1.0 / (1.0 + Square(error / _lossScale));
            sumWeights += weight;
            sumSquares += weight * error * error;
        }

        // Columns: focal, distortion, rotations, then the translations
        std::vector<double*> blocks = {&_model.logFocal};
        if (_estimateDistortion)
        {
            blocks.push_back(&_model.kappa);
        }
        for (const IndexT viewId : _views)
        {
            double* rotation = _model.rotations.at(viewId).data();
            if (!_problem.IsParameterBlockConstant(rotation))
            {
                blocks.push_back(rotation);
            }
        }
        int nbGlobal = 0;
        for (const double* block : blocks)
        {
            nbGlobal += _problem.ParameterBlockTangentSize(block);
        }
        for (Vec3& translation : _model.translations)
        {
            blocks.push_back(translation.data());
        }
        if (errors.size() <= static_cast<std::size_t>(nbGlobal) + 2 * _pairs.size())
        {
            return false;
        }

        ceres::CRSMatrix jacobian;
        options.apply_loss_function = false;
        options.parameter_blocks = blocks;
        if (!_problem.Evaluate(options, nullptr, nullptr, nullptr, &jacobian))
        {
            return false;
        }

        // Normal equations, reduced to the global parameters
        Mat H = Mat::Zero(nbGlobal, nbGlobal);
        std::vector<Eigen::Matrix2d> Htt(_pairs.size(), Eigen::Matrix2d::Zero());
        std::vector<std::map<int, Vec2>> Hgt(_pairs.size());
        for (int row = 0; row < jacobian.num_rows; ++row)
        {
            const double weight = 1.0 / (1.0 + Square(errors[row] / _lossScale));
            const std::size_t pairIndex = _residualPairs[row];
            const int firstTranslation = nbGlobal + 2 * static_cast<int>(pairIndex);
            Vec2 Jt = Vec2::Zero();
            for (int k = jacobian.rows[row]; k < jacobian.rows[row + 1]; ++k)
            {
                if (jacobian.cols[k] >= nbGlobal)
                {
                    Jt(jacobian.cols[k] - firstTranslation) = jacobian.values[k];
                }
            }
            Htt[pairIndex] += weight * Jt * Jt.transpose();
            for (int k = jacobian.rows[row]; k < jacobian.rows[row + 1]; ++k)
            {
                const int column = jacobian.cols[k];
                if (column >= nbGlobal)
                {
                    continue;
                }
                Hgt[pairIndex].emplace(column, Vec2::Zero()).first->second += weight * jacobian.values[k] * Jt;
                for (int l = jacobian.rows[row]; l < jacobian.rows[row + 1]; ++l)
                {
                    if (jacobian.cols[l] < nbGlobal)
                    {
                        H(column, jacobian.cols[l]) += weight * jacobian.values[k] * jacobian.values[l];
                    }
                }
            }
        }
        for (std::size_t i = 0; i < _pairs.size(); ++i)
        {
            // The translation is not observable for some motions: damp its null space
            const Eigen::Matrix2d damped = Htt[i] + (1e-9 * Htt[i].trace() + 1e-30) * Eigen::Matrix2d::Identity();
            const Eigen::Matrix2d inverse = damped.inverse();
            for (const auto& [columnA, a] : Hgt[i])
            {
                for (const auto& [columnB, b] : Hgt[i])
                {
                    H(columnA, columnB) -= a.dot(inverse * b);
                }
            }
        }
        if (_estimateDistortion)
        {
            H(1, 1) += Square(_lossScale / kappaPrior);
        }

        // Scale the columns before the inversion
        Vec scale = H.diagonal().cwiseMax(0.0).cwiseSqrt();
        const double maxScale = scale.maxCoeff();
        if (!(maxScale > 0.0) || !(scale(0) > 0.0))
        {
            return false;
        }
        scale = scale.cwiseMax(1e-9 * maxScale).cwiseInverse();
        Mat scaled = scale.asDiagonal() * H * scale.asDiagonal();
        scaled.diagonal().array() += 1e-12;
        const Eigen::LDLT<Mat> ldlt(scaled);
        if (ldlt.info() != Eigen::Success)
        {
            return false;
        }

        const double variance = sumSquares / sumWeights;
        const auto deviation = [&](int column) {
            Vec unit = Vec::Zero(nbGlobal);
            unit(column) = 1.0;
            const Vec solution = ldlt.solve(unit);
            return std::sqrt(variance * solution(column)) * scale(column);
        };
        logFocalDeviation = deviation(0);
        kappaDeviation = _estimateDistortion ? deviation(1) : 0.0;
        return std::isfinite(logFocalDeviation) && std::isfinite(kappaDeviation);
    }

  private:
    static ceres::Problem::Options getProblemOptions()
    {
        ceres::Problem::Options options;
        options.loss_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
        return options;
    }

    const std::vector<PairData>& _pairs;
    Model& _model;
    double _lossScale;
    bool _estimateDistortion;
    double _cost = std::numeric_limits<double>::infinity();
    ceres::CauchyLoss _loss;
    ceres::Problem _problem;
    std::vector<IndexT> _views;
    std::vector<ceres::ResidualBlockId> _residuals;
    std::vector<std::size_t> _residualPairs;
};

/// Check if too many matches barely move. All the matches are used: the matrix may only fit the moving objects
bool isStatic(const FocalLengthPair& pair)
{
    const auto displacements = (pair.xI - pair.xJ).colwise().norm().array();
    return static_cast<double>((displacements < minDisplacement).count()) > maxStaticRatio * static_cast<double>(pair.xI.cols());
}

/// Normalize the pairs and keep the ones with enough inliers and enough motion
std::vector<PairData> preparePairs(const std::vector<FocalLengthPair>& pairs,
                                   double halfDiagonal,
                                   double maxError,
                                   std::mt19937& generator,
                                   std::size_t& nbStaticPairs)
{
    nbStaticPairs = 0;
    std::vector<PairData> prepared;
    const Vec3 K(halfDiagonal, halfDiagonal, 1.0);
    for (const FocalLengthPair& input : pairs)
    {
        if (input.viewI == input.viewJ || !input.F.allFinite() || !(input.F.norm() > 0.0) || input.xI.cols() != input.xJ.cols())
        {
            continue;
        }

        if (isStatic(input))
        {
            ++nbStaticPairs;
            continue;
        }

        PairData pair;
        pair.viewI = input.viewI;
        pair.viewJ = input.viewJ;
        pair.F = (K.asDiagonal() * input.F * K.asDiagonal()).eval().normalized();
        pair.xI = input.xI / halfDiagonal;
        pair.xJ = input.xJ / halfDiagonal;
        pair.threshold = std::min(input.threshold, maxError);

        std::vector<double> displacements;
        for (int i = 0; i < static_cast<int>(pair.xI.cols()); ++i)
        {
            if (sampsonError(pair.F, pair.xI.col(i), pair.xJ.col(i)) * halfDiagonal <= pair.threshold)
            {
                pair.inliers.push_back(i);
                displacements.push_back((pair.xI.col(i) - pair.xJ.col(i)).norm());
            }
        }
        if (pair.inliers.size() < minMatchesPerPair)
        {
            continue;
        }
        std::shuffle(pair.inliers.begin(), pair.inliers.end(), generator);

        // A large motion gives more information on the focal length
        pair.score = std::sqrt(static_cast<double>(pair.inliers.size())) * median(displacements);
        prepared.push_back(std::move(pair));
    }
    return prepared;
}

/// Number of features of a which come back to themselves through b and c, and number of the ones which can be tested
std::pair<int, int> countLoops(const std::vector<std::pair<int, int>>& ab,
                               const std::vector<std::pair<int, int>>& bc,
                               const std::vector<std::pair<int, int>>& ac)
{
    const auto find = [](const std::vector<std::pair<int, int>>& matches, int feature) {
        const auto it = std::lower_bound(matches.begin(), matches.end(), std::make_pair(feature, -1));
        return (it != matches.end() && it->first == feature) ? it->second : -1;
    };

    int nbClosed = 0;
    int nbTested = 0;
    for (const auto& [a, b] : ab)
    {
        const int c = find(ac, a);
        const int other = (c < 0) ? -1 : find(bc, b);
        if (other < 0)
        {
            continue;
        }
        ++nbTested;
        nbClosed += (other == c) ? 1 : 0;
        if (nbTested >= maxLoops)
        {
            break;
        }
    }
    return {nbClosed, nbTested};
}

/**
 * @brief Remove the pairs which are not consistent with the others, using the triangles of the graph of views.
 *
 * A wrong pair may agree with its own matrix, but not with the matches of the other pairs. This does not depend on the
 * focal length, so it is done before any estimation. The pairs without triangle can't be checked: they are kept,
 * with a low confidence.
 *
 * @param[in,out] pairs The pairs, their confidence is updated
 * @return false if the remaining pairs are not reliable
 */
bool filterPairsWithLoops(std::vector<PairData>& pairs)
{
    // Identify the features by their position. The order of the matches is random, so is the order of the identifiers
    std::map<IndexT, std::map<std::pair<double, double>, int>> featuresPerView;
    std::map<IndexT, std::map<IndexT, std::size_t>> graph;
    std::vector<std::vector<std::pair<int, int>>> matches(pairs.size());
    for (std::size_t i = 0; i < pairs.size(); ++i)
    {
        const PairData& pair = pairs[i];
        const bool isOrdered = pair.viewI < pair.viewJ;
        if (!graph[std::min(pair.viewI, pair.viewJ)].emplace(std::max(pair.viewI, pair.viewJ), i).second)
        {
            continue;
        }
        auto& featuresI = featuresPerView[pair.viewI];
        auto& featuresJ = featuresPerView[pair.viewJ];
        for (const int match : pair.inliers)
        {
            const int a = featuresI.emplace(std::make_pair(pair.xI(0, match), pair.xI(1, match)), static_cast<int>(featuresI.size())).first->second;
            const int b = featuresJ.emplace(std::make_pair(pair.xJ(0, match), pair.xJ(1, match)), static_cast<int>(featuresJ.size())).first->second;
            matches[i].emplace_back(isOrdered ? a : b, isOrdered ? b : a);
        }
        std::sort(matches[i].begin(), matches[i].end());
    }

    // Check the triangles
    std::vector<std::array<std::size_t, 3>> triangles;
    for (const auto& [a, neighborsA] : graph)
    {
        for (const auto& [b, ab] : neighborsA)
        {
            const auto itB = graph.find(b);
            if (itB == graph.end())
            {
                continue;
            }
            for (const auto& [c, bc] : itB->second)
            {
                const auto itC = neighborsA.find(c);
                if (itC != neighborsA.end())
                {
                    triangles.push_back({ab, bc, itC->second});
                }
            }
        }
    }
    // 1: consistent, 0: wrong, -1: unknown
    std::vector<int> states(triangles.size(), -1);
#pragma omp parallel for schedule(dynamic, 64)
    for (int i = 0; i < static_cast<int>(triangles.size()); ++i)
    {
        const auto [nbClosed, nbTested] = countLoops(matches[triangles[i][0]], matches[triangles[i][1]], matches[triangles[i][2]]);
        if (nbTested >= minLoops)
        {
            states[i] = (nbClosed >= minClosedLoops * nbTested) ? 1 : 0;
        }
    }

    std::vector<std::vector<std::size_t>> trianglesPerPair(pairs.size());
    std::vector<int> nbGood(pairs.size(), 0);
    std::vector<int> nbWrong(pairs.size(), 0);
    for (std::size_t i = 0; i < triangles.size(); ++i)
    {
        if (states[i] < 0)
        {
            continue;
        }
        for (const std::size_t pair : triangles[i])
        {
            trianglesPerPair[pair].push_back(i);
            ++(states[i] ? nbGood : nbWrong)[pair];
        }
    }

    // A wrong pair makes all its triangles wrong, and only some of the triangles of its neighbors.
    // Remove the worst pair first, then ignore its triangles
    const auto getKey = [&](std::size_t i) {
        const double ratio = static_cast<double>(nbWrong[i]) / std::max(1, nbGood[i] + nbWrong[i]);
        return std::make_tuple(-ratio, -nbWrong[i], pairs[i].inliers.size(), i);
    };
    std::set<std::tuple<double, int, std::size_t, std::size_t>> queue;
    for (std::size_t i = 0; i < pairs.size(); ++i)
    {
        queue.insert(getKey(i));
    }
    std::vector<bool> isRemoved(pairs.size(), false);
    std::size_t nbRemoved = 0;
    while (!queue.empty())
    {
        const std::size_t worst = std::get<3>(*queue.begin());
        // A single wrong triangle does not tell which one of its pairs is wrong
        if (nbWrong[worst] < 2 || nbWrong[worst] <= nbGood[worst])
        {
            break;
        }
        queue.erase(queue.begin());
        isRemoved[worst] = true;
        ++nbRemoved;
        for (const std::size_t triangle : trianglesPerPair[worst])
        {
            if (states[triangle] < 0)
            {
                continue;
            }
            for (const std::size_t pair : triangles[triangle])
            {
                if (!isRemoved[pair])
                {
                    queue.erase(getKey(pair));
                    --(states[triangle] ? nbGood : nbWrong)[pair];
                    queue.insert(getKey(pair));
                }
            }
            states[triangle] = -1;
        }
    }

    // Communities of views connected by the confirmed pairs
    std::map<IndexT, std::set<IndexT>> neighbors;
    std::size_t nbConfirmed = 0;
    for (std::size_t i = 0; i < pairs.size(); ++i)
    {
        pairs[i].confidence = (nbGood[i] + 0.1) / (nbGood[i] + nbWrong[i] + 1.0);
        if (!isRemoved[i] && nbGood[i] > 0)
        {
            ++nbConfirmed;
            neighbors[pairs[i].viewI].insert(pairs[i].viewJ);
            neighbors[pairs[i].viewJ].insert(pairs[i].viewI);
        }
    }
    std::set<IndexT> largest;
    std::set<IndexT> visited;
    for (const auto& [first, unused] : neighbors)
    {
        std::set<IndexT> community;
        std::vector<IndexT> stack = {first};
        while (!stack.empty())
        {
            const IndexT view = stack.back();
            stack.pop_back();
            if (visited.insert(view).second)
            {
                community.insert(view);
                stack.insert(stack.end(), neighbors.at(view).begin(), neighbors.at(view).end());
            }
        }
        if (community.size() > largest.size())
        {
            largest = std::move(community);
        }
    }

    // The focal length is shared by the communities, but not their rotations: nothing is lost if they are not connected.
    // So if most of the remaining pairs are confirmed, the other ones are only a risk
    const bool isConfirmed = largest.size() >= minConsistentViews;
    const bool mostlyWrong = 2 * nbRemoved > pairs.size();
    const bool onlyConfirmed = mostlyWrong || 2 * nbConfirmed > pairs.size() - nbRemoved;
    std::vector<PairData> result;
    for (std::size_t i = 0; i < pairs.size(); ++i)
    {
        const bool isIgnored = isConfirmed && ((onlyConfirmed && nbGood[i] == 0) || (mostlyWrong && largest.count(pairs[i].viewI) == 0));
        if (!isRemoved[i] && !isIgnored)
        {
            result.push_back(std::move(pairs[i]));
        }
    }
    ALICEVISION_LOG_DEBUG("Focal length estimation: " << triangles.size() << " triangles, " << nbRemoved << " inconsistent pairs over " << pairs.size()
                                                      << ", largest community of " << largest.size() << " views, " << result.size() << " pairs kept");
    pairs = std::move(result);
    return !pairs.empty() && (isConfirmed || !mostlyWrong);
}

/**
 * Keep at most maxPairs pairs. The focal length is mostly constrained by the loops of views,
 * so keep several dense groups of views rather than the best pairs.
 */
std::vector<PairData> selectPairs(std::vector<PairData>&& pairs, std::size_t maxPairs)
{
    if (pairs.size() <= maxPairs)
    {
        return std::move(pairs);
    }

    // The wrong pairs often have a large displacement
    for (PairData& pair : pairs)
    {
        pair.score *= pair.confidence;
    }

    const std::size_t maxPairsPerGroup = 100;
    std::map<IndexT, std::vector<std::size_t>> pairsPerView;
    for (std::size_t i = 0; i < pairs.size(); ++i)
    {
        pairsPerView[pairs[i].viewI].push_back(i);
        pairsPerView[pairs[i].viewJ].push_back(i);
    }
    std::vector<std::size_t> order(pairs.size());
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return pairs[a].score > pairs[b].score; });

    std::set<IndexT> usedViews;
    std::vector<std::size_t> selected;
    for (const std::size_t seed : order)
    {
        if (selected.size() >= maxPairs)
        {
            break;
        }
        if (usedViews.count(pairs[seed].viewI) || usedViews.count(pairs[seed].viewJ))
        {
            continue;
        }

        // Grow the group with the view which has the best links with it
        std::set<IndexT> group;
        std::map<IndexT, double> candidates;
        std::size_t groupSize = 0;
        IndexT next = pairs[seed].viewI;
        while (true)
        {
            group.insert(next);
            usedViews.insert(next);
            candidates.erase(next);
            for (const std::size_t i : pairsPerView.at(next))
            {
                const IndexT other = (pairs[i].viewI == next) ? pairs[i].viewJ : pairs[i].viewI;
                if (group.count(other))
                {
                    if (selected.size() < maxPairs)
                    {
                        selected.push_back(i);
                        ++groupSize;
                    }
                }
                else if (!usedViews.count(other))
                {
                    candidates[other] += pairs[i].score;
                }
            }
            if (candidates.empty() || groupSize >= maxPairsPerGroup || selected.size() >= maxPairs)
            {
                break;
            }
            next = std::max_element(candidates.begin(), candidates.end(), [](const auto& a, const auto& b) { return a.second < b.second; })->first;
        }
    }

    std::vector<PairData> result;
    for (const std::size_t i : selected)
    {
        result.push_back(std::move(pairs[i]));
    }
    return result;
}

/// Focal lengths used to start the joint fit
std::vector<double> getInitialFocals(const std::vector<PairData>& pairs, double initialFocal)
{
    const int nbSteps = 300;
    std::vector<double> focals(nbSteps);
    std::vector<double> costs(nbSteps, 0.0);
#pragma omp parallel for
    for (int i = 0; i < nbSteps; ++i)
    {
        focals[i] = minFocal * std::pow(maxFocal / minFocal, static_cast<double>(i) / (nbSteps - 1));
        for (const PairData& pair : pairs)
        {
            costs[i] += essentialCost(pair.F, focals[i]);
        }
    }

    // Best local minima of the matrices
    std::vector<std::pair<double, double>> minima;
    for (int i = 1; i + 1 < nbSteps; ++i)
    {
        if (costs[i] <= costs[i - 1] && costs[i] < costs[i + 1])
        {
            minima.emplace_back(costs[i], focals[i]);
        }
    }
    std::sort(minima.begin(), minima.end());

    std::vector<double> starts;
    const auto add = [&](double focal) {
        const bool isNew = std::none_of(starts.begin(), starts.end(), [&](double other) { return std::abs(std::log(focal / other)) < 0.15; });
        if (focal > minFocal && focal < maxFocal && isNew)
        {
            starts.push_back(focal);
        }
    };
    for (std::size_t i = 0; i < std::min<std::size_t>(minima.size(), 3); ++i)
    {
        add(minima[i].second);
    }
    if (initialFocal > 0.0)
    {
        add(initialFocal);
    }
    // The matrices are biased for narrow fields of view: cover all the focal lengths
    for (const double focal : {0.6, 1.2, 2.4, 4.8, 9.6, 19.2})
    {
        add(focal);
    }
    return starts;
}

/// Select the inliers among all the matches, and remove the pairs which don't agree with the model. Return the scale of the errors
double updateInliers(std::vector<PairData>& pairs, Model& model, double pixels, double maxError, std::mt19937& generator)
{
    std::vector<double> errors;
    for (std::size_t i = 0; i < pairs.size(); ++i)
    {
        for (const int match : pairs[i].inliers)
        {
            errors.push_back(std::abs(modelError(pairs[i], model, i, match, pixels)));
        }
    }
    const double sigma = std::clamp(1.4826 * median(errors), 0.05, maxError / 3.0);
    const double threshold = std::max(3.0 * sigma, 0.5);

    std::vector<PairData> keptPairs;
    std::vector<Vec3> keptTranslations;
    for (std::size_t i = 0; i < pairs.size(); ++i)
    {
        std::vector<int> inliers;
        for (int match = 0; match < static_cast<int>(pairs[i].xI.cols()); ++match)
        {
            if (std::abs(modelError(pairs[i], model, i, match, pixels)) <= threshold)
            {
                inliers.push_back(match);
            }
        }
        if (inliers.size() < minMatchesPerPair || inliers.size() < pairs[i].inliers.size() / 2)
        {
            ALICEVISION_LOG_DEBUG("Focal length estimation: ignore the pair (" << pairs[i].viewI << ", " << pairs[i].viewJ << "), " << inliers.size()
                                                                               << " matches agree with the model over " << pairs[i].inliers.size());
            continue;
        }
        std::shuffle(inliers.begin(), inliers.end(), generator);
        pairs[i].inliers = std::move(inliers);
        keptPairs.push_back(std::move(pairs[i]));
        keptTranslations.push_back(model.translations[i]);
    }
    pairs = std::move(keptPairs);
    model.translations = std::move(keptTranslations);
    return sigma;
}

/// Average number of pairs in which a feature is used. The errors of these matches are not independent
double getFeatureRedundancy(const std::vector<PairData>& pairs)
{
    std::set<std::tuple<IndexT, double, double>> features;
    std::size_t count = 0;
    for (const PairData& pair : pairs)
    {
        for (const int match : pair.inliers)
        {
            features.emplace(pair.viewI, pair.xI(0, match), pair.xI(1, match));
            features.emplace(pair.viewJ, pair.xJ(0, match), pair.xJ(1, match));
            count += 2;
        }
    }
    return features.empty() ? 1.0 : static_cast<double>(count) / static_cast<double>(features.size());
}

/**
 * @brief Standard deviation of the log of the focal length, estimated by removing a part of the matches (grouped jackknife).
 *
 * The other estimation of the uncertainty assumes that the model is right. If it is not the case (moving objects,
 * wrong matches which agree by chance...), the focal length depends on the matches which are used.
 * The parts are the regions of the image, then groups of views.
 *
 * @return infinity if a fit fails
 */
double getJackknifeDeviation(const std::vector<PairData>& pairs,
                             const Model& model,
                             std::size_t maxMatches,
                             double pixels,
                             double lossScale,
                             bool estimateDistortion)
{
    const auto getRegion = [&](const PairData& pair, int match) {
        // 3 x 3 regions, for the usual aspect ratios
        const int column = (pair.xI(0, match) < -0.29) ? 0 : ((pair.xI(0, match) < 0.29) ? 1 : 2);
        const int row = (pair.xI(1, match) < -0.17) ? 0 : ((pair.xI(1, match) < 0.17) ? 1 : 2);
        return 3 * row + column;
    };

    std::map<IndexT, int> viewGroups;
    for (const PairData& pair : pairs)
    {
        viewGroups.emplace(pair.viewI, 0);
        viewGroups.emplace(pair.viewJ, 0);
    }
    const int nbViewGroups = std::min<int>(8, viewGroups.size());
    int viewIndex = 0;
    for (auto& [viewId, group] : viewGroups)
    {
        group = viewIndex * nbViewGroups / static_cast<int>(viewGroups.size());
        ++viewIndex;
    }

    // Standard deviation given by the removal of each part
    const auto getDeviation = [&](int nbParts, const auto& isRemoved) {
        std::vector<double> logFocals;
        for (int part = 0; part < nbParts; ++part)
        {
            std::vector<PairData> subset;
            Model subsetModel = model;
            subsetModel.translations.clear();
            std::size_t nbRemoved = 0;
            for (std::size_t i = 0; i < pairs.size(); ++i)
            {
                const std::size_t nbUsed = std::min(maxMatches, pairs[i].inliers.size());
                std::vector<int> inliers;
                for (std::size_t k = 0; k < nbUsed; ++k)
                {
                    if (!isRemoved(pairs[i], pairs[i].inliers[k], part))
                    {
                        inliers.push_back(pairs[i].inliers[k]);
                    }
                }
                nbRemoved += nbUsed - inliers.size();
                if (inliers.size() >= minMatchesPerPair)
                {
                    subset.push_back(pairs[i]);
                    subset.back().inliers = std::move(inliers);
                    subsetModel.translations.push_back(model.translations[i]);
                }
            }
            if (nbRemoved == 0)
            {
                continue;
            }
            if (subset.empty())
            {
                return std::numeric_limits<double>::infinity();
            }
            JointFit partial(subset, subsetModel, maxMatches, pixels, lossScale, estimateDistortion);
            if (!partial.solve(50, 1e-7))
            {
                return std::numeric_limits<double>::infinity();
            }
            logFocals.push_back(subsetModel.logFocal);
        }
        if (logFocals.size() < 2)
        {
            // All the matches are in the same part
            return std::numeric_limits<double>::infinity();
        }
        const double count = static_cast<double>(logFocals.size());
        const double mean = std::accumulate(logFocals.begin(), logFocals.end(), 0.0) / count;
        double sum = 0.0;
        for (const double logFocal : logFocals)
        {
            sum += Square(logFocal - mean);
        }
        return std::sqrt(sum * (count - 1.0) / count);
    };

    const double regions = getDeviation(9, [&](const PairData& pair, int match, int part) { return getRegion(pair, match) == part; });
    // The removal of a view must leave at least one pair
    const double views = (nbViewGroups < 4) ? 0.0 : getDeviation(nbViewGroups, [&](const PairData& pair, int, int part) {
        return viewGroups.at(pair.viewI) == part || viewGroups.at(pair.viewJ) == part;
    });
    ALICEVISION_LOG_DEBUG("Focal length estimation: deviation when a part is removed: " << 100.0 * regions << " % (regions), " << 100.0 * views
                                                                                        << " % (views)");
    return std::max(regions, views);
}

/**
 * @brief Standard deviation of the log of the focal length due to the unknown error of the principal point.
 *
 * This error is the same in all the images: it is not visible in the matches, nor when a part of them is removed.
 *
 * @return infinity if a fit fails
 */
double getPrincipalPointDeviation(const std::vector<PairData>& pairs,
                                  const Model& model,
                                  std::size_t maxMatches,
                                  double pixels,
                                  double lossScale,
                                  bool estimateDistortion)
{
    double variance = 0.0;
    for (const Vec2& axis : {Vec2(1.0, 0.0), Vec2(0.0, 1.0)})
    {
        // The effect may be the same in both directions, so a single one is not enough to measure it
        for (const double sign : {-1.0, 1.0})
        {
            const Vec2 offset = sign * principalPointDeviation * axis;
            std::vector<PairData> shiftedPairs = pairs;
            for (PairData& pair : shiftedPairs)
            {
                pair.xI.colwise() += offset;
                pair.xJ.colwise() += offset;
            }
            Model shiftedModel = model;
            JointFit shifted(shiftedPairs, shiftedModel, maxMatches, pixels, lossScale, estimateDistortion);
            if (!shifted.solve(50, 1e-7))
            {
                return std::numeric_limits<double>::infinity();
            }
            variance += 0.5 * Square(shiftedModel.logFocal - model.logFocal);
        }
    }
    const double deviation = std::sqrt(variance);
    ALICEVISION_LOG_DEBUG("Focal length estimation: deviation due to the principal point: " << 100.0 * deviation << " %");
    return deviation;
}

/// Largest rotation between the two views of a pair, in degrees
double getMaxRotation(const std::vector<PairData>& pairs, const Model& model)
{
    double maxRotation = 0.0;
    for (const PairData& pair : pairs)
    {
        const std::array<double, 4>& qI = model.rotations.at(pair.viewI);
        const std::array<double, 4>& qJ = model.rotations.at(pair.viewJ);
        const Eigen::Quaterniond rotationI(qI[0], qI[1], qI[2], qI[3]);
        const Eigen::Quaterniond rotationJ(qJ[0], qJ[1], qJ[2], qJ[3]);
        maxRotation = std::max(maxRotation, rotationI.normalized().angularDistance(rotationJ.normalized()) * 180.0 / M_PI);
    }
    return maxRotation;
}

/// Result of the estimation, with or without distortion
struct FitResult
{
    bool valid = false;
    std::string message;
    Model model;
    std::vector<PairData> pairs;
    double logFocalDeviation = 0.0;
    double kappaDeviation = 0.0;
    double medianError = 0.0;
};

FitResult fit(std::vector<PairData> pairs,
              const std::vector<double>& starts,
              double pixels,
              double maxError,
              double maxUncertainty,
              bool estimateDistortion,
              std::mt19937& generator)
{
    FitResult result;
    const std::size_t nbInitialPairs = pairs.size();

    // Coarse fits from all the starting points, on a subset of the matches.
    // The wrong pairs may create a local minimum: once they are removed, start again without them
    struct Candidate
    {
        double cost = 0.0;
        Model model;
    };
    std::vector<Candidate> candidates;
    const int maxRestarts = 5;
    for (int restart = 0; restart <= maxRestarts; ++restart)
    {
        for (std::size_t i = 0; i < pairs.size(); ++i)
        {
            pairs[i].index = i;
        }

        candidates.clear();
        const std::size_t coarseMatches = std::clamp<std::size_t>(20000 / pairs.size(), minMatchesPerPair, 200);
        // A strong distortion needs its own starting points
        const std::vector<double> kappaStarts = estimateDistortion ? std::vector<double>{0.0, -0.06, 0.04} : std::vector<double>{0.0};
        for (std::size_t i = 0; i < starts.size() * kappaStarts.size(); ++i)
        {
            const double start = starts[i / kappaStarts.size()];
            Candidate candidate;
            candidate.model = initializeModel(pairs, start);
            candidate.model.kappa = kappaStarts[i % kappaStarts.size()];
            JointFit coarse(pairs, candidate.model, coarseMatches, pixels, 1.0, estimateDistortion);
            if (!coarse.solve(30, 1e-6))
            {
                continue;
            }
            candidate.cost = coarse.getCost();
            ALICEVISION_LOG_DEBUG("Focal length estimation: start " << start * pixels << " px -> " << std::exp(candidate.model.logFocal) * pixels
                                                                    << " px, kappa " << candidate.model.kappa << ", cost " << candidate.cost);
            candidates.push_back(std::move(candidate));
        }
        if (candidates.empty())
        {
            result.message = "the optimization failed";
            return result;
        }
        std::stable_sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) { return a.cost < b.cost; });
        result.model = candidates.front().model;

        std::vector<PairData> checkedPairs = pairs;
        Model checkedModel = result.model;
        updateInliers(checkedPairs, checkedModel, pixels, maxError, generator);
        if (checkedPairs.empty() || checkedPairs.size() == pairs.size())
        {
            break;
        }

        // Keep the inliers of the matrices: the ones of the model may be wrong
        std::vector<PairData> remainingPairs;
        for (const PairData& pair : checkedPairs)
        {
            remainingPairs.push_back(std::move(pairs[pair.index]));
        }
        pairs = std::move(remainingPairs);
        // The candidates must match the pairs
        if (restart == maxRestarts)
        {
            candidates.clear();
            result.model = checkedModel;
        }
    }

    // Fits on all the matches, the inliers are updated after each one
    const std::size_t maxMatches = std::clamp<std::size_t>(200000 / pairs.size(), 100, 2000);
    double sigma = 1.0;
    double finalCost = 0.0;
    const int nbRounds = 4;
    for (int round = 0; round < nbRounds; ++round)
    {
        sigma = updateInliers(pairs, result.model, pixels, maxError, generator);
        if (pairs.empty())
        {
            result.message = "no pair agrees with the model";
            return result;
        }

        // Efficiency of 95% of the Cauchy loss
        JointFit fine(pairs, result.model, maxMatches, pixels, 2.385 * sigma, estimateDistortion);
        const double previousFocal = result.model.logFocal;
        if (!fine.solve(50, 1e-6))
        {
            result.message = "the optimization failed";
            return result;
        }
        if (round + 1 < nbRounds && (round == 0 || std::abs(result.model.logFocal - previousFocal) > 1e-3))
        {
            continue;
        }
        if (!fine.solve(100, 1e-9))
        {
            result.message = "the optimization failed";
            return result;
        }
        finalCost = fine.getCost();
        if (!fine.computeUncertainty(result.logFocalDeviation, result.kappaDeviation))
        {
            result.message = "the motion gives no information on the focal length";
            return result;
        }
        break;
    }
    const double redundancy = std::sqrt(getFeatureRedundancy(pairs));
    result.logFocalDeviation *= redundancy;
    ALICEVISION_LOG_DEBUG("Focal length estimation: first order deviation " << 100.0 * result.logFocalDeviation << " %");
    result.kappaDeviation *= redundancy;

    std::vector<double> errors;
    for (std::size_t i = 0; i < pairs.size(); ++i)
    {
        for (const int match : pairs[i].inliers)
        {
            errors.push_back(std::abs(modelError(pairs[i], result.model, i, match, pixels)));
        }
    }
    result.medianError = median(errors);
    result.pairs = std::move(pairs);

    const double focal = std::exp(result.model.logFocal);
    if (focal < 1.02 * minFocal || focal > 0.98 * maxFocal)
    {
        result.message = "the focal length is out of bounds";
        return result;
    }
    if (result.model.kappa < 0.95 * minKappa || result.model.kappa > 0.95 * maxKappa)
    {
        result.message = "the distortion is out of bounds";
        return result;
    }
    if (2 * result.pairs.size() < nbInitialPairs)
    {
        result.message = "more than half of the pairs don't agree with the model";
        return result;
    }
    if (result.logFocalDeviation > maxUncertainty)
    {
        // Refused by the caller: the next checks are useless
        result.valid = true;
        return result;
    }

    // Another focal length which explains the matches as well. The coarse fits may have been stopped before their minimum:
    // continue the ones which are far from the result, on the same matches
    const double minDistance = std::max(0.1, 4.0 * result.logFocalDeviation);
    const int maxChecks = 3;
    int nbChecks = 0;
    for (Candidate& candidate : candidates)
    {
        const double coarseEvidence = 2.0 * (candidate.cost - candidates.front().cost) / Square(sigma);
        if (std::abs(candidate.model.logFocal - result.model.logFocal) < minDistance || coarseEvidence > 100.0 || nbChecks >= maxChecks)
        {
            continue;
        }
        ++nbChecks;

        std::vector<Vec3> translations;
        for (const PairData& pair : result.pairs)
        {
            translations.push_back(candidate.model.translations[pair.index]);
        }
        candidate.model.translations = std::move(translations);

        JointFit other(result.pairs, candidate.model, maxMatches, pixels, 2.385 * sigma, estimateDistortion);
        if (!other.solve(200, 1e-9))
        {
            continue;
        }
        const double evidence = 2.0 * (other.getCost() - finalCost) / Square(sigma);
        if (std::abs(candidate.model.logFocal - result.model.logFocal) > minDistance && evidence < 10.0 * Square(redundancy))
        {
            result.message = "ambiguous, another focal length explains the matches as well: " +
                             std::to_string(std::exp(candidate.model.logFocal) * pixels) + " px";
            return result;
        }
    }

    const double jackknifeDeviation = getJackknifeDeviation(result.pairs, result.model, maxMatches, pixels, 2.385 * sigma, estimateDistortion);
    const double centerDeviation =
      getPrincipalPointDeviation(result.pairs, result.model, maxMatches, pixels, 2.385 * sigma, estimateDistortion);
    // The error of the principal point is independent of the other ones
    result.logFocalDeviation = std::hypot(std::max(result.logFocalDeviation, jackknifeDeviation), centerDeviation);
    if (!std::isfinite(result.logFocalDeviation))
    {
        result.logFocalDeviation = 0.0;
        result.message = "the matches are not spread enough to check the focal length";
        return result;
    }

    result.valid = true;
    return result;
}

}  // namespace

FocalLengthEstimation estimateFocalLength(const std::vector<FocalLengthPair>& pairs,
                                          double halfDiagonal,
                                          double initialFocal,
                                          const FocalLengthEstimatorParams& params,
                                          std::mt19937& generator)
{
    FocalLengthEstimation estimation;

    std::size_t nbStaticPairs = 0;
    std::vector<PairData> prepared = preparePairs(pairs, halfDiagonal, params.maxError, generator, nbStaticPairs);
    if (nbStaticPairs > 0)
    {
        ALICEVISION_LOG_INFO("Focal length estimation: " << nbStaticPairs << " pairs are ignored, their matches barely move.");
    }
    if (prepared.empty())
    {
        estimation.message = (nbStaticPairs > 0) ? "the camera does not move enough" : "no pair with enough matches";
        return estimation;
    }
    if (!filterPairsWithLoops(prepared))
    {
        estimation.message = "most of the pairs are not consistent with each other";
        return estimation;
    }
    prepared = selectPairs(std::move(prepared), params.maxPairs);

    const std::vector<double> starts = getInitialFocals(prepared, initialFocal / halfDiagonal);
    const FitResult result = fit(prepared, starts, halfDiagonal, params.maxError, params.maxUncertainty, params.estimateDistortion, generator);

    // k1 is relative to the camera plane
    const auto toK1 = [](double kappa, double logFocal) { return kappa * std::exp(2.0 * logFocal); };
    const auto cornerDisplacement = [&](double kappa) { return (undistortRadius(1.0, kappa) - 1.0) * halfDiagonal; };

    std::set<IndexT> views;
    for (const PairData& pair : result.pairs)
    {
        views.insert(pair.viewI);
        views.insert(pair.viewJ);
        estimation.nbMatches += pair.inliers.size();
    }
    estimation.nbPairs = result.pairs.size();
    estimation.nbViews = views.size();
    estimation.message = result.message;
    estimation.focal = std::exp(result.model.logFocal) * halfDiagonal;
    estimation.focalUncertainty = result.logFocalDeviation;
    estimation.k1 = toK1(result.model.kappa, result.model.logFocal);
    estimation.k1Uncertainty = toK1(result.kappaDeviation, result.model.logFocal);
    estimation.cornerDisplacement = cornerDisplacement(result.model.kappa);
    estimation.medianError = result.medianError;
    if (!result.valid)
    {
        return estimation;
    }
    if (result.logFocalDeviation > params.maxUncertainty)
    {
        std::ostringstream message;
        message << "the focal length is too uncertain, the motion or the matches don't give enough information (the camera rotates by "
                << std::fixed << std::setprecision(1) << getMaxRotation(result.pairs, result.model)
                << " degrees at most between two images, and a translation gives no information)";
        estimation.message = message.str();
    }
    else
    {
        estimation.success = true;
    }

    // An ignored distortion gives a wrong focal length, which is not always visible in the uncertainty
    if (!params.estimateDistortion && !params.isDistortionCalibrated)
    {
        const FitResult distorted = fit(prepared, starts, halfDiagonal, params.maxError, params.maxUncertainty, true, generator);
        const double displacement = cornerDisplacement(distorted.model.kappa);
        if (!distorted.valid && estimation.success)
        {
            estimation.success = false;
            estimation.message = "the distortion can't be checked: " + distorted.message;
        }
        // If both fits are too uncertain, the distortion only compensates for the lack of information
        const bool isInformative = estimation.success || distorted.logFocalDeviation <= params.maxUncertainty;
        if (distorted.valid && isInformative && std::abs(distorted.model.kappa) > 4.0 * distorted.kappaDeviation && std::abs(displacement) > 1.0)
        {
            estimation.distortionDetected = true;
            estimation.cornerDisplacement = displacement;
            if (std::abs(distorted.model.logFocal - result.model.logFocal) > maxDistortionBias)
            {
                estimation.success = false;
                estimation.message = "the images have a distortion which is not estimated, and the focal length would be wrong";
            }
        }
    }

    return estimation;
}

}  // namespace sfm
}  // namespace aliceVision
