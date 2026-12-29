// This file is part of the AliceVision project.
// Copyright (c) 2024 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once


#include <aliceVision/camera/camera.hpp>
#include <aliceVision/multiview/relativePose/Essential5PSolver.hpp>
#include <Eigen/Dense>

namespace aliceVision {
namespace multiview {
namespace relativePose {

class RelativeSphericalKernel
{
public:
    using ModelT = robustEstimation::Mat3Model;

public:
    RelativeSphericalKernel(const camera::IntrinsicBase & camera1, 
                            const camera::IntrinsicBase & camera2, 
                            const std::vector<Eigen::Vector2d> & observations1, 
                            const std::vector<Eigen::Vector2d> & observations2) 
    : _camera1(camera1), 
      _camera2(camera2)
    {
        for (const auto & pt : observations1)
        {
            _liftedObservations1.push_back(camera1.toUnitSphere(camera1.removeDistortion(camera1.ima2cam(pt))));
        }

        for (const auto & pt : observations2)
        {
            _liftedObservations2.push_back(camera2.toUnitSphere(camera2.removeDistortion(camera2.ima2cam(pt))));
        }

        // A random match is accepted when it lies in a band of half width error around the epipolar line.
        // On the unit sphere, the area of this band is (2 * error * length of the line), and the area of the image is its solid angle:
        //     P(error) = 2 * error * length / solidAngle = alpha0 * error
        // The length depends on the match, the longest possible one is used for all of them: P is an upper bound.
        _logalpha0 = std::log10(2.0 * camera2.getMaximalArc() / camera2.getSolidAngle());
    }

    /**
     * @brief Return the minimum number of required samples for the solver
     * @return minimum number of required samples
     */
    std::size_t getMinimumNbRequiredSamples() const
    {
        return 5;
    }

    /**
     * @brief Return the minimum number of required samples for the solver Ls
     * @return minimum number of required samples
     */
    std::size_t getMinimumNbRequiredSamplesLS() const
    {
        return 5;
    }

    /**
     * @brief Return the maximum number of models for the solver
     * @return maximum number of models
     */
    std::size_t getMaximumNbModels() const
    {
        return 10;
    }

    /**
     * @brief The number of elements in the data.
     * @return the number of elements in the data.
     */
    std::size_t nbSamples() const
    {
        return _liftedObservations1.size();
    }

    /**
     * @brief Get the log10 of alpha0, where (alpha0 * error) is the probability of a random match to have
     * an angular error (in radians) lower than error. See errorVectorDimension() for the power of the error.
     * @return logalpha0
     */
    double logalpha0() const
    {
        return _logalpha0;
    }

    double errorVectorDimension() const
    {
        return 1.0;
    }

    /**
     * @brief This function is called to estimate the model from the minimum number
     * of sample \p minSample (i.e. minimal problem solver).
     * @param[in] samples A vector containing the indices of the data to be used for
     * the minimal estimation.
     * @param[out] models The model(s) estimated by the minimal solver.
     */
    void fit(const std::vector<std::size_t>& samples, std::vector<robustEstimation::Mat3Model>& models) const
    {
        Mat x1(3, 5);
        Mat x2(3, 5);

        for (int pos = 0; pos < 5; pos++)
        {
            size_t id = samples[pos];
            x1.col(pos) = _liftedObservations1[id];
            x2.col(pos) = _liftedObservations2[id];
        }

        _solver.solve(x1, x2, models);
    }


    /**
     * @brief Function that computes the estimation error for a given model and all the elements.
     * @param[in] model The model to consider.
     * @param[out] vec_errors The vector containing all the estimation errors for every element.
     */
    void errors(const robustEstimation::Mat3Model & model, std::vector<double>& errors) const 
    {
        Eigen::Matrix3d E = model.getMatrix();

        for (int idx = 0; idx < _liftedObservations1.size(); idx++)
        {
            const Vec3 x1 = _liftedObservations1[idx];
            const Vec3 x2 = _liftedObservations2[idx];

            const Vec3 x = (E * x1).normalized();

            errors[idx] = std::abs(std::asin(x2.dot(x)));
        }
    }

private:
    const camera::IntrinsicBase & _camera1;
    const camera::IntrinsicBase & _camera2; 
    /// log10 of the probability of a random match to be closer than 1 radian to its epipolar plane,
    /// extrapolated from small errors (it may be positive). Constant for a given second camera.
    double _logalpha0 = 0.0;
    
    std::vector<Eigen::Vector3d> _liftedObservations1;
    std::vector<Eigen::Vector3d> _liftedObservations2;
    multiview::relativePose::Essential5PSolver _solver;
};

}  // namespace resection
}  // namespace multiview
}  // namespace aliceVision
