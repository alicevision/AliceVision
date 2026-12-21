// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/camera/Undistortion3DEA4.hpp>
#include <aliceVision/numeric/numeric.hpp>

namespace aliceVision {
namespace camera {

/**
 * @brief 3DE anamorphic degree 4 followed by an equidistant to rectilinear step, for very wide anamorphic lenses.
 *
 * The output u of the 3deanamorphic4 model (isotropic: desqueezed offset from the center divided by the diagonal)
 * is mapped to u' = u * F * tan(|u| / F) / |u|. Parameters: the 13 parameters of 3deanamorphic4, then F (index 13),
 * in the units of u. As F grows, the model tends to 3deanamorphic4. Points with |u| / F >= pi / 2 have no
 * rectilinear image: their undistortion is NaN.
 */
class Undistortion3DEAnamorphic4Fisheye : public Undistortion3DEAnamorphic4
{
  public:
    /**
     * @brief Default constructor, (almost) no distortion: F is large enough for the tan step to be negligible.
     */
    Undistortion3DEAnamorphic4Fisheye(int width, int height)
      : Undistortion3DEAnamorphic4(width, height)
    {
        _undistortionParams = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1e6};
    }

    EUNDISTORTION getType() const override
    {
        return EUNDISTORTION::UNDISTORTION_3DEANAMORPHIC4FISHEYE;
    }

    Undistortion* clone() const override
    {
        return new Undistortion3DEAnamorphic4Fisheye(*this);
    }

    Vec2 undistortNormalized(const Vec2& p) const override;

    Eigen::Matrix<double, 2, 2> getDerivativeUndistortNormalizedwrtPoint(const Vec2& p) const override;

    Eigen::Matrix<double, 2, Eigen::Dynamic> getDerivativeUndistortNormalizedwrtParameters(const Vec2& p) const override;

    /// add distortion (return p' such that undisto(p') = p)
    Vec2 inverseNormalized(const Vec2& p) const override;

    bool hasResidualScaling() const override
    {
        return true;
    }

    /// Radial stretch 1 / cos^2(r / F), tangential stretch tan(r / F) / (r / F), computed from the undistorted pixel
    Eigen::Matrix2d getResidualScaling(const Vec2& undistortedPixel) const override;

    virtual ~Undistortion3DEAnamorphic4Fisheye() = default;

  private:
    /// Equidistant to rectilinear step applied to the output of 3deanamorphic4
    Vec2 tanStep(const Vec2& u) const;

    /// Jacobian of tanStep with respect to u
    Eigen::Matrix2d getDerivativeTanStepWrtPoint(const Vec2& u) const;
};

}  // namespace camera
}  // namespace aliceVision
