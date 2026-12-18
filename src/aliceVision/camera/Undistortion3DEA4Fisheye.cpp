// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "Undistortion3DEA4Fisheye.hpp"

#include <cmath>
#include <limits>

namespace aliceVision {
namespace camera {

namespace {

/// Below this radius, the tan step is the identity
constexpr double smallRadius = 1e-12;

/// Does a point at radius r have a rectilinear image (r / F below 90 degrees, F positive) ?
bool isInTanStepDomain(double F, double r)
{
    return F > 0.0 && r / F < M_PI_2;
}

}  // namespace

Vec2 Undistortion3DEAnamorphic4Fisheye::tanStep(const Vec2& u) const
{
    const double F = _undistortionParams[13];
    const double r = u.norm();

    if (!isInTanStepDomain(F, r))
    {
        return Vec2::Constant(std::numeric_limits<double>::quiet_NaN());
    }

    if (r < smallRadius)
    {
        return u;
    }

    return u * (F * std::tan(r / F) / r);
}

Eigen::Matrix2d Undistortion3DEAnamorphic4Fisheye::getDerivativeTanStepWrtPoint(const Vec2& u) const
{
    const double F = _undistortionParams[13];
    const double r = u.norm();

    if (!isInTanStepDomain(F, r))
    {
        return Eigen::Matrix2d::Constant(std::numeric_limits<double>::quiet_NaN());
    }

    if (r < smallRadius)
    {
        return Eigen::Matrix2d::Identity();
    }

    // u' = u * g(r), g(r) = F * tan(r / F) / r
    const double t = std::tan(r / F);
    const double c = std::cos(r / F);
    const double g = F * t / r;
    const double dg_dr = (1.0 / (c * c) - g) / r;

    return g * Eigen::Matrix2d::Identity() + dg_dr * u * u.transpose() / r;
}

Vec2 Undistortion3DEAnamorphic4Fisheye::undistortNormalized(const Vec2& p) const
{
    return tanStep(Undistortion3DEAnamorphic4::undistortNormalized(p));
}

Eigen::Matrix<double, 2, 2> Undistortion3DEAnamorphic4Fisheye::getDerivativeUndistortNormalizedwrtPoint(const Vec2& p) const
{
    const Vec2 u = Undistortion3DEAnamorphic4::undistortNormalized(p);

    return getDerivativeTanStepWrtPoint(u) * Undistortion3DEAnamorphic4::getDerivativeUndistortNormalizedwrtPoint(p);
}

Eigen::Matrix<double, 2, Eigen::Dynamic> Undistortion3DEAnamorphic4Fisheye::getDerivativeUndistortNormalizedwrtParameters(const Vec2& p) const
{
    const double F = _undistortionParams[13];
    const Vec2 u = Undistortion3DEAnamorphic4::undistortNormalized(p);
    const double r = u.norm();

    Eigen::Matrix<double, 2, Eigen::Dynamic> J(2, 14);
    if (!isInTanStepDomain(F, r))
    {
        J.setConstant(std::numeric_limits<double>::quiet_NaN());
        return J;
    }

    J.block<2, 13>(0, 0) = getDerivativeTanStepWrtPoint(u) * Undistortion3DEAnamorphic4::getDerivativeUndistortNormalizedwrtParameters(p);

    if (r < smallRadius)
    {
        J.col(13).setZero();
    }
    else
    {
        // d(F * tan(r / F)) / dF
        const double c = std::cos(r / F);
        const double dRadius_dF = std::tan(r / F) - (r / F) / (c * c);
        J.col(13) = (u / r) * dRadius_dF;
    }

    return J;
}

Vec2 Undistortion3DEAnamorphic4Fisheye::inverseNormalized(const Vec2& p) const
{
    const double F = _undistortionParams[13];
    if (F <= 0.0)
    {
        return Vec2::Constant(std::numeric_limits<double>::quiet_NaN());
    }

    // Undo the tan step in closed form
    Vec2 u = p;
    const double rp = p.norm();
    if (rp >= smallRadius)
    {
        u = p * (F * std::atan(rp / F) / rp);
    }

    // Undo 3deanamorphic4 (Newton). The base functions are called explicitly: the overrides include the tan step.
    const double epsilon = 1e-8;
    Vec2 distorted_value = u;

    Vec2 diff = Undistortion3DEAnamorphic4::undistortNormalized(distorted_value) - u;

    int iter = 0;
    while (diff.norm() > epsilon)
    {
        distorted_value =
          distorted_value - Undistortion3DEAnamorphic4::getDerivativeUndistortNormalizedwrtPoint(distorted_value).inverse() * diff;
        diff = Undistortion3DEAnamorphic4::undistortNormalized(distorted_value) - u;
        iter++;
        if (iter > 100)
        {
            break;
        }
    }

    return distorted_value;
}

Eigen::Matrix2d Undistortion3DEAnamorphic4Fisheye::getResidualScaling(const Vec2& undistortedPixel) const
{
    const double F = _undistortionParams[13];
    const double pa = _isDesqueezed ? 1.0 : _pixelAspectRatio;
    const Vec2 center = getCenter();

    // Undistorted point in the units of the model (after the tan step): r' = F * tan(r / F)
    const Vec2 up((undistortedPixel.x() - center.x()) / _diagonal, (undistortedPixel.y() - center.y()) / (pa * _diagonal));
    const double rp = up.norm();
    if (rp < 1e-12 || F <= 0.0)
    {
        return Eigen::Matrix2d::Identity();
    }

    // With rho = r' / F = tan(r / F): 1 / cos^2(r / F) = 1 + rho^2 and tan(r / F) / (r / F) = rho / atan(rho)
    const double rho = rp / F;
    const double radial = 1.0 + rho * rho;
    const double tangential = rho / std::atan(rho);

    const Vec2 er = up / rp;
    const Vec2 et(-er.y(), er.x());

    return radial * er * er.transpose() + tangential * et * et.transpose();
}

}  // namespace camera
}  // namespace aliceVision
