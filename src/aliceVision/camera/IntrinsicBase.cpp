// This file is part of the AliceVision project.
// Copyright (c) 2023 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "IntrinsicBase.hpp"

#include <aliceVision/stl/hash.hpp>

#include <vector>

namespace aliceVision {
namespace camera {

bool IntrinsicBase::operator==(const IntrinsicBase& other) const
{
    return _w == other._w && _h == other._h && _sensorWidth == other._sensorWidth && _sensorHeight == other._sensorHeight &&
           _serialNumber == other._serialNumber && _initializationMode == other._initializationMode && getType() == other.getType();
}

Vec3 IntrinsicBase::backprojectTransform(const Vec2& pt2D, bool applyUndistortion, const geometry::Pose3& pose, double depth) const
{
    const Vec2 pt2D_cam = ima2cam(pt2D);
    const Vec2 pt2D_undist = applyUndistortion ? removeDistortion(pt2D_cam) : pt2D_cam;

    const Vec3 pt3d = depth * toUnitSphere(pt2D_undist);
    const Vec3 output = pose.inverse()(pt3d);
    return output;
}

Vec3 IntrinsicBase::backProjectUnit(const Vec2& pt2D) const
{
    const Vec2 ptMeters = ima2cam(pt2D);
    const Vec2 ptUndist = removeDistortion(ptMeters);
    const Vec3 ptSphere = toUnitSphere(ptUndist);

    return ptSphere;
}

double IntrinsicBase::pixelToAngle(double pixels) const
{
    const Vec2 center(w() * 0.5, h() * 0.5);
    const Vec3 b0 = backProjectUnit(center).normalized();
    const Vec3 bx = backProjectUnit(center + Vec2(pixels, 0.0)).normalized();
    const Vec3 by = backProjectUnit(center + Vec2(0.0, pixels)).normalized();
    const double angleX = std::atan2(b0.cross(bx).norm(), b0.dot(bx));
    const double angleY = std::atan2(b0.cross(by).norm(), b0.dot(by));
    return std::max(angleX, angleY);
}

double IntrinsicBase::getSolidAngle() const
{
    // The image is divided in cells, small enough to be considered as flat on the unit sphere
    const int nbCells = 32;
    const int nbVertices = nbCells + 1;

    // Each vertex is shared by up to 4 cells, and removing the distortion may be iterative: compute its ray only once
    std::vector<Vec3> rays;
    rays.reserve(nbVertices * nbVertices);
    for (int y = 0; y < nbVertices; ++y)
    {
        for (int x = 0; x < nbVertices; ++x)
        {
            rays.push_back(backProjectUnit(Vec2(double(w()) * x / nbCells, double(h()) * y / nbCells)).normalized());
        }
    }
    const auto ray = [&](int x, int y) -> const Vec3& { return rays[y * nbVertices + x]; };

    double solidAngle = 0.0;
    for (int y = 0; y < nbCells; ++y)
    {
        for (int x = 0; x < nbCells; ++x)
        {
            const Vec2 cellCenter(double(w()) * (x + 0.5) / nbCells, double(h()) * (y + 0.5) / nbCells);
            if (!isInsideImageCircle(cellCenter))
            {
                continue;
            }

            const Vec3 diagonal1 = ray(x + 1, y + 1) - ray(x, y);
            const Vec3 diagonal2 = ray(x, y + 1) - ray(x + 1, y);
            solidAngle += 0.5 * diagonal1.cross(diagonal2).norm();
        }
    }

    return std::min(solidAngle, 4.0 * M_PI);
}

double IntrinsicBase::getMaximalArc() const
{
    const int nbSegments = 32;
    const auto arcLength = [&](const Vec2& start, const Vec2& end) {
        double length = 0.0;
        Vec3 previous = backProjectUnit(start).normalized();
        for (int i = 1; i <= nbSegments; ++i)
        {
            const Vec3 current = backProjectUnit(start + (end - start) * (double(i) / nbSegments)).normalized();
            if (isInsideImageCircle(start + (end - start) * ((i - 0.5) / nbSegments)))
            {
                length += std::atan2(previous.cross(current).norm(), previous.dot(current));
            }
            previous = current;
        }
        return length;
    };

    const double width = w();
    const double height = h();
    const double diagonals = std::max(arcLength(Vec2(0.0, 0.0), Vec2(width, height)), arcLength(Vec2(width, 0.0), Vec2(0.0, height)));
    const double centerLines =
      std::max(arcLength(Vec2(0.0, 0.5 * height), Vec2(width, 0.5 * height)), arcLength(Vec2(0.5 * width, 0.0), Vec2(0.5 * width, height)));

    return std::min(std::max(diagonals, centerLines), 2.0 * M_PI);
}

Vec4 IntrinsicBase::getCartesianfromSphericalCoordinates(const Vec3& pt)
{
    Vec4 rpt;
    rpt.x() = pt(0);
    rpt.y() = pt(1);
    rpt.z() = 1.0;
    rpt.w() = pt(2);

    return rpt;
}

Eigen::Matrix<double, 4, 3> IntrinsicBase::getDerivativeCartesianfromSphericalCoordinates([[maybe_unused]] const Vec3& pt)
{
    Eigen::Matrix<double, 4, 3> ret = Eigen::Matrix<double, 4, 3>::Zero();

    ret(0, 0) = 1.0;
    ret(1, 1) = 1.0;
    ret(3, 2) = 1.0;

    return ret;
}

bool IntrinsicBase::isVisible(const Vec2& pix) const
{
    if (pix(0) < 0 || pix(0) >= _w || pix(1) < 0 || pix(1) >= _h)
    {
        return false;
    }

    return true;
}

bool IntrinsicBase::isVisible(const Vec2f& pix) const
{
    if (pix(0) < 0 || pix(0) >= _w || pix(1) < 0 || pix(1) >= _h)
    {
        return false;
    }

    return true;
}

float IntrinsicBase::getMaximalDistortion([[maybe_unused]] double minRadius, double maxRadius) const
{
    /* Without distortion, obvious*/
    return maxRadius;
}

std::size_t IntrinsicBase::hashValue() const
{
    std::size_t seed = 0;
    stl::hash_combine(seed, static_cast<int>(this->getType()));
    stl::hash_combine(seed, _w);
    stl::hash_combine(seed, _h);
    stl::hash_combine(seed, _sensorWidth);
    stl::hash_combine(seed, _sensorHeight);
    stl::hash_combine(seed, _serialNumber);

    const std::vector<double> params = this->getParameters();
    for (double param : params)
    {
        stl::hash_combine(seed, param);
    }

    return seed;
}

void IntrinsicBase::rescale(float factorW, float factorH)
{
    _w = static_cast<unsigned int>(floor(static_cast<float>(_w) * factorW));
    _h = static_cast<unsigned int>(floor(static_cast<float>(_h) * factorH));
}

}  // namespace camera
}  // namespace aliceVision
