// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/feature/PointFeature.hpp>
#include <aliceVision/numeric/numeric.hpp>

#include <algorithm>
#include <cstddef>

namespace aliceVision {
namespace feature {

/// Number of features of a square marker: its center, then its 4 corners
constexpr std::size_t squareMarkerNbPoints = 5;

/**
 * @brief Add the 5 features (center and 4 corners) of a square marker (AprilTag, ArUco) to the regions.
 *
 * The descriptor has one dimension per (point, marker id) pair: the dimension "id + pointIndex * nbIds" is set to 255
 * and all the other ones to 0, where nbIds is the number of markers of the family and pointIndex is
 * 0 for the center, then 1 to 4 for the corners in the given order.
 *
 * @param[in,out] regions The regions, whose descriptor length is 5 * nbIds
 * @param[in] id The identifier of the marker in its family
 * @param[in] c0 First corner
 * @param[in] c1 Second corner
 * @param[in] c2 Third corner, opposite to the first one
 * @param[in] c3 Fourth corner, opposite to the second one
 * @return false if the identifier is out of range (nothing is added)
 */
template<class RegionsT>
bool addSquareMarker(RegionsT& regions, std::size_t id, const Vec2& c0, const Vec2& c1, const Vec2& c2, const Vec2& c3)
{
    const std::size_t nbIds = regions.DescriptorLength() / squareMarkerNbPoints;
    if (id >= nbIds)
    {
        return false;
    }

    // compute center point as the intersection of the two diagonals
    const double denominator = ((c0[0] - c2[0]) * (c1[1] - c3[1]) - (c0[1] - c2[1]) * (c1[0] - c3[0]));
    const Vec2 center(((c0[0] * c2[1] - c0[1] * c2[0]) * (c1[0] - c3[0]) - (c0[0] - c2[0]) * (c1[0] * c3[1] - c1[1] * c3[0])) / denominator,
                      ((c0[0] * c2[1] - c0[1] * c2[0]) * (c1[1] - c3[1]) - (c0[1] - c2[1]) * (c1[0] * c3[1] - c1[1] * c3[0])) / denominator);
    const Vec2 points[squareMarkerNbPoints] = {center, c0, c1, c2, c3};

    // compute scale from max side length and diagonals (divided by square root of 2):
    const double scale =
      0.5 * std::max({(c0 - c1).norm(), (c1 - c2).norm(), (c2 - c3).norm(), (c3 - c0).norm(), 0.707 * (c0 - c2).norm(), 0.707 * (c3 - c1).norm()});
    // ignore orientation for now:
    const float orientation = 0.0f;

    for (std::size_t j = 0; j < squareMarkerNbPoints; ++j)
    {
        typename RegionsT::DescriptorT desc;
        std::fill(desc.getData(), desc.getData() + desc.size(), (unsigned char)0);
        desc[id + j * nbIds] = (unsigned char)255;
        regions.Descriptors().push_back(desc);
        regions.Features().push_back(PointFeature(points[j][0], points[j][1], scale, orientation));
    }
    return true;
}

}  // namespace feature
}  // namespace aliceVision
