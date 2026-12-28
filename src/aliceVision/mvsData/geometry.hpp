// This file is part of the AliceVision project.
// Copyright (c) 2017 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/numeric/numeric.hpp>
#include <aliceVision/stl/hash.hpp>

#include <cmath>

namespace aliceVision {

struct Vec3Hash
{
    std::size_t operator()(const Vec3& p) const noexcept
    {
        std::size_t seed = 0;
        stl::hash_combine(seed, p.x());
        stl::hash_combine(seed, p.y());
        stl::hash_combine(seed, p.z());
        return seed;
    }
};

/**
 * @brief Normalized copy of a vector, NaN if the vector is null.
 * @note Eigen's normalized() returns a null vector instead. The meshing relies on NaN to reject degenerate triangles.
 */
template<class Derived>
inline typename Derived::PlainObject unitVector(const Eigen::MatrixBase<Derived>& v)
{
    const typename Derived::PlainObject value = v;
    return value / value.norm();
}

/// Projection of the vector a on the vector e
inline Vec3 proj(const Vec3& e, const Vec3& a)
{
    return e * (e.dot(a) / e.dot(e));
}

inline double tripleProduct(const Vec3& a, const Vec3& b, const Vec3& c)
{
    return a.dot(b.cross(c));
}

/**
 * @brief Solid angle of a tetrahedron. It takes 3 vectors OA, OB, AC to define the solid angle define by the triangle ABC around the point O.
 * @see The Solid Angle of a Plane Triangle, A. Van Oosterom, J. Strackee, 1983. DOI: 10.1109/TBME.1983.325207
 */
double tetrahedronSolidAngle(const Vec3& oa, const Vec3& ob, const Vec3& oc);

/**
 * @brief Inverse of a matrix, or a null matrix if its determinant is NaN or too small.
 * @note Eigen's inverse() returns infinite or NaN values instead.
 */
Mat3 inverseOrZero(const Mat3& m);

/**
 * @brief Decompose a projection matrix P = K * [R | -R * C].
 *
 * K is upper triangular, with a positive diagonal and K(2, 2) = 1. The signs go to R, so its determinant may be -1.
 *
 * @throws std::runtime_error if the camera is affine or if the 3x3 part of the matrix is singular
 */
void decomposeProjectionMatrix(const Mat34& P, Mat3& K, Mat3& R, Vec3& C);

#define GETICAMVALUE(iCamArr, iCam, x, y) iCamArr[iCam * 3 * 3 + x * 3 + y]

#define ORIENT_2D(a, b, c) ((a.x() - c.x()) * (b.y() - c.y()) - (a.y() - c.y()) * (b.x() - c.x()))

#define INTERSECTION_TEST_VERTEX(P1, Q1, R1, P2, Q2, R2)                                                                                             \
    {                                                                                                                                                \
        if (ORIENT_2D(R2, P2, Q1) > 0.0f)                                                                                                            \
            if (ORIENT_2D(R2, Q2, Q1) < 0.0f)                                                                                                        \
                if (ORIENT_2D(P1, P2, Q1) > 0.0f)                                                                                                    \
                {                                                                                                                                    \
                    if (ORIENT_2D(P1, Q2, Q1) < 0.0f)                                                                                                \
                        return true;                                                                                                                 \
                    else                                                                                                                             \
                        return false;                                                                                                                \
                }                                                                                                                                    \
                else                                                                                                                                 \
                {                                                                                                                                    \
                    if (ORIENT_2D(P1, P2, R1) > 0.0f)                                                                                                \
                        if (ORIENT_2D(Q1, R1, P2) > 0.0f)                                                                                            \
                            return true;                                                                                                             \
                        else                                                                                                                         \
                            return false;                                                                                                            \
                    else                                                                                                                             \
                        return false;                                                                                                                \
                }                                                                                                                                    \
            else if (ORIENT_2D(P1, Q2, Q1) < 0.0f)                                                                                                   \
                if (ORIENT_2D(R2, Q2, R1) < 0.0f)                                                                                                    \
                    if (ORIENT_2D(Q1, R1, Q2) > 0.0f)                                                                                                \
                        return true;                                                                                                                 \
                    else                                                                                                                             \
                        return false;                                                                                                                \
                else                                                                                                                                 \
                    return false;                                                                                                                    \
            else                                                                                                                                     \
                return false;                                                                                                                        \
        else if (ORIENT_2D(R2, P2, R1) > 0.0f)                                                                                                       \
            if (ORIENT_2D(Q1, R1, R2) > 0.0f)                                                                                                        \
                if (ORIENT_2D(P1, P2, R1) > 0.0f)                                                                                                    \
                    return true;                                                                                                                     \
                else                                                                                                                                 \
                    return false;                                                                                                                    \
            else if (ORIENT_2D(Q1, R1, Q2) > 0.0f)                                                                                                   \
            {                                                                                                                                        \
                if (ORIENT_2D(R2, R1, Q2) > 0.0f)                                                                                                    \
                    return true;                                                                                                                     \
                else                                                                                                                                 \
                    return false;                                                                                                                    \
            }                                                                                                                                        \
            else                                                                                                                                     \
                return false;                                                                                                                        \
        else                                                                                                                                         \
            return false;                                                                                                                            \
    };

#define INTERSECTION_TEST_EDGE(P1, Q1, R1, P2, Q2, R2)                                                                                               \
    {                                                                                                                                                \
        if (ORIENT_2D(R2, P2, Q1) > 0.0f)                                                                                                            \
        {                                                                                                                                            \
            if (ORIENT_2D(P1, P2, Q1) > 0.0f)                                                                                                        \
            {                                                                                                                                        \
                if (ORIENT_2D(P1, Q1, R2) > 0.0f)                                                                                                    \
                    return true;                                                                                                                     \
                else                                                                                                                                 \
                    return false;                                                                                                                    \
            }                                                                                                                                        \
            else                                                                                                                                     \
            {                                                                                                                                        \
                if (ORIENT_2D(Q1, R1, P2) > 0.0f)                                                                                                    \
                {                                                                                                                                    \
                    if (ORIENT_2D(R1, P1, P2) > 0.0f)                                                                                                \
                        return true;                                                                                                                 \
                    else                                                                                                                             \
                        return false;                                                                                                                \
                }                                                                                                                                    \
                else                                                                                                                                 \
                    return false;                                                                                                                    \
            }                                                                                                                                        \
        }                                                                                                                                            \
        else                                                                                                                                         \
        {                                                                                                                                            \
            if (ORIENT_2D(R2, P2, R1) > 0.0f)                                                                                                        \
            {                                                                                                                                        \
                if (ORIENT_2D(P1, P2, R1) > 0.0f)                                                                                                    \
                {                                                                                                                                    \
                    if (ORIENT_2D(P1, R1, R2) > 0.0f)                                                                                                \
                        return true;                                                                                                                 \
                    else                                                                                                                             \
                    {                                                                                                                                \
                        if (ORIENT_2D(Q1, R1, R2) > 0.0f)                                                                                            \
                            return true;                                                                                                             \
                        else                                                                                                                         \
                            return false;                                                                                                            \
                    }                                                                                                                                \
                }                                                                                                                                    \
                else                                                                                                                                 \
                    return false;                                                                                                                    \
            }                                                                                                                                        \
            else                                                                                                                                     \
                return false;                                                                                                                        \
        }                                                                                                                                            \
    }

bool ccw_tri_tri_intersection_2d(const Vec2& p1, const Vec2& q1, const Vec2& r1, const Vec2& p2, const Vec2& q2, const Vec2& r2);
bool TrianglesOverlap(const Vec2* t1, const Vec2* t2);

double pointLineDistance3D(const Vec3& point, const Vec3& linePoint, const Vec3& lineVectNormalized);
Vec3 closestPointToLine3D(const Vec3* point, const Vec3* linePoint, const Vec3* lineVectNormalized);
double pointPlaneDistance(const Vec3& point, const Vec3& planePoint, const Vec3& planeNormal);

double orientedPointPlaneDistance(const Vec3& point, const Vec3& planePoint, const Vec3& planeNormal);
void computeRotCS(Vec3* xax, Vec3* yax, const Vec3* n);
bool lineLineIntersect(double* k, double* l, Vec3* llis, Vec3* lli1, Vec3* lli2, const Vec3& p1, const Vec3& p2, const Vec3& p3, const Vec3& p4);
bool lineLineIntersectLeft(Vec3& out, const Vec3& p1, const Vec3& p2, const Vec3& p3, const Vec3& p4);
bool lineLineIntersect(Vec3& out, const Vec3& p1, const Vec3& v1, const Vec3& p2, const Vec3& v2);
Vec3 linePlaneIntersect(const Vec3& linePoint, const Vec3& lineVect, const Vec3& planePoint, const Vec3& planeNormal);
void linePlaneIntersect(Vec3* out, const Vec3* linePoint, const Vec3* lineVect, const Vec3* planePoint, const Vec3* planeNormal);

double angleBetwV1andV2(const Vec3& iV1, const Vec3& iV2);
double angleBetwABandAC(const Vec3& A, const Vec3& B, const Vec3& C);

void rotPointAroundVect(double* out, const double* X, const double* vect, const double angle);
void rotPointAroundVect(Vec3* out, const Vec3* X, const Vec3* vect, const double angle);
Vec2 getLineTriangleIntersectBarycCoords(Vec3* P, const Vec3* A, const Vec3* B, const Vec3* C, const Vec3* linePoint, const Vec3* lineVect);
bool isLineInTriangle(Vec3* P, const Vec3* A, const Vec3* B, const Vec3* C, const Vec3* linePoint, const Vec3* lineVect);
bool isLineSegmentInTriangle(Vec3& lpi, const Vec3& A, const Vec3& B, const Vec3& C, const Vec3& linePoint1, const Vec3& linePoint2);

// P = A + u * (C - A) + v * (B - A)
Vec2 computeBarycentricCoordinates(const Vec2& A, const Vec2& B, const Vec2& C, const Vec2& P);
bool isPointInTriangle(const Vec2& barycUv);
bool isPointInTriangle(const Vec2& A, const Vec2& B, const Vec2& C, const Vec2& P);
bool lineSegmentsIntersect2DTest(const Vec2& A, const Vec2& B, const Vec2& C, const Vec2& D);
bool lineSegmentsIntersect2DTest(Vec2& S, const Vec2& A, const Vec2& B, const Vec2& C, const Vec2& D);

bool interectsTriangleTriangle(const Vec3* tri1, const Vec3* tri2);

}  // namespace aliceVision
