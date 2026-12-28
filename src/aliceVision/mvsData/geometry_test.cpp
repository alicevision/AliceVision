// This file is part of the AliceVision project.
// Copyright (c) 2026 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include <aliceVision/mvsData/geometry.hpp>
#include <aliceVision/numeric/numeric.hpp>
#include <aliceVision/mvsData/Pixel.hpp>
#include <aliceVision/numeric/projection.hpp>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

#define BOOST_TEST_MODULE mvsDataGeometry

#include <boost/test/unit_test.hpp>

using namespace aliceVision;

// These tests pin the behaviour of the MVS geometric functions, including the corner cases other modules rely on
// (zero vectors, singular matrices).

namespace {

constexpr double epsilon = 1e-9;

void checkPoint(const Vec2& p, double x, double y)
{
    BOOST_CHECK_SMALL(p.x() - x, epsilon);
    BOOST_CHECK_SMALL(p.y() - y, epsilon);
}

void checkPoint(const Vec3& p, double x, double y, double z)
{
    BOOST_CHECK_SMALL(p.x() - x, epsilon);
    BOOST_CHECK_SMALL(p.y() - y, epsilon);
    BOOST_CHECK_SMALL(p.z() - z, epsilon);
}

/// Build a matrix from its coefficients, given row by row
Mat3 makeMatrix(double m11, double m12, double m13, double m21, double m22, double m23, double m31, double m32, double m33)
{
    Mat3 m;
    m(0, 0) = m11;
    m(0, 1) = m12;
    m(0, 2) = m13;
    m(1, 0) = m21;
    m(1, 1) = m22;
    m(1, 2) = m23;
    m(2, 0) = m31;
    m(2, 1) = m32;
    m(2, 2) = m33;
    return m;
}

void checkMatrix(const Mat3& actual, const Mat3& expected, double tolerance = epsilon)
{
    BOOST_CHECK_SMALL(actual(0, 0) - expected(0, 0), tolerance);
    BOOST_CHECK_SMALL(actual(0, 1) - expected(0, 1), tolerance);
    BOOST_CHECK_SMALL(actual(0, 2) - expected(0, 2), tolerance);
    BOOST_CHECK_SMALL(actual(1, 0) - expected(1, 0), tolerance);
    BOOST_CHECK_SMALL(actual(1, 1) - expected(1, 1), tolerance);
    BOOST_CHECK_SMALL(actual(1, 2) - expected(1, 2), tolerance);
    BOOST_CHECK_SMALL(actual(2, 0) - expected(2, 0), tolerance);
    BOOST_CHECK_SMALL(actual(2, 1) - expected(2, 1), tolerance);
    BOOST_CHECK_SMALL(actual(2, 2) - expected(2, 2), tolerance);
}

/// Rotation without any symmetry, so that a transposition cannot go unnoticed
Mat3 makeRotation()
{
    const double a = 0.3;
    const double b = -0.5;
    const double c = 0.7;
    const Mat3 rx = makeMatrix(1, 0, 0, 0, std::cos(a), -std::sin(a), 0, std::sin(a), std::cos(a));
    const Mat3 ry = makeMatrix(std::cos(b), 0, std::sin(b), 0, 1, 0, -std::sin(b), 0, std::cos(b));
    const Mat3 rz = makeMatrix(std::cos(c), -std::sin(c), 0, std::sin(c), std::cos(c), 0, 0, 0, 1);
    return rz * ry * rx;
}

}  // namespace

BOOST_AUTO_TEST_CASE(geometry_vectorOperations)
{
    const Vec3 a(1.0, 2.0, 2.0);
    const Vec3 b(-3.0, 0.0, 4.0);

    BOOST_CHECK_SMALL(a.norm() - 3.0, epsilon);
    BOOST_CHECK_SMALL(a.squaredNorm() - 9.0, epsilon);
    BOOST_CHECK_SMALL((a - b).norm() - std::sqrt(24.0), epsilon);
    BOOST_CHECK_SMALL(a.dot(b) - 5.0, epsilon);
    checkPoint(a.cross(b), 8.0, -10.0, 6.0);
    checkPoint(a.normalized(), 1.0 / 3.0, 2.0 / 3.0, 2.0 / 3.0);
    checkPoint(a, 1.0, 2.0, 2.0);  // not normalized in place
    checkPoint(proj(Vec3(0.0, 0.0, 2.0), Vec3(1.0, 2.0, 3.0)), 0.0, 0.0, 3.0);
    BOOST_CHECK_SMALL(tripleProduct(Vec3(1.0, 0.0, 0.0), Vec3(0.0, 2.0, 0.0), Vec3(0.0, 0.0, 3.0)) - 6.0, epsilon);

    const Vec2 c(3.0, 4.0);
    BOOST_CHECK_SMALL(c.norm() - 5.0, epsilon);
    checkPoint(c.normalized(), 0.6, 0.8);
    checkPoint(c, 3.0, 4.0);
    BOOST_CHECK_SMALL(c.dot(Vec2(2.0, -1.0)) - 2.0, epsilon);
}

BOOST_AUTO_TEST_CASE(geometry_zeroVectors)
{
    BOOST_CHECK_EQUAL(Vec3(0.0, 0.0, 0.0).norm(), 0.0);

    // meshing relies on NaN to reject degenerate triangles
    const Vec3 n3 = unitVector(Vec3(0.0, 0.0, 0.0));
    BOOST_CHECK(std::isnan(n3.x()) && std::isnan(n3.y()) && std::isnan(n3.z()));

    const Vec2 n2 = unitVector(Vec2(0.0, 0.0));
    BOOST_CHECK(std::isnan(n2.x()) && std::isnan(n2.y()));

    // same result as normalized() otherwise, also from an expression
    checkPoint(unitVector(Vec3(2.0, 3.0, 4.0) - Vec3(1.0, 1.0, 2.0)), 1.0 / 3.0, 2.0 / 3.0, 2.0 / 3.0);

    // but the angle with a zero vector is defined as 0, not 90 degrees
    BOOST_CHECK_EQUAL(angleBetwV1andV2(Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0)), 0.0);
    BOOST_CHECK_EQUAL(angleBetwV1andV2(Vec3(1.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0)), 0.0);
}

BOOST_AUTO_TEST_CASE(geometry_hash)
{
    const Vec3 p(1.0, 2.0, 3.0);
    BOOST_CHECK(p == Vec3(1.0, 2.0, 3.0));
    BOOST_CHECK(!(p == Vec3(1.0, 2.0, 4.0)));
    BOOST_CHECK_EQUAL(Vec3Hash()(p), Vec3Hash()(Vec3(1.0, 2.0, 3.0)));
    BOOST_CHECK(Vec3Hash()(p) != Vec3Hash()(Vec3(3.0, 2.0, 1.0)));
}

BOOST_AUTO_TEST_CASE(geometry_pixelRounding)
{
    const Pixel a(Vec2(1.5, -0.6));
    BOOST_CHECK_EQUAL(a.x, 2);
    BOOST_CHECK_EQUAL(a.y, -1);

    const Pixel b(Vec2(1.49, -0.5));
    BOOST_CHECK_EQUAL(b.x, 1);
    BOOST_CHECK_EQUAL(b.y, 0);
}

BOOST_AUTO_TEST_CASE(geometry_matrixOperations)
{
    const Mat3 m = makeMatrix(1, 2, 3, 4, 5, 6, 7, 8, 10);

    checkPoint(m * Vec3(1.0, -1.0, 2.0), 5.0, 11.0, 19.0);
    checkPoint(m * Vec2(1.0, -1.0).homogeneous(), 2.0, 5.0, 9.0);  // homogeneous product

    checkMatrix(m.transpose(), makeMatrix(1, 4, 7, 2, 5, 8, 3, 6, 10));
    checkMatrix(m * makeMatrix(0, 1, 0, 0, 0, 1, 1, 0, 0), makeMatrix(3, 1, 2, 6, 4, 5, 10, 7, 8));
    BOOST_CHECK_SMALL(m.determinant() + 3.0, epsilon);
    checkMatrix(m * inverseOrZero(m), Mat3::Identity());
}

BOOST_AUTO_TEST_CASE(geometry_singularMatrices)
{
    // rank 2
    checkMatrix(inverseOrZero(makeMatrix(1, 2, 3, 1, 2, 3, 0, 0, 1)), Mat3::Zero());

    // invertible, but with a determinant under the threshold: also returns zero
    checkMatrix(inverseOrZero(1e-3 * Mat3::Identity()), Mat3::Zero());

    checkMatrix(inverseOrZero(std::numeric_limits<double>::quiet_NaN() * Mat3::Identity()), Mat3::Zero());
}

BOOST_AUTO_TEST_CASE(geometry_decomposeProjectionMatrix)
{
    const Mat3 K = makeMatrix(1000, 2, 500, 0, 900, 400, 0, 0, 1);
    const Mat3 R = makeRotation();
    const Vec3 C(1.5, -2.0, 3.0);

    const auto compose = [&](const Mat3& k) -> Mat34 { return P_from_KRt(k, R, -(R * C)); };

    Mat3 outK, outR;
    Vec3 outC;

    // regular camera
    Mat34 P = compose(K);
    decomposeProjectionMatrix(P, outK, outR, outC);
    checkMatrix(outK, K, 1e-7);
    checkMatrix(outR, R);
    checkPoint(outC, C.x(), C.y(), C.z());

    // the projection matrix is defined up to a scale: K is normalized
    P = compose(makeMatrix(2000, 4, 1000, 0, 1800, 800, 0, 0, 2));
    decomposeProjectionMatrix(P, outK, outR, outC);
    checkMatrix(outK, K, 1e-7);
    checkMatrix(outR, R);
    checkPoint(outC, C.x(), C.y(), C.z());

    // negative focal: the diagonal of K stays positive, the sign goes to the row of R (det(R) == -1)
    P = compose(makeMatrix(-1000, 2, 500, 0, 900, 400, 0, 0, 1));
    decomposeProjectionMatrix(P, outK, outR, outC);
    checkMatrix(outK, K, 1e-7);
    checkMatrix(outR, Vec3(-1.0, 1.0, 1.0).asDiagonal() * R);
    BOOST_CHECK_SMALL(outR.determinant() + 1.0, epsilon);
    checkPoint(outC, C.x(), C.y(), C.z());

    // negative scale: the sign goes to R
    P = compose(makeMatrix(-1000, -2, -500, 0, -900, -400, 0, 0, -1));
    decomposeProjectionMatrix(P, outK, outR, outC);
    checkMatrix(outK, K, 1e-7);
    checkMatrix(outR, -R);
    checkPoint(outC, C.x(), C.y(), C.z());
}

BOOST_AUTO_TEST_CASE(geometry_decomposeInvalidProjectionMatrix)
{
    Mat3 outK, outR;
    Vec3 outC;

    // both cases throw the same type: check the message to know which one is detected
    const auto messageContains = [](const std::string& text) {
        return [text](const std::runtime_error& e) { return std::string(e.what()).find(text) != std::string::npos; };
    };

    // affine camera: no perspective row
    Mat34 affine;
    affine << makeMatrix(1, 0, 0, 0, 1, 0, 0, 0, 0), Vec3(0.0, 0.0, 1.0);
    BOOST_CHECK_EXCEPTION(decomposeProjectionMatrix(affine, outK, outR, outC), std::runtime_error, messageContains("affine camera"));

    // rank 2
    Mat34 singular;
    singular << makeMatrix(1, 2, 3, 1, 2, 3, 0, 0, 1), Vec3(0.0, 0.0, 1.0);
    BOOST_CHECK_EXCEPTION(decomposeProjectionMatrix(singular, outK, outR, outC), std::runtime_error, messageContains("singular matrix"));
}

BOOST_AUTO_TEST_CASE(geometry_pointLinePlaneDistances)
{
    const Vec3 point(1.0, 2.0, 5.0);
    const Vec3 linePoint(1.0, 0.0, 0.0);
    const Vec3 axis(0.0, 0.0, 1.0);

    BOOST_CHECK_SMALL(pointLineDistance3D(point, linePoint, axis) - 2.0, epsilon);
    checkPoint(closestPointToLine3D(&point, &linePoint, &axis), 1.0, 0.0, 5.0);

    // the normal does not need to be normalized
    const Vec3 planePoint(0.0, 0.0, 7.0);
    const Vec3 planeNormal(0.0, 0.0, 3.0);
    BOOST_CHECK_SMALL(pointPlaneDistance(point, planePoint, planeNormal) - 2.0, epsilon);
    BOOST_CHECK_SMALL(orientedPointPlaneDistance(point, planePoint, planeNormal) + 2.0, epsilon);
}

BOOST_AUTO_TEST_CASE(geometry_linePlaneIntersect)
{
    const Vec3 linePoint(1.0, 2.0, 0.0);
    const Vec3 lineVect(1.0, 1.0, 2.0);
    const Vec3 planePoint(0.0, 0.0, 4.0);
    const Vec3 planeNormal(0.0, 0.0, 2.0);

    checkPoint(linePlaneIntersect(linePoint, lineVect, planePoint, planeNormal), 3.0, 4.0, 4.0);

    Vec3 out;
    linePlaneIntersect(&out, &linePoint, &lineVect, &planePoint, &planeNormal);
    checkPoint(out, 3.0, 4.0, 4.0);

    // parallel
    BOOST_CHECK(!std::isfinite(linePlaneIntersect(linePoint, Vec3(1.0, 0.0, 0.0), planePoint, planeNormal).x()));
}

BOOST_AUTO_TEST_CASE(geometry_lineLineIntersect)
{
    const Vec3 p1(0.0, 0.0, 0.0);
    const Vec3 p2(2.0, 0.0, 0.0);
    const Vec3 p3(1.0, -1.0, 2.0);
    const Vec3 p4(1.0, 3.0, 2.0);

    double k = 0.0;
    double l = 0.0;
    Vec3 middle, onFirst, onSecond;
    BOOST_CHECK(lineLineIntersect(&k, &l, &middle, &onFirst, &onSecond, p1, p2, p3, p4));
    BOOST_CHECK_SMALL(k - 0.5, epsilon);
    BOOST_CHECK_SMALL(l - 0.25, epsilon);
    checkPoint(middle, 1.0, 0.0, 1.0);
    checkPoint(onFirst, 1.0, 0.0, 0.0);
    checkPoint(onSecond, 1.0, 0.0, 2.0);

    // point + direction version
    Vec3 out;
    BOOST_CHECK(lineLineIntersect(out, p1, p2 - p1, p3, p4 - p3));
    checkPoint(out, 1.0, 0.0, 1.0);

    // parallel lines, then a degenerate line
    BOOST_CHECK(!lineLineIntersect(out, p1, Vec3(1.0, 0.0, 0.0), p3, Vec3(2.0, 0.0, 0.0)));
    BOOST_CHECK(!lineLineIntersect(out, p1, Vec3(0.0, 0.0, 0.0), p3, Vec3(0.0, 1.0, 0.0)));
}

BOOST_AUTO_TEST_CASE(geometry_anglesAndRotations)
{
    const Vec3 x(1.0, 0.0, 0.0);

    // vectors do not need to be normalized
    BOOST_CHECK_SMALL(angleBetwV1andV2(x, Vec3(0.0, 5.0, 0.0)) - 90.0, epsilon);
    BOOST_CHECK_SMALL(angleBetwV1andV2(Vec3(2.0, 0.0, 0.0), Vec3(3.0, 3.0, 0.0)) - 45.0, epsilon);
    BOOST_CHECK_SMALL(angleBetwV1andV2(x, Vec3(-4.0, 0.0, 0.0)) - 180.0, epsilon);
    BOOST_CHECK_SMALL(angleBetwABandAC(Vec3(1.0, 1.0, 1.0), Vec3(2.0, 1.0, 1.0), Vec3(1.0, 1.0, 4.0)) - 90.0, epsilon);

    const Vec3 v(2.0, 0.0, 1.0);
    const Vec3 axis(0.0, 0.0, 1.0);
    Vec3 out;
    rotPointAroundVect(&out, &v, &axis, 90.0);
    checkPoint(out, 0.0, 2.0, 1.0);

    // the second normal is the one for which the first guess of computeRotCS is null
    for (const Vec3& n : {Vec3(0.0, 0.0, 1.0), Vec3(1.0, -1.0, -1.0).normalized()})
    {
        Vec3 xax, yax;
        computeRotCS(&xax, &yax, &n);
        BOOST_CHECK_SMALL(xax.norm() - 1.0, epsilon);
        BOOST_CHECK_SMALL(yax.norm() - 1.0, epsilon);
        BOOST_CHECK_SMALL(xax.dot(n), epsilon);
        const Vec3 z = xax.cross(yax);
        checkPoint(z, n.x(), n.y(), n.z());
    }
}

BOOST_AUTO_TEST_CASE(geometry_barycentricCoordinates)
{
    const Vec2 A(0.0, 0.0);
    const Vec2 B(4.0, 0.0);
    const Vec2 C(0.0, 2.0);

    // P = A + u * (C - A) + v * (B - A)
    checkPoint(computeBarycentricCoordinates(A, B, C, Vec2(1.0, 1.0)), 0.5, 0.25);
    BOOST_CHECK(isPointInTriangle(A, B, C, Vec2(1.0, 1.0)));
    BOOST_CHECK(isPointInTriangle(A, B, C, Vec2(2.0, 1.0)));  // edges are included
    BOOST_CHECK(isPointInTriangle(A, B, C, A));
    BOOST_CHECK(!isPointInTriangle(A, B, C, Vec2(4.0, 2.0)));
    BOOST_CHECK(!isPointInTriangle(A, B, C, Vec2(-0.1, 1.0)));

    // flat triangle
    BOOST_CHECK(!isPointInTriangle(A, B, Vec2(8.0, 0.0), Vec2(1.0, 0.0)));
}

BOOST_AUTO_TEST_CASE(geometry_lineTriangle)
{
    const Vec3 A(0.0, 0.0, 0.0);
    const Vec3 B(4.0, 0.0, 0.0);
    const Vec3 C(0.0, 2.0, 0.0);
    const Vec3 linePoint(1.0, 1.0, 5.0);
    const Vec3 lineVect(0.0, 0.0, -1.0);

    Vec3 P;
    checkPoint(getLineTriangleIntersectBarycCoords(&P, &A, &B, &C, &linePoint, &lineVect), 0.5, 0.25);
    checkPoint(P, 1.0, 1.0, 0.0);
    BOOST_CHECK(isLineInTriangle(&P, &A, &B, &C, &linePoint, &lineVect));

    const Vec3 outside(5.0, 5.0, 5.0);
    BOOST_CHECK(!isLineInTriangle(&P, &A, &B, &C, &outside, &lineVect));

    BOOST_CHECK(isLineSegmentInTriangle(P, A, B, C, Vec3(1.0, 1.0, 1.0), Vec3(1.0, 1.0, -1.0)));
    checkPoint(P, 1.0, 1.0, 0.0);
    BOOST_CHECK(!isLineSegmentInTriangle(P, A, B, C, Vec3(1.0, 1.0, 3.0), Vec3(1.0, 1.0, 1.0)));  // too short

    // degenerate triangle
    BOOST_CHECK(!isLineSegmentInTriangle(P, A, B, B, Vec3(1.0, 0.0, 1.0), Vec3(1.0, 0.0, -1.0)));
}

BOOST_AUTO_TEST_CASE(geometry_segments2d)
{
    const Vec2 A(0.0, 0.0);
    const Vec2 B(4.0, 4.0);

    Vec2 S;
    BOOST_CHECK(lineSegmentsIntersect2DTest(A, B, Vec2(0.0, 2.0), Vec2(2.0, 0.0)));
    BOOST_CHECK(lineSegmentsIntersect2DTest(S, A, B, Vec2(0.0, 2.0), Vec2(2.0, 0.0)));
    checkPoint(S, 1.0, 1.0);

    BOOST_CHECK(!lineSegmentsIntersect2DTest(A, B, Vec2(5.0, 6.0), Vec2(6.0, 5.0)));
    BOOST_CHECK(!lineSegmentsIntersect2DTest(A, B, Vec2(1.0, 0.0), Vec2(5.0, 4.0)));  // parallel
}

BOOST_AUTO_TEST_CASE(geometry_triangleTriangle)
{
    const Vec3 horizontal[3] = {Vec3(0.0, 0.0, 0.0), Vec3(4.0, 0.0, 0.0), Vec3(0.0, 4.0, 0.0)};
    const Vec3 crossing[3] = {Vec3(1.0, 1.0, -1.0), Vec3(1.0, 1.0, 1.0), Vec3(5.0, 5.0, 0.5)};
    const Vec3 above[3] = {Vec3(0.0, 0.0, 1.0), Vec3(4.0, 0.0, 1.0), Vec3(0.0, 4.0, 1.0)};
    const Vec3 coplanar[3] = {Vec3(1.0, 1.0, 0.0), Vec3(5.0, 1.0, 0.0), Vec3(1.0, 5.0, 0.0)};
    BOOST_CHECK(interectsTriangleTriangle(horizontal, crossing));
    BOOST_CHECK(!interectsTriangleTriangle(horizontal, above));
    BOOST_CHECK(interectsTriangleTriangle(horizontal, coplanar));

    const Vec2 t[3] = {Vec2(0.0, 0.0), Vec2(4.0, 0.0), Vec2(0.0, 4.0)};
    const Vec2 overlapping[3] = {Vec2(1.0, 1.0), Vec2(5.0, 1.0), Vec2(1.0, 5.0)};
    const Vec2 overlappingFlipped[3] = {Vec2(1.0, 1.0), Vec2(1.0, 5.0), Vec2(5.0, 1.0)};
    const Vec2 separate[3] = {Vec2(5.0, 5.0), Vec2(6.0, 5.0), Vec2(5.0, 6.0)};
    BOOST_CHECK(TrianglesOverlap(t, overlapping));
    BOOST_CHECK(TrianglesOverlap(t, overlappingFlipped));
    BOOST_CHECK(TrianglesOverlap(overlappingFlipped, t));
    BOOST_CHECK(!TrianglesOverlap(t, separate));
}
