// This file is part of the AliceVision project.
// Copyright (c) 2017 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#include "MeshAnalyze.hpp"
#include <aliceVision/mvsData/geometry.hpp>

namespace aliceVision {
namespace mesh {

MeshAnalyze::MeshAnalyze(mvsUtils::MultiViewParams* _mp)
  : MeshClean(_mp)
{}

MeshAnalyze::~MeshAnalyze() = default;

double MeshAnalyze::getCotanOfAngle(Vec3& vo, Vec3& v1, Vec3& v2)
{
    /* cf. Appendix B of [Meyer et al 2002] */

    Vec3 u = v1 - vo;
    Vec3 v = v2 - vo;

    double udotv = u.dot(v);
    double denom = sqrt(u.dot(u) * v.dot(v) - udotv * udotv);

    /* denom can be zero if u==v.  Returning 0 is acceptable, based on
     * the callers of this function below. */
    if (denom == 0.0)
        return (0.0);

    return (udotv / denom);
}

double MeshAnalyze::getRegionArea(int vertexIdInTriangle, int triId)
{
    /* cf. Section 3.3 of [Meyer et al 2002] */
    double triArea = computeTriangleArea(triId);
    if (triArea == 0.0)
        return (0.0);

    if (isTriangleObtuse(triId))
    {
        if (isTriangleAngleAtVetexObtuse(vertexIdInTriangle, triId))
            return (triArea / 2.0);

        return (triArea / 4.0);
    }
    else
    {
        Vec3 A = pts[tris[triId].v[(vertexIdInTriangle + 0) % 3]];
        Vec3 B = pts[tris[triId].v[(vertexIdInTriangle + 1) % 3]];
        Vec3 C = pts[tris[triId].v[(vertexIdInTriangle + 2) % 3]];
        return (getCotanOfAngle(B, A, C) * (A - C).squaredNorm() + getCotanOfAngle(C, A, B) * (A - B).squaredNorm()) / 8.0;
    }
}

int MeshAnalyze::getVertexIdInTriangleForPtId(int ptId, int triId)
{
    for (int i = 0; i < 3; i++)
    {
        if (tris[triId].v[i] == ptId)
        {
            return i;
        }
    }
    return -1;
}

bool MeshAnalyze::getVertexSurfaceNormal(int ptId, Vec3& N)
{
    StaticVector<int>& ptNeighPtsOrdered = ptsNeighPtsOrdered[ptId];
    StaticVector<int>& ptNeighTris = ptsNeighTrisSortedAsc[ptId];
    if ((isIsBoundaryPt(ptId)) || ptNeighPtsOrdered.empty() || ptNeighTris.empty())
    {
        return false;
    }

    N = Vec3::Zero();
    for (int i = 0; i < ptNeighTris.size(); i++)
    {
        int triId = ptNeighTris[i];
        N = N + computeTriangleNormal(triId);
    }
    N = N / (float)ptNeighTris.size();

    return true;
}

// gts_vertex_mean_curvature_normal [Meyer et al 2002]
bool MeshAnalyze::getVertexMeanCurvatureNormal(int ptId, Vec3& Kh)
{
    StaticVector<int>& ptNeighPtsOrdered = ptsNeighPtsOrdered[ptId];
    StaticVector<int>& ptNeighTris = ptsNeighTrisSortedAsc[ptId];
    if ((isIsBoundaryPt(ptId)) || ptNeighPtsOrdered.empty() || ptNeighTris.empty())
    {
        return false;
    }

    double area = 0.0;
    for (int i = 0; i < ptNeighTris.size(); i++)
    {
        int triId = ptNeighTris[i];
        int vertexIdInTriangle = getVertexIdInTriangleForPtId(ptId, triId);
        area += getRegionArea(vertexIdInTriangle, triId);
    }

    Kh = Vec3(0.0f, 0.0f, 0.0f);

    for (int i = 0; i < ptNeighPtsOrdered.size(); i++)
    {
        int ip1 = i + 1;
        if (ip1 >= ptNeighPtsOrdered.size())
        {
            ip1 = 0;
        }
        Vec3 v = pts[ptId];
        Vec3 v1 = pts[ptNeighPtsOrdered[i]];
        Vec3 v2 = pts[ptNeighPtsOrdered[ip1]];

        float temp = getCotanOfAngle(v1, v, v2);
        Kh = Kh + (v2 - v) * temp;

        temp = getCotanOfAngle(v2, v, v1);
        Kh = Kh + (v1 - v) * temp;
    }

    if (area > 0.0)
    {
        Kh = Kh / (2.0f * area);
    }
    else
    {
        return false;
    }

    return true;
}

// gts_vertex_principal_curvatures [Meyer et al 2002]
void MeshAnalyze::getVertexPrincipalCurvatures(double Kh, double Kg, double& K1, double& K2)
{
    double temp = Kh * Kh - Kg;
    if (temp < 0.0)
        temp = 0.0;
    temp = sqrt(temp);
    K1 = Kh + temp;
    K2 = Kh - temp;
}

bool MeshAnalyze::applyLaplacianOperator(int ptId, const StaticVector<Vec3>& ptsToApplyLaplacianOp, Vec3& ln)
{
    StaticVector<int>& ptNeighPtsOrdered = ptsNeighPtsOrdered[ptId];
    if (ptNeighPtsOrdered.empty())
    {
        return false;
    }

    ln = Vec3(0.0f, 0.0f, 0.0f);
    for (int i = 0; i < ptNeighPtsOrdered.size(); i++)
    {
        Vec3 npt = ptsToApplyLaplacianOp[ptNeighPtsOrdered[i]];

        if ((npt.x() == 0.0f) && (npt.y() == 0.0f) && (npt.z() == 0.0f))
        {
            ALICEVISION_LOG_WARNING("MeshAnalyze::applyLaplacianOperator: zero neighb pt");
            return false;
        }
        ln = ln + npt;
    }
    ln = (ln / (float)ptNeighPtsOrdered.size()) - ptsToApplyLaplacianOp[ptId];

    Vec3 n = ln;
    float d = n.norm();
    n = unitVector(n);
    if (std::isnan(d) || std::isnan(n.x()) || std::isnan(n.y()) || std::isnan(n.z()))  // check if is not NaN
    {
        ALICEVISION_LOG_WARNING("MeshAnalyze::applyLaplacianOperator: nan");
        return false;
    }

    return true;
}

// othake et al 00 Polyhedral Surface Smoothing with Simultaneous Mesh Regularization
// page 3 eq (3)
bool MeshAnalyze::getLaplacianSmoothingVector(int ptId, Vec3& ln) { return applyLaplacianOperator(ptId, pts, ln); }

// kobbelt kampagna 98 Interactive Multi-Resolution Modeling on Arbitrary Meshes
// page 5:
// U1 - laplacian is obtained when apply to original points,
// U2 - bi-laplacian is obtained when apply to laplacian points
bool MeshAnalyze::getBiLaplacianSmoothingVector(int ptId, const StaticVector<Vec3>& ptsLaplacian, Vec3& tp)
{
    if (applyLaplacianOperator(ptId, ptsLaplacian, tp))
    {
        StaticVector<int>& ptNeighPtsOrdered = ptsNeighPtsOrdered[ptId];
        StaticVector<int>& ptNeighTris = ptsNeighTrisSortedAsc[ptId];
        if (ptNeighPtsOrdered.empty() || ptNeighTris.empty())
        {
            return false;
        }

        float sum = 0.0f;
        for (int i = 0; i < sizeOfStaticVector<int>(ptNeighPtsOrdered); i++)
        {
            int neighValence = sizeOfStaticVector<int>(ptsNeighPtsOrdered[ptNeighPtsOrdered[i]]);
            if (neighValence > 0)
            {
                sum += 1.0f / (float)neighValence;
            }
        }
        float v = 1.0f + (1.0f / (float)sizeOfStaticVector<int>(ptNeighPtsOrdered)) * sum;

        tp = Vec3(0.0f, 0.0f, 0.0f) - tp * (1.0f / v);

        Vec3 n = tp;
        float d = n.norm();
        n = unitVector(n);
        if (std::isnan(d) || std::isnan(n.x()) || std::isnan(n.y()) || std::isnan(n.z()))  // check if is not NaN
        {
            return false;
        }
        // page 6 eq (8)

        return true;
    }

    return false;
}

// othake et al 00 Polyhedral Surface Smoothing with Simultaneous Mesh Regularization
// page 6 eq (13)
bool MeshAnalyze::getMeanCurvAndLaplacianSmoothing(int ptId, Vec3& F, float epsilon)
{
    Vec3 Hn;
    if (!getVertexMeanCurvatureNormal(ptId, Hn))
    {
        return false;
    }

    Vec3 U0;

    if (!getLaplacianSmoothingVector(ptId, U0))
    {
        return false;
    }

    Vec3 m = unitVector(U0);
    float absH = Hn.norm();

    float cosTheta = m.dot(Hn) / absH;

    if (cosTheta > epsilon)
    {
        F = (m * absH) / cosTheta;
        return true;
    }

    if (cosTheta < -epsilon)
    {
        F = Hn * 2.0f - (m * absH) / cosTheta;
        return true;
    }

    if (fabs(cosTheta) <= epsilon)
    {
        F = Vec3(0.0f, 0.0f, 0.0f);
        return true;
    }

    return false;
}

}  // namespace mesh
}  // namespace aliceVision
