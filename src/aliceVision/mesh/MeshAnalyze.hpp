// This file is part of the AliceVision project.
// Copyright (c) 2017 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/numeric/numeric.hpp>
#include <aliceVision/mvsData/StaticVector.hpp>
#include <aliceVision/mesh/MeshClean.hpp>

namespace aliceVision {
namespace mesh {

class MeshAnalyze : public MeshClean
{
  public:
    MeshAnalyze(mvsUtils::MultiViewParams* _mp);
    ~MeshAnalyze();

    double getCotanOfAngle(Vec3& vo, Vec3& v1, Vec3& v2);
    double getRegionArea(int vertexIdInTriangle, int triId);
    int getVertexIdInTriangleForPtId(int ptId, int triId);
    bool getVertexMeanCurvatureNormal(int ptId, Vec3& Kh);
    void getVertexPrincipalCurvatures(double Kh, double Kg, double& K1, double& K2);
    bool applyLaplacianOperator(int ptId, const StaticVector<Vec3>& ptsToApplyLaplacianOp, Vec3& ln);
    bool getLaplacianSmoothingVector(int ptId, Vec3& ln);
    bool getBiLaplacianSmoothingVector(int ptId, const StaticVector<Vec3>& ptsLaplacian, Vec3& tp);
    bool getMeanCurvAndLaplacianSmoothing(int ptId, Vec3& F, float epsilon);
    bool getVertexSurfaceNormal(int ptId, Vec3& N);
};

}  // namespace mesh
}  // namespace aliceVision
