// This file is part of the AliceVision project.
// Copyright (c) 2025 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/depthMap_sycl/sycl/sycl.hpp>

#include <aliceVision/mvsData/geometry.hpp>
#include <aliceVision/mvsUtils/MultiViewParams.hpp>
#include <aliceVision/numeric/projection.hpp>
#include <aliceVision/depthMap_sycl/sycl/matrix.hpp>

namespace aliceVision {
namespace depthMap_sycl {

struct CameraParams
{
    sycl::marray<float, 12> P;
    sycl::marray<float, 9> iP;
    sycl::marray<float, 9> R;
    sycl::marray<float, 9> iR;
    sycl::marray<float, 9> K;
    sycl::marray<float, 9> iK;
    sycl::float3 C;
    sycl::float3 XVect;
    sycl::float3 YVect;
    sycl::float3 ZVect;
};

inline CameraParams getCameraParameters(int camId, int downscale, const mvsUtils::MultiViewParams& mp)
{
    Mat3 scaleM;
    scaleM(0, 0) = 1.0 / float(downscale);
    scaleM(0, 1) = 0.0;
    scaleM(0, 2) = 0.0;
    scaleM(1, 0) = 0.0;
    scaleM(1, 1) = 1.0 / float(downscale);
    scaleM(1, 2) = 0.0;
    scaleM(2, 0) = 0.0;
    scaleM(2, 1) = 0.0;
    scaleM(2, 2) = 1.0;

    Mat3 K = scaleM * mp.KArr[camId];
    Mat3 iK = inverseOrZero(K);
    Mat34 P = P_from_KRt(K, mp.RArr[camId], -(mp.RArr[camId] * mp.CArr[camId]));
    Mat3 iP = mp.iRArr[camId] * iK;

    CameraParams params;

    params.C.x() = mp.CArr[camId].x();
    params.C.y() = mp.CArr[camId].y();
    params.C.z() = mp.CArr[camId].z();

    params.P[0] = P(0, 0);
    params.P[1] = P(1, 0);
    params.P[2] = P(2, 0);
    params.P[3] = P(0, 1);
    params.P[4] = P(1, 1);
    params.P[5] = P(2, 1);
    params.P[6] = P(0, 2);
    params.P[7] = P(1, 2);
    params.P[8] = P(2, 2);
    params.P[9] = P(0, 3);
    params.P[10] = P(1, 3);
    params.P[11] = P(2, 3);

    params.iP[0] = iP(0, 0);
    params.iP[1] = iP(1, 0);
    params.iP[2] = iP(2, 0);
    params.iP[3] = iP(0, 1);
    params.iP[4] = iP(1, 1);
    params.iP[5] = iP(2, 1);
    params.iP[6] = iP(0, 2);
    params.iP[7] = iP(1, 2);
    params.iP[8] = iP(2, 2);

    params.R[0] = mp.RArr[camId](0, 0);
    params.R[1] = mp.RArr[camId](1, 0);
    params.R[2] = mp.RArr[camId](2, 0);
    params.R[3] = mp.RArr[camId](0, 1);
    params.R[4] = mp.RArr[camId](1, 1);
    params.R[5] = mp.RArr[camId](2, 1);
    params.R[6] = mp.RArr[camId](0, 2);
    params.R[7] = mp.RArr[camId](1, 2);
    params.R[8] = mp.RArr[camId](2, 2);

    params.iR[0] = mp.iRArr[camId](0, 0);
    params.iR[1] = mp.iRArr[camId](1, 0);
    params.iR[2] = mp.iRArr[camId](2, 0);
    params.iR[3] = mp.iRArr[camId](0, 1);
    params.iR[4] = mp.iRArr[camId](1, 1);
    params.iR[5] = mp.iRArr[camId](2, 1);
    params.iR[6] = mp.iRArr[camId](0, 2);
    params.iR[7] = mp.iRArr[camId](1, 2);
    params.iR[8] = mp.iRArr[camId](2, 2);

    params.K[0] = K(0, 0);
    params.K[1] = K(1, 0);
    params.K[2] = K(2, 0);
    params.K[3] = K(0, 1);
    params.K[4] = K(1, 1);
    params.K[5] = K(2, 1);
    params.K[6] = K(0, 2);
    params.K[7] = K(1, 2);
    params.K[8] = K(2, 2);

    params.iK[0] = iK(0, 0);
    params.iK[1] = iK(1, 0);
    params.iK[2] = iK(2, 0);
    params.iK[3] = iK(0, 1);
    params.iK[4] = iK(1, 1);
    params.iK[5] = iK(2, 1);
    params.iK[6] = iK(0, 2);
    params.iK[7] = iK(1, 2);
    params.iK[8] = iK(2, 2);

    params.XVect = sycl::normalize(M3x3mulV3(params.iR, sycl::float3(1.f, 0.f, 0.f)));

    params.YVect = sycl::normalize(M3x3mulV3(params.iR, sycl::float3(0.f, 1.f, 0.f)));

    params.ZVect = sycl::normalize(M3x3mulV3(params.iR, sycl::float3(0.f, 0.f, 1.f)));

    return params;
}

}  // namespace depthMap_sycl
}  // namespace aliceVision
