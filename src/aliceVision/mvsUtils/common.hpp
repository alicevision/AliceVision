// This file is part of the AliceVision project.
// Copyright (c) 2017 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

#pragma once

#include <aliceVision/mvsData/OrientedPoint.hpp>
#include <aliceVision/numeric/numeric.hpp>
#include <aliceVision/mvsData/Pixel.hpp>
#include <aliceVision/mvsData/StaticVector.hpp>
#include <aliceVision/mvsData/Voxel.hpp>
#include <aliceVision/mvsUtils/MultiViewParams.hpp>

#include <string>

namespace aliceVision {
namespace mvsUtils {

bool get2dLineImageIntersection(Vec2* pFrom, Vec2* pTo, Vec2 linePoint1, Vec2 linePoint2, const MultiViewParams& mp, int camId);
bool getTarEpipolarDirectedLine(Vec2* pFromTar, Vec2* pToTar, Vec2 refpix, int refCam, int tarCam, const MultiViewParams& mp);
bool triangulateMatch(Vec3& out, const Vec2& refpix, const Vec2& tarpix, int refCam, int tarCam, const MultiViewParams& mp);
long initEstimate();
void printfEstimate(int i, int n, long startTime);
void finishEstimate();
std::string formatElapsedTime(long t1);
inline void printfElapsedTime(long t1, const std::string& prefix = "") { ALICEVISION_LOG_DEBUG(prefix << " " << formatElapsedTime(t1)); }
// SampleCnt calculates number of samples needed to be done
int gaussKernelVoting(StaticVector<OrientedPoint*>* pts, float sigma);
float angularDistnace(OrientedPoint* op1, OrientedPoint* op2);
bool arecoincident(OrientedPoint* op1, OrientedPoint* op2, float pixSize);
bool checkPair(const Vec3& p, int rc, int tc, const MultiViewParams& mp, double minAng, double maxAng);
bool checkCamPairAngle(int rc, int tc, const MultiViewParams& mp, float minAng, float maxAng);
void getHexahedronTriangles(Vec3 tris[12][3], const Vec3 hexah[8]);
void getCamHexahedron(const Vec3& position, const Mat3& iCam, int width, int height, float minDepth, float maxDepth, Vec3 hexah[8]);
bool intersectsHexahedronHexahedron(const Vec3 rchex[8], const Vec3 tchex[8]);
StaticVector<Vec3>* lineSegmentHexahedronIntersection(const Vec3& linePoint1, const Vec3& linePoint2, const Vec3 hexah[8]);
StaticVector<Vec3>* triangleHexahedronIntersection(Vec3& A, Vec3& B, Vec3& C, Vec3 hexah[8]);
void triangleRectangleIntersection(Vec3& A, Vec3& B, Vec3& C, const MultiViewParams& mp, int rc, Vec2 P[4], StaticVector<Vec3>& out);
bool isPointInHexahedron(const Vec3& p, const Vec3* hexah);
double computeHexahedronVolume(const Vec3* hexah);
void inflateHexahedron(const Vec3 hexahIn[8], Vec3 hexahOut[8], float scale);

StaticVector<StaticVector<int>*>* convertObjectsCamsToCamsObjects(const MultiViewParams& mp, StaticVector<StaticVector<int>*>* ptsCams);
StaticVector<StaticVector<Pixel>*>* convertObjectsCamsToCamsObjects(const MultiViewParams& mp, StaticVector<StaticVector<Pixel>*>* ptsCams);

StaticVector<Vec3>* computeVoxels(const Vec3* space, const Voxel& dimensions);
std::vector<int> createRandomArrayOfIntegers(const int size, const int seed = -1);

int findNSubstrsInString(const std::string& str, const std::string& val);
std::string num2str(int num);
std::string num2str(float num);
std::string num2str(int64_t num);
std::string num2strThreeDigits(int index);
std::string num2strFourDecimal(int index);
std::string num2strTwoDecimal(int index);

}  // namespace mvsUtils
}  // namespace aliceVision
