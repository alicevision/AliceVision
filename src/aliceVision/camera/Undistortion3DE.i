// This file is part of the AliceVision project.
// Copyright (c) 2024 AliceVision contributors.
// This Source Code Form is subject to the terms of the Mozilla Public License,
// v. 2.0. If a copy of the MPL was not distributed with this file,
// You can obtain one at https://mozilla.org/MPL/2.0/.

%include <aliceVision/camera/Undistortion.i>
%include <aliceVision/camera/Undistortion3DEA4.hpp>
%include <aliceVision/camera/Undistortion3DEA4Fisheye.hpp>
%include <aliceVision/camera/Undistortion3DEClassicLD.hpp>
%include <aliceVision/camera/Undistortion3DERadial4.hpp>

%{
#include <aliceVision/camera/Undistortion3DEA4.hpp>
#include <aliceVision/camera/Undistortion3DEA4Fisheye.hpp>
#include <aliceVision/camera/Undistortion3DEClassicLD.hpp>
#include <aliceVision/camera/Undistortion3DERadial4.hpp>
using namespace aliceVision;
using namespace aliceVision::camera;
%}
