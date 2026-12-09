# camera

This module describes how a camera turns 3D points into pixels, and pixels back into 3D rays.
It holds the camera models (pinhole, fisheye, 360°) and the lens distortion models.
Almost every step of the pipeline uses it.

## Key concepts

- **Intrinsic**: the camera's internal parameters: image size, focal length, principal point, lens distortion. Base class `IntrinsicBase`.
- **Pose (extrinsic)**: where the camera is and where it looks. Stored outside this module (`geometry::Pose3`).
- **Camera plane vs pixels**: models work in a normalized *camera plane*; `cam2ima` / `ima2cam` convert to and from pixels.
- **Distortion vs undistortion**: two ways to describe a lens, in opposite directions. See [THEORY.md](THEORY.md#distortion-vs-undistortion).
- **Projection / back-projection**: 3D point → pixel (`project`), pixel → 3D ray (`backProjectUnit`).

## In the pipeline

- **Input:** model type, image size, focal length, distortion parameters (usually set by `cameraInit`).
- **Output:** projections and rays used by matching, SfM, bundle adjustment, depth maps, panoramas.
- **Depends on:** `numeric`, `geometry`, `image`, `stl`, `system`.
- **Used by:** `sfmData` (stores the intrinsics), `cameraInit`, `sfm`, `multiview`, `matching`, `panorama`, `mvsUtils`, `calibration`, and more.

## Start reading here

- [`IntrinsicBase.hpp`](IntrinsicBase.hpp): the interface every camera model implements.
- [`IntrinsicScaleOffset.hpp`](IntrinsicScaleOffset.hpp): adds focal length (scale) and principal point.
- [`IntrinsicScaleOffsetDisto.hpp`](IntrinsicScaleOffsetDisto.hpp): adds the lens models (distortion, undistortion).
- [`Pinhole.hpp`](Pinhole.hpp), [`Equidistant.hpp`](Equidistant.hpp), [`Equirectangular.hpp`](Equirectangular.hpp): the three camera models.
- [`Distortion.hpp`](Distortion.hpp), [`Undistortion.hpp`](Undistortion.hpp): base classes of the lens models.
- [`camera.hpp`](camera.hpp): factory functions (`createIntrinsic`, `createDistortion`, `createUndistortion`).
- [`cameraCommon.hpp`](cameraCommon.hpp): the model enums (`EINTRINSIC`, `EDISTORTION`, `EUNDISTORTION`).

## Using it

- **Executables:** `aliceVision_cameraInit` (creates the intrinsics), `aliceVision_distortionCalibration`,
  `aliceVision_prepareDenseScene` (undistorts images), `aliceVision_exportDistortion`.
- **Python:** `from pyalicevision import camera`, e.g. `camera.Pinhole(w, h, fx, fy, offsetX, offsetY)`.
  Examples in [`pyTests/camera`](../../../pyTests/camera).
- **Tests:** C++ in `*_test.cpp` here, run with `ctest -R camera_`; Python with `pytest pyTests/camera`.

## Going further

- [THEORY.md](THEORY.md): the equations of every camera, distortion and undistortion model.
- Related modules: [`geometry`](../geometry) (poses), [`sfmData`](../sfmData) (where intrinsics are stored),
  [`cameraInit`](../cameraInit) (how intrinsics are first guessed).
