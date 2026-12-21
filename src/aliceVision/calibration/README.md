# calibration

This module measures a lens from photos of checkerboards. It finds the checkerboards in the images,
then estimates the lens distortion that makes their lines straight again.
It needs no board size, no camera pose and no focal length: one image can be enough.

## Key concepts

- **Checkerboard corner**: a point where 2 black and 2 white squares meet, with its two edge directions (`CheckerBoardCorner`).
- **Board**: a grid of corner indices (`CheckerBoard`); missing corners are `UndefinedIndexT`.
- **Undistortion**: the lens model being estimated, from the `camera` module (3DEqualizer models, or `UndistortionRadialK3` for conversions). See [camera/THEORY.md](../camera/THEORY.md#distortion-vs-undistortion).
- **Straight-line constraint**: corners on one row of the board must lie on one line once undistorted.
- **Locked parameters**: parameters kept fixed during a solve, to estimate the model step by step.

## In the pipeline

- **Input:** images of checkerboards (detection); detected corners and an `Undistortion` to fill (estimation).
- **Output:** detected boards (saved as JSON), then the `Undistortion` parameters and error statistics.
- **Depends on:** `camera`, `image`, `numeric`, `system`, `sfm` (rotation manifold), Ceres, OpenImageIO, Boost.JSON.
- **Used by:** the executables below only.

## Start reading here

- [`checkerDetector.hpp`](checkerDetector.hpp): `CheckerDetector`, the checkerboard detector; its `process` comment lists the steps.
- [`distortionEstimationLine.hpp`](distortionEstimationLine.hpp): main estimator, fits the lens model so that lines are straight.
- [`distortionEstimationGeometry.hpp`](distortionEstimationGeometry.hpp): refinement with a 3D board model, over several views.
- [`distortionEstimationPoint.hpp`](distortionEstimationPoint.hpp): fits a lens model on pairs of distorted / undistorted points.
- [`distortionEstimation.hpp`](distortionEstimation.hpp): `Statistics` on the final error.
- [`checkerDetector_io.hpp`](checkerDetector_io.hpp): JSON read/write of the detections.

## Using it

- **Executables / Meshroom nodes:**
  - `aliceVision_checkerboardDetection` (CheckerboardDetection): detects the boards.
  - `aliceVision_distortionCalibration` (DistortionCalibration): estimates the lens model from the detections.
  - `aliceVision_convertDistortion` (ConvertDistortion): converts a lens model to an `Undistortion` model.
  - `aliceVision_checkerboardCalibration` (CheckerboardCalibration): uses the detections to estimate intrinsics and poses.
- **Python:** no bindings for this module.
- **Tests:** `*_test.cpp` here, run with `ctest -R calibration_`.

## Going further

- [THEORY_checkerboardDetection.md](THEORY_checkerboardDetection.md): the checkerboard detection algorithm.
- [THEORY_distortionCalibration.md](THEORY_distortionCalibration.md): cost functions of the distortion estimators and the estimation schedule of `aliceVision_distortionCalibration`.
- Related modules: [`camera`](../camera) (the lens models), [`image`](../image) (image filters used by the detector).
