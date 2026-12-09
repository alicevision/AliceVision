# calibration — distortion calibration theory

This page describes the lens distortion estimation of the `calibration` module and how
`aliceVision_distortionCalibration` uses it. For a short introduction to the module, see [README.md](README.md);
checkerboard detection is described in [THEORY_checkerboardDetection.md](THEORY_checkerboardDetection.md).
The lens models themselves (`camera::Undistortion` and its subclasses) are described in
[camera/THEORY.md](../camera/THEORY.md#undistortion-models).

Every formula and constant below is taken from the code; the function implementing it is named
next to it.

- [Overview](#overview)
- [Distortion estimation](#distortion-estimation)
- [How aliceVision_distortionCalibration uses the estimators](#how-alicevision_distortioncalibration-uses-the-estimators)

## Overview

The module calibrates a lens from photos of checkerboards, without knowing the board size, the
square size or the camera pose. It relies on one idea: **straight lines in the world must be
straight in the image once the distortion is removed.**

```
 image ──CheckerDetector──▶ corners + boards (JSON)
        ──group corners into lines──▶ LineWithPoints
        ──estimate (line)──▶ Undistortion parameters
        ──[DistortionEstimationGeometry, anamorphic squeeze]──▶ refined parameters
```

| Step | Code | Executable |
|---|---|---|
| Detect checkerboards | `CheckerDetector` (`checkerDetector.hpp`) | `aliceVision_checkerboardDetection` |
| Save / load detections | `checkerDetector_io.hpp` (Boost.JSON) | |
| Fit the lens model on lines | `estimate` (`distortionEstimationLine.hpp`) | `aliceVision_distortionCalibration` |
| Refine with a 3D board model | `DistortionEstimationGeometry` (`distortionEstimationGeometry.hpp`) | `aliceVision_distortionCalibration` |
| Fit a lens model on point pairs | `estimate` (`distortionEstimationPoint.hpp`) | `aliceVision_convertDistortion` |

All estimators work on a `camera::Undistortion`: the 3DEqualizer models in
`aliceVision_distortionCalibration`, `UndistortionRadialK3` in `aliceVision_convertDistortion`.
The formula goes from
distorted pixels to undistorted pixels, which is the natural direction here: the detected corners
are distorted, and the model must make them straight.

## Distortion estimation

### Common points

All three estimators are non-linear least squares solved with Ceres (`max_num_iterations = 1000`,
inner iterations on). They estimate:

- the `Undistortion` parameters (`getParameters()`);
- the `Undistortion` lens-center offset (`getOffset()`), unless `lockCenter` is set.

**Locking parameters.** `lockDistortions` has one flag per model parameter. Locked parameters are
kept constant with a `ceres::SubsetManifold`. This allows a coarse-to-fine schedule: first a few
parameters, then all of them (see [below](#how-alicevision_distortioncalibration-uses-the-estimators)).

**Weights.** Each observation has a `scale` $s$; its residual is divided by $\sigma = 2^{s}$.
For checkerboard corners, $s$ is the detector's resize factor ($1$ = full resolution), so this is
literally what the code does: full-resolution corners get *less* weight than coarse-scale ones.
For `aliceVision_convertDistortion`, $s$ is the feature scale, where larger means coarser.

**Models with a stretching last step** (`Undistortion::hasResidualScaling`, only
`Undistortion3DEAnamorphic4Fisheye`). The residuals are measured on the rectilinear image, which that step
stretches a lot at the edges of a wide lens. Each residual is divided by the local stretch $S$
(`getResidualScaling`, a 2×2 matrix in the isotropic undistorted space $(x,\ y/a)$, $a = 1$ if desqueezed):
the line residual by $\lVert S\, n \rVert$, $n$ the line normal carried into that space; the geometry
residual is multiplied by $D S^{-1} D^{-1}$, $D = \operatorname{diag}(1, a)$. The weights are held constant during a
Ceres solve (exact Jacobians) and recomputed between solves: at most 3 solves, stopping when no weight
changes by more than $10^{-3}$ (relative). The statistics use the weights of the final parameters, so they are
in the units the other models report (pixels before that step). Other models run one solve, unweighted.
A residual whose point has no rectilinear image (NaN) makes the cost evaluation fail, and counts as $+\infty$
in the statistics.

**Statistics** (`Statistics`, `distortionEstimation.hpp`). After the solve, the error of every
observation (divided by $\sigma$) gives the mean, standard deviation, median, last decile ($90\%$)
and maximum. `aliceVision_distortionCalibration` logs an error when the last decile is above 1
(the result is still written); `aliceVision_convertDistortion` fails when the median is above 1.

### Line-based estimation (`distortionEstimationLine.cpp`)

Input: `LineWithPoints`, sets of corners that lie on one straight line of the board.
Each line has two unknowns: its angle $\alpha$ and its distance to the origin $d$.

For a distorted corner $x$, with $u = \texttt{undistort}(x)$ in pixels and $a$ the pixel aspect ratio:

$$
r = \frac{1}{\sigma} \left( \cos\alpha\; u_x + \sin\alpha\; \frac{u_y}{a} - d \right)
$$

the signed distance from the undistorted corner to the line. No robust loss is used.
`lockAngles` keeps the line angles fixed.

This needs nothing but the detected corners: no board size, no camera pose, no focal length. One
image is enough.

### Point-based estimation (`distortionEstimationPoint.cpp`)

Input: `PointPair`s, a distorted pixel and the pixel where it should be once undistorted.

$$
r = w \,\big( \texttt{undistort}(x_{d}) - x_{u} \big), \qquad
w = \frac{\max(|n_x|, |n_y|)^2}{\sigma}
$$

where $n$ is $x_d$ relative to the image center, divided by the half image size (so $n \in [-1, 1]^2$).
Points near the image border get more weight; a point at the exact center gets none.
A Huber loss (parameter 2) limits the effect of outliers.

**Use in `aliceVision_convertDistortion`.** It converts a `Distortion` model into an `Undistortion`
model; only `DistortionRadialK3` → `UndistortionRadialK3` is supported. The input must be an SfM
result:

- the distorted points are the landmark observations; each is undistorted with the source
  intrinsic (`getUndistortedPixel`), and $\sigma = 2^{s}$ uses the feature's scale;
- pairs whose round trip (`getDistortedPixel`) is off by more than $10^{-3}$ pixel are dropped,
  and the conversion fails if more than $10\%$ are dropped;
- the fit runs once, with all parameters and the lens center free (`lockCenter = false`).

### Geometry-based estimation (`DistortionEstimationGeometry`)

Assumes the parameters are already roughly known (it runs after the line-based estimation).
It models the board as a plane seen by a pinhole camera, one view per image, so it can estimate
parameters that lines alone cannot fix, such as the anamorphic squeeze, and parameters that change
between views (e.g. lens breathing).

Input per view (`addView`): `PointPair`s where the undistorted point is the board position of the
corner, normalized to about $[-0.5, 0.5]$. Unknowns per view: rotation $R$ (on $SO(3)$), translation
$t$, scale $f$, image offset $(o_x, o_y)$ (bounded to $\pm 100$ pixels around the initial value),
and the non-shared model parameters. The lens-center offset is fixed per view if `lockCenter`;
otherwise it is a property of the lens, one unknown shared by all views.
Initial values: $R = I$, $t = (0, 0, 1)$, $f$ = width of the detected corners' bounding box,
$(o_x, o_y)$ = the `Undistortion` center; shared parameters start from the first view's values.

With $P = (b_x, b_y, 0)$ the board point and $X = R P + t$:

$$
\hat{x} = \begin{bmatrix} f\, X_x / X_z + o_x \\ a\, f\, X_y / X_z + o_y \end{bmatrix}, \qquad
r = \frac{1 + \lVert b \rVert}{\sigma} \big( \texttt{undistort}(x_d) - \hat{x} \big)
$$

with $a$ the pixel aspect ratio ($1$ if desqueezed). No robust loss is used.

**Shared parameters.** The constructor takes one flag per model parameter: a shared parameter has
one value for all views, a non-shared one is estimated per view.

**Output.** After `compute`, each view writes its parameters (shared values + its own non-shared
values) and its lens-center offset (the shared one if estimated) into its `Undistortion`. If several
views share the same `Undistortion` object, the last view's values remain.

## How aliceVision_distortionCalibration uses the estimators

`src/software/pipeline/main_distortionCalibration.cpp` does the following for each intrinsic.

**Step 1.** Load the detections of `aliceVision_checkerboardDetection`. Use all views of the
intrinsic, or only the best one by `getScore` (`bestOnly`).

**Step 2.** Turn each board into lines (`retrieveLines`): rows, columns, and all diagonals in both
directions (the two main diagonals are produced twice).
Lines with fewer than 5 corners are dropped, and a view giving at most one line is skipped.
Each line starts at angle $\pi/4$, with $d$ = its index.

**Step 3.** Run the line-based estimation in stages, from all parameters locked (only the lines are
fitted) to more and more parameters free. The squeeze factors of `Undistortion3DEAnamorphic4` stay
locked. The lens center is locked in every stage, except the last one when `lockOpticalCenter` is
disabled: a free center in the first stages, far from the solution, can drift away.

| Model | Initial parameters | Stages (parameters left free) |
|---|---|---|
| `Undistortion3DEAnamorphic4` | all 0, squeeze $s_x = s_y = 1$ | lines only → the 4 degree-2 coefficients → all 10 coefficients → + rotation $\varphi$ |
| `Undistortion3DEClassicLD` | all 0, squeeze $= 1$ | lines only → all but squeeze → all |
| `Undistortion3DERadial4` | all 0 | lines only → degree-2 distortion $c_2$ → all |
| `Undistortion3DEAnamorphic4Fisheye` | as `Undistortion3DEAnamorphic4`, $F = F_0$ | as `Undistortion3DEAnamorphic4`, $F$ freed with all 10 coefficients |

For `Undistortion3DEAnamorphic4Fisheye`, $F_0$ comes from the metadata: the lens focal in pixels of the
image width, divided by the half diagonal $h$: $F_0 = \big(f_{mm} / b_{mm} \cdot W\big) / h$, with $f_{mm}$ the
initial focal length, $W$ the image width in pixels and $b_{mm}$ the filmback width, the desqueezed width of the
image as in `aliceVision_applyCalibration`: the sensor width for a desqueezed plate (`isDesqueezed`), the sensor
width times the squeeze $a$ otherwise. A squeezed plate and the same plate desqueezed give the same $F_0$.
If the focal or the sensor width is unknown,
$F_0 = 1$ (about 115° on the image diagonal) with a warning. $F_0$ is then raised if needed
(`minimalInitialF`, with a warning) so that, with no polynomial distortion yet, every line point stays below
$0.8 \cdot 90°$: beyond 90° a point has no rectilinear image and the estimation could not start. The estimated $F$ is logged, with the
equivalent lens focal. $F$ is not the physical focal: lines only weakly separate it from the polynomial
(several pairs straighten the lines to a few hundredths of a pixel), and it absorbs what the
polynomial cannot represent.

**Step 4.** For `Undistortion3DEAnamorphic4` and `Undistortion3DEAnamorphic4Fisheye` with `handleSqueeze`,
refine with `DistortionEstimationGeometry` (`processPerspective`):

- it uses the views selected for the line estimation of this intrinsic (all its views, or the best one
  with `bestOnly`) that have a detected board;
- each view must hold exactly one board: several boards in a view log an error and the node fails;
- all parameters are shared except the horizontal squeeze $s_x$; first stage: only $\varphi$ and
  $s_x$ free; second stage: all free except the vertical squeeze $s_y$ ($F$ is free in the second stage only); the lens center is
  estimated in both stages if `lockOpticalCenter` is disabled;
- all views share one `Undistortion`, so the $s_x$ written out is the last view's;
- the statistics checked afterwards (last decile) are those of this step;
- if a stage fails (e.g. a point of `Undistortion3DEAnamorphic4Fisheye` has no rectilinear image), an error is
  logged and the node fails.

With `lockOpticalCenter` disabled, the estimated offset is logged, with a warning when it is farther
than 2% of the image diagonal from the image center. With a single image, the center trades off
against the board orientation, so a large offset should be checked.

`UndistortionRadialK3` is not supported by `aliceVision_distortionCalibration`.
