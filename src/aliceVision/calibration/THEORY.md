# calibration — theory

This page describes the algorithms of the `calibration` module: checkerboard detection and lens
distortion estimation. For a short introduction to the module, see [README.md](README.md).
The lens models themselves (`camera::Undistortion` and its subclasses) are described in
[camera/THEORY.md](../camera/THEORY.md#undistortion-models).

Every formula and constant below is taken from the code; the function implementing it is named
next to it.

- [Overview](#overview)
- [Checkerboard detection](#checkerboard-detection)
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

## Checkerboard detection

`CheckerDetector::process` (`checkerDetector.cpp`) finds checkerboards that may be heavily
distorted, blurred, partially hidden, and of unknown size. Each board is returned as a matrix of
corner indices (`CheckerBoard`); a missing corner is `UndefinedIndexT`.

```
 grayscale ──per scale: Hessian ▶ local maxima ▶ refine ▶ prune──▶ merge scales
           ──fit saddle point + directions──▶ grow boards ▶ merge ▶ remove invalid ▶ [nested grids]
```

References cited by the code: ROCHADE, Geiger, Chen, Liu, Abdulrahman, Bok.

### 1. Multi-scale corner extraction (`processLevel`)

The image is converted to grayscale and processed at scales $1$, $0.75$, then $1/2^k$ for
$k = 1 \dots \text{maxLevels} - 1$. At each scale the image is resized and normalized to $[0, 1]$,
then the steps below run on the resized image. All their radii and distances are in pixels of the
resized image; corner positions are scaled back to full resolution at the end of `processLevel`.

**Hessian response** (`computeHessianResponse`). After a Gaussian blur ($\sigma = 1.5$), with
$I_{xx}$, $I_{yy}$, $I_{xy}$ the second derivatives:

$$
H = \left| I_{xx}\, I_{yy} - 2\, I_{xy} \right|
$$

It is close to the Hessian determinant; the code comment says this variant works better in practice.
A checkerboard corner is a saddle point, where this response peaks.

**Local maxima** (`extractCorners`). A pixel is kept if it is the maximum in a $15 \times 15$ window
(radius 7) and above $10\%$ of the global maximum response.

**Sub-pixel refinement** (`refineCorners`). Around a corner $q$, every image gradient $g_i$ at pixel
$p_i$ should be orthogonal to $p_i - q$ (edges point at the corner). With normalized gradients
over an $11 \times 11$ window (radius 5, ignoring the center pixel and gradients weaker than
$0.01$), the refined position is:

$$
q = \Big(\sum_i g_i g_i^\top\Big)^{-1} \sum_i g_i g_i^\top\, p_i
$$

A corner that moves more than 5 pixels is dropped.

**Pruning** (`pruneCorners`). 50 samples on a circle of radius 5 pixels are normalized to
$[-1, 1]$. A real corner shows alternating black and white squares: exactly **4 sign changes**
around the circle. Other points are dropped.

Corners from all scales are merged: a corner closer than 5 full-resolution pixels to an already kept one is
discarded. Each corner keeps the `scale` at which it was found: the resize factor
($1$, $0.75$, $0.5$, …). The estimators weight observations with it (see [Weights](#common-points)).

### 2. Corner fitting (`fitCorners`)

The normalized full-resolution image is smoothed with a cone kernel (radius 4). Then, for each corner:

**Saddle point.** A quadratic surface is fitted by least squares on a $9 \times 9$ window:

$$
f(x, y) = a_1 x^2 + a_2 xy + a_3 y^2 + a_4 x + a_5 y + a_6
$$

The corner moves to the stationary point of $f$ by Newton steps (up to 20):

$$
\Delta = -\begin{bmatrix} 2a_1 & a_2 \\ a_2 & 2a_3 \end{bmatrix}^{-1}
\begin{bmatrix} a_4 \\ a_5 \end{bmatrix}
$$

The corner is rejected if the Hessian is singular, if its eigenvalues do not have opposite signs
(not a saddle point), or if it leaves the image.

**Directions.** The two edge directions `dir1`, `dir2` come from a second fit, on the same
smoothed image mapped to $[-1, 1]$ ($2v - 1$):

$$
g(x, y) = c_1 + c_2 x + c_3 y + c_4\, 2xy + c_5 (x^2 - y^2) + c_6 (x^2 + y^2)
$$

$$
K = \sqrt{c_4^2 + c_5^2}, \qquad
\theta = \tfrac{1}{2} \operatorname{atan2}(c_4, c_5), \qquad
\varphi = \tfrac{1}{2} \arccos\!\left(-\frac{c_6}{K}\right)
$$

$$
\texttt{dir1} = (\cos(\theta - \varphi), \sin(\theta - \varphi)), \qquad
\texttt{dir2} = (\cos(\theta + \varphi), \sin(\theta + \varphi))
$$

Of two corners closer than 2 pixels, only the later one in the list is kept.

### 3. Building boards (`buildCheckerboards`)

**Seed** (`getSeedCheckerboard`). From a corner, find its closest neighbor along `dir1` (right)
and along `dir2` (bottom). Then find the fourth corner twice: from the bottom corner along its
`dir2`, and from the right corner along its `-dir1` (directions alternate from one corner to the
next). Both searches must give the same corner, which makes a $2 \times 2$ seed board.
Neighbors are searched by `findClosestCorner`: the closest corner farther than 5 pixels, inside a
cone of half-angle $\pi/8$ around the direction.

**Growth** (`growIteration`). The board is extended by one row or column on the side (up, down,
left, right) that lowers its energy the most, until no side improves it.

**Energy** (`computeEnergy`). For every three consecutive corners $c_i, c_j, c_k$ in a row or a
column, the local distortion is

$$
e = \frac{\lVert (c_i - c_j) + (c_k - c_j) \rVert}{\lVert c_k - c_i \rVert}
$$

which is $0$ when $c_j$ is exactly in the middle of $c_i$ and $c_k$. With $N$ valid corners:

$$
E = N\,(\max e - 1)
$$

More corners and straighter rows give a lower energy. A board is kept if it has at least 10 corners
and $E / N \le -0.8$, i.e. $\max e \le 0.2$. Unless `useAllSeeds` is set, a corner can belong to
one board only.

### 4. Cleaning (`mergeCheckerboards`, `removeInvalidCheckerboards`)

- **Merge.** Boards are sorted by energy. Two boards are aligned on the first corner they share
  (no rotation is tried) and merged if there is no conflict and the merged board's energy is not
  higher than the reference board's.
- **Overlap** (`filterOverlapping`). A board is removed when more than $80\%$ of its own corners
  belong to another board with a lower energy.
- **Invalid boards.** A board is removed if, in any complete square, the angle between its two
  edges at the top-left corner is outside $[\pi/4, 3\pi/4]$, or if two edges make an angle above
  $\pi/4$ among the horizontal edges of one row, or among the vertical edges between two
  consecutive rows (the vertical check does not run along columns).

### 5. Nested grids (optional, `useNestedGrids`)

A nested calibration target is a set of concentric checkerboards whose squares double in size from
the center outwards. It gives small squares near the center and still covers the whole image.

1. Sort the boards by the distance of their closest corner to the image center
   (`sortCheckerBoardsByDistanceToCenter`).
2. Filter them (`filterNestedCheckerBoards`):
   - boards with fewer than 30 corners are dropped;
   - the mean corner of the first remaining board must be within $10\%$ of the image width from
     the center horizontally, otherwise **no board is kept**;
   - a board is dropped if its mean square area is less than half that of the previous kept board.
3. Extend the boards so that neighbor levels overlap (`buildNestedConnectors`).
4. Merge each board into the central one (`groupNestedCheckerboards`): a board at level $s$
   ($s = 1, 2, 4, \dots$) fills every $s$-th cell of the central grid. Common corners vote for an
   alignment; the merge needs `minConsensus` + 1 agreeing corners (the first vote counts 0).
5. Pad the central board so that it is symmetric around its center cell.

### Non-square pixels (`detectCheckerboard`)

If the pixel aspect ratio $a \ne 1$ (anamorphic footage) or `doubleSize` is set, the image is
resized to $k\,w \times k\,h / a$ before detection ($k = 2$ with `doubleSize`, else 1), so that the
squares look square. Corner
centers are then scaled back to the source image.

### Board score (`getScore`)

Used to pick the best image per lens (`bestOnly` in `aliceVision_distortionCalibration`):
the best board's number of valid corners plus the mean corner `scale`.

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
the lens-center offset (fixed if `lockCenter`) and the non-shared model parameters.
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
values) and its lens-center offset into its `Undistortion`. If several views share the same
`Undistortion` object, the last view's values remain.

## How aliceVision_distortionCalibration uses the estimators

`src/software/pipeline/main_distortionCalibration.cpp` does the following for each intrinsic.

**Step 1.** Load the detections of `aliceVision_checkerboardDetection`. Use all views of the
intrinsic, or only the best one by `getScore` (`bestOnly`).

**Step 2.** Turn each board into lines (`retrieveLines`): rows, columns, and all diagonals in both
directions (the two main diagonals are produced twice).
Lines with fewer than 5 corners are dropped, and a view giving at most one line is skipped.
Each line starts at angle $\pi/4$, with $d$ = its index.

**Step 3.** Run the line-based estimation in stages, from all parameters locked (only the lines are
fitted) to more and more parameters free. The lens center is always locked (`lockCenter = true`),
and so are the squeeze factors of `Undistortion3DEAnamorphic4`.

| Model | Initial parameters | Stages (parameters left free) |
|---|---|---|
| `Undistortion3DEAnamorphic4` | all 0, squeeze $s_x = s_y = 1$ | lines only → the 4 degree-2 coefficients → all 10 coefficients → + rotation $\varphi$ |
| `Undistortion3DEClassicLD` | all 0, squeeze $= 1$ | lines only → all but squeeze → all |
| `Undistortion3DERadial4` | all 0 | lines only → degree-2 distortion $c_2$ → all |

**Step 4.** For `Undistortion3DEAnamorphic4` with `handleSqueeze`, refine with
`DistortionEstimationGeometry` (`processPerspective`):

- it uses every view that has a detection, of **all** intrinsics, whatever `bestOnly` says;
- for each view it keeps the board with the largest grid (rows × columns); if a view has no
  board, the refinement is skipped without any message; several boards per view only log an error;
- all parameters are shared except the horizontal squeeze $s_x$; first stage: only $\varphi$ and
  $s_x$ free; second stage: all free except the vertical squeeze $s_y$; the lens center stays locked;
- all views share one `Undistortion`, so the $s_x$ written out is the last view's;
- the statistics checked afterwards (last decile) are those of this step.

`UndistortionRadialK3` is not supported by `aliceVision_distortionCalibration`.
