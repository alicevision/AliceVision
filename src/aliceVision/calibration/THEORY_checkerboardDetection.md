# calibration — checkerboard detection theory

This page describes how `aliceVision_checkerboardDetection` finds checkerboards (`CheckerDetector`).
For a short introduction to the module, see [README.md](README.md); for the lens distortion estimation that
uses these detections, see [THEORY_distortionCalibration.md](THEORY_distortionCalibration.md).

Every formula and constant below is taken from the code; the function implementing it is named
next to it.

`CheckerDetector::process` (`checkerDetector.cpp`) finds checkerboards that may be heavily
distorted, blurred, partially hidden, and of unknown size. Each board is returned as a matrix of
corner indices (`CheckerBoard`); a missing corner is `UndefinedIndexT`.

```
 grayscale ──per scale: Hessian ▶ local maxima ▶ refine ▶ prune──▶ merge scales
           ──fit saddle point + directions──▶ grow boards ▶ merge ▶ remove invalid ▶ [nested grids]
```

References cited by the code: ROCHADE, Geiger, Chen, Liu, Abdulrahman, Bok.

## 1. Multi-scale corner extraction (`processLevel`)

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

**Local maxima** (`extractCorners`). A pixel is kept if it is the maximum in a $(2r+1) \times (2r+1)$ window
and above $10\%$ of the global maximum response. The radius $r$ is the `cornerPeakRadius` option (default 7,
a $15 \times 15$ window): two corners closer than $r$ pixels at a given scale cannot both be kept.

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
($1$, $0.75$, $0.5$, …). The estimators weight observations with it (see [Weights](THEORY_distortionCalibration.md#common-points)).

## 2. Corner fitting (`fitCorners`)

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

## 3. Building boards (`buildCheckerboards`)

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
and $E / N \le -0.8$, i.e. $\max e \le 0.2$. Unless `useAllSeeds` is set (it is by default in
`aliceVision_checkerboardDetection`), a corner can belong to one board only.

## 4. Cleaning (`mergeCheckerboards`, `removeInvalidCheckerboards`)

- **Merge.** Boards are sorted by energy. Two boards are aligned on the first corner they share
  (no rotation is tried) and merged if there is no conflict and the merged board's energy is not
  higher than the reference board's.
- **Overlap** (`filterOverlapping`). A board is removed when more than $80\%$ of its own corners
  belong to another board with a lower energy.
- **Invalid boards.** A board is removed if, in any complete square, the angle between its two
  edges at the top-left corner is outside $[\pi/4, 3\pi/4]$, or if within any per-row sliding
  window (default width $1/3$ of the board width, stepped with $50\%$ overlap), two horizontal edges
  of that row or two vertical edges between two consecutive rows make an angle above $\pi/4$ (the
  vertical check does not run along columns). Setting `windowSizeRatio = 1.0` checks each full row
  at once.

## 5. Nested grids (optional, `useNestedGrids`)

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

## Non-square pixels (`detectCheckerboard`)

If the pixel aspect ratio $a \ne 1$ (anamorphic footage) or `doubleSize` is set, the image is
resized to $k\,w \times k\,h / a$ before detection ($k = 2$ with `doubleSize`, else 1), so that the
squares look square. Corner
centers are then scaled back to the source image.

## Board score (`getScore`)

Used to pick the best image per lens (`bestOnly` in `aliceVision_distortionCalibration`):
the best board's number of valid corners plus the mean corner `scale`.
