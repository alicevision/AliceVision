# camera — theory

This page describes the mathematics behind the camera models of the `camera` module.
For a short introduction to the module, see [README.md](README.md).

Every formula below is taken from the code. The class (and file) implementing it is given
next to each model so you can go from the formula to the implementation.

- [Projection pipeline](#projection-pipeline)
- [Projection models](#projection-models): [Pinhole](#pinhole), [Equidistant](#equidistant), [Equirectangular](#equirectangular)
- [Distortion vs undistortion](#distortion-vs-undistortion)
- [Distortion models](#distortion-models)
- [Undistortion models](#undistortion-models)

## Projection pipeline

All camera models (`IntrinsicBase` subclasses) follow the same chain of steps.
Only the second step, the *model mapping*, changes from one model to another.

```
 world point X ──pose──▶ camera frame Xc ──model mapping──▶ camera plane p
       ──distortion──▶ distorted p_d ──cam2ima──▶ pixel x
```

### 1. Pose: world → camera frame

The pose (`geometry::Pose3`) stores the world → camera transform $[R|t]$: the rotation $R$
and the translation $t = -R\,C$, where $C$ is the camera center in world coordinates (`center()`).
It moves a world point into the camera frame:

$$
X_c = R\,(X - C) = R\,X + t, \qquad t = -R\,C
$$

In the camera frame, the camera looks along $+Z$, $X$ points right and $Y$ points down.
`transformProject(pose, X)` applies the pose then calls `project(Xc)`.

### 2. Model mapping: camera frame → camera plane

Each model maps the 3D direction $X_c$ to a 2D point $p$ in its *camera plane*.
This is the only model-specific step; see [Projection models](#projection-models).
The camera plane is a unitless, normalized space: its scale depends on the model.

### 3. Distortion: camera plane → distorted camera plane

Real lenses bend light. `addDistortion(p)` applies the lens model attached to the intrinsic,
if any, and gives the distorted point $p_d$. See [Distortion vs undistortion](#distortion-vs-undistortion).
Calling `project(X, false)` skips this step.

### 4. Image mapping: camera plane → pixels (`cam2ima`)

`IntrinsicScaleOffset::cam2ima` scales the point and shifts it to the principal point:

$$
x = p_d \odot s + c, \qquad c = \left(\tfrac{w}{2}, \tfrac{h}{2}\right) + o
$$

- $s = (s_x, s_y)$: the *scale* (`getScale()`), a focal length in pixels for the pinhole model.
- $o$: the *offset* (`getOffset()`): the principal point is stored as an offset from the image center.
- $c$: the principal point (`getPrincipalPoint()`).
- $\odot$: per-component product.

`ima2cam` is the exact inverse: $p_d = (x - c) \oslash s$ (per-component division).
`Equidistant` overrides both functions (see below).

### Back-projection: pixel → ray

The reverse chain gives the direction of the ray that hits a pixel:
`backProjectUnit(x)` returns it in the camera frame, and `applyIntrinsicExtrinsic`
(`IntrinsicBase.hpp`) in the world frame:

```
 pixel x ──ima2cam──▶ p_d ──removeDistortion──▶ p ──toUnitSphere──▶ ray in camera frame ──Rᵀ──▶ ray in world frame
```

`toUnitSphere(p)` is the inverse of the model mapping: it returns a unit 3D direction.
A pixel gives a ray, not a point: the depth along the ray is unknown.

## Projection models

Each model is described with the same four items: the mapping to the camera plane, its inverse
(`toUnitSphere`), the field of view, and whether distortion applies.

| Model | Class | Typical optics | Field of view | Distortion |
|---|---|---|---|---|
| Pinhole | `Pinhole` | standard and wide-angle lenses | < 180° | `Distortion` and/or `Undistortion` |
| Equidistant | `Equidistant` | fisheye lenses | can exceed 180° | `Distortion` only |
| Equirectangular | `Equirectangular` | 360° panoramas | 360° × 180° | none |

The model type is given by `EINTRINSIC` (`cameraCommon.hpp`).

### Pinhole

`Pinhole` (`Pinhole.hpp`, `Pinhole.cpp`)

A pinhole camera lets light through a tiny hole, with no lens. Each scene point is projected
along a straight line through the hole onto the image plane.

![The pinhole camera model. An oriented central projective camera.](../../../docs/img/pinholeCamera.png)

**Mapping.** Perspective division by depth:

$$
p = \left(\frac{X_c}{Z_c}, \frac{Y_c}{Z_c}\right)
$$

Then `cam2ima` multiplies by the focal lengths in pixels $s = (f_x, f_y)$ and adds the
principal point $c = (c_u, c_v)$. Without distortion, the whole chain is the classic
projection matrix $P = K[R|t]$:

$$
\lambda
\begin{bmatrix} x \\ y \\ 1 \end{bmatrix}
=
\underbrace{\begin{bmatrix} f_x & 0 & c_u \\ 0 & f_y & c_v \\ 0 & 0 & 1 \end{bmatrix}}_{K}
\begin{bmatrix} R & t \end{bmatrix}
\begin{bmatrix} X \\ 1 \end{bmatrix},
\qquad \lambda = Z_c
$$

`Pinhole::K()` returns $K$. $f_x \ne f_y$ models non-square pixels.

**Inverse.** `toUnitSphere(p)` normalizes $(p_x, p_y, 1)$.

**Field of view.** Using the focal length in millimeters $f_{mm} = \text{sensorWidth} \cdot f_x / w$:

$$
\text{FOV}_h = 2 \arctan\!\left(\frac{\text{sensorWidth}/2}{f_{mm}}\right)
$$

and the same with the sensor height and $f_y$ for $\text{FOV}_v$.
`isVisibleRay` accepts a ray if it is in front of the camera ($Z_c > 0$) and its projection
falls inside the box spanned by the four undistorted image corners.

**Distortion.** Yes: any `Distortion` and/or `Undistortion`.

### Equidistant

`Equidistant` (`Equidistant.hpp`, `Equidistant.cpp`)

A fisheye model: the distance from the image center is proportional to the angle between the
ray and the optical axis ($r = f\,\theta$), instead of $r = f \tan\theta$ for the pinhole.
It handles fields of view of 180° and more. Fisheye images are often a disc: the
*image circle* (center and radius in pixels, `getCircleCenter()`, `getCircleRadius()`).

**Mapping.** With $\theta$ the angle from the optical axis and $\varphi$ the angle around it:

$$
\theta = \operatorname{atan2}\!\left(\sqrt{X_c^2 + Y_c^2},\, Z_c\right), \qquad
\varphi = \operatorname{atan2}(Y_c, X_c)
$$

The radius is normalized so that the edge of the field of view maps to radius 1:

$$
\rho = \frac{\theta}{\text{FOV}/2}, \qquad p = \rho\,(\cos\varphi, \sin\varphi)
$$

**Image mapping.** `Equidistant` overrides `cam2ima`: the scale is the image-circle radius $R$,
not the focal length:

$$
x = R\,p_d + c, \qquad p_d = (x - c)/R \;\;(\texttt{ima2cam})
$$

Here $c$ is the principal point (image center + offset), as for the other models.
The circle center is only used by `isVisibleRay`.

**Inverse.** `toUnitSphere(p)`: $\theta = \lVert p \rVert \cdot \text{FOV}/2$,
$\varphi = \operatorname{atan2}(p_y, p_x)$, ray $= (\cos\varphi \sin\theta,\ \sin\varphi \sin\theta,\ \cos\theta)$.

**Field of view.** The focal length $f_x$ (pixels) only enters through the field of view:

$$
f_{mm} = f_x \cdot \frac{\text{sensorWidth}}{\max(w, h)}, \qquad
\text{FOV} = \frac{\min(\text{sensorWidth}, \text{sensorHeight})}{f_{mm}}
$$

It is the same horizontally and vertically. `isVisibleRay` accepts rays up to $1.2 \times$ the
half field of view whose projection falls inside the image circle.

**Distortion.** A `Distortion` only: `Equidistant` cannot hold an `Undistortion`
(`createIntrinsic` drops it). It is applied in the normalized camera plane $p$ (radius 1 at the
edge of the field of view). Executables that create an `Equidistant` pick:
`DistortionRadialK3` in `aliceVision_panoramaInit`, and `DistortionRadialK3PT` in
`aliceVision_split360Images` (dual-fisheye mode). The latter uses other models with `Pinhole`:
`DistortionRadialK3` for its default equirectangular mode, `DistortionFisheye` for dual-fisheye
with the `fisheye4` option.

> Do not confuse this model with the *fisheye distortions* (`DistortionFisheye`, `DistortionFisheye1`):
> those are lens distortions applied on top of a `Pinhole` camera plane.

### Equirectangular

`Equirectangular` (`Equirectangular.hpp`, `Equirectangular.cpp`)

The whole sphere of directions unrolled onto a rectangle, like a world map: longitude
horizontally, latitude vertically. Used for 360° panoramas.

**Mapping.** The camera plane holds angles in radians:

$$
p = (\lambda, \phi), \qquad
\lambda = \operatorname{atan2}(X_c, Z_c) \in [-\pi, \pi], \qquad
\phi = \arcsin\!\left(\frac{Y_c}{\lVert X_c \rVert}\right) \in \left[-\tfrac{\pi}{2}, \tfrac{\pi}{2}\right]
$$

Then the standard `cam2ima`, whose scale is here in pixels per radian.
The class does not enforce any value: for a full-sphere image of width $w$ and height $h$,
callers set the scale to $s = \left(\frac{w}{2\pi}, \frac{h}{\pi}\right)$ and the offset to zero
(for instance `aliceVision_intrinsicsTransforming`).

**Inverse.** `toUnitSphere(p)`: ray $= (\cos\phi \sin\lambda,\ \sin\phi,\ \cos\phi \cos\lambda)$.

**Field of view.** $2\pi$ horizontally, $\pi$ vertically. Every ray is visible.

**Distortion.** Not supported: `createIntrinsic` never attaches a lens model to it, and
`project` / `transformProject` never call `addDistortion`.

## Distortion vs undistortion

Real lenses do not follow the ideal models above: straight lines look curved, mostly near the
image borders. The module offers two families of lens models to describe this.
They describe the same physical effect, but in opposite directions and in different spaces.

| | `Distortion` | `Undistortion` |
|---|---|---|
| Direction of the formula | ideal → distorted (`addDistortion`) | distorted → ideal (`undistort`) |
| Space | normalized camera plane $p$ (after the model mapping) | pixels, normalized by the image half-diagonal |
| Depends on the focal length | yes, through the camera plane (`ima2cam`) | no (pixel to pixel) |
| Other direction | `removeDistortion`: solved numerically, except `DistortionFisheye1` (closed form) | `inverse`: solved numerically (Newton) |
| Origin | photogrammetry / OpenCV-style models | 3DEqualizer (VFX) lens models |
| Typical use | estimated during SfM, bundle adjustment | lens-grid calibration (`aliceVision_distortionCalibration`), exchange with VFX tools (`aliceVision_exportDistortion`) |

### Why two directions?

Projecting a 3D point needs ideal → distorted, which a `Distortion` gives directly.
Measuring a lens on a calibration grid is simpler in the other direction:
the grid is seen distorted, and the model says where each point should be.
3DEqualizer models are written this way, so `Undistortion` keeps their convention, and parameters
can be exchanged with VFX tools without conversion.

Whatever the direction of the formula, the other direction is always available.
It is just more expensive: it is found by iteration.

### How they combine in a camera

An intrinsic with lens models (`IntrinsicScaleOffsetDisto`) holds an optional `Distortion` and an
optional `Undistortion` (`getDistortion()`, `getUndistortion()`). A `Pinhole` can have either,
both or none; an `Equidistant` only a `Distortion`; an `Equirectangular` none.
When both are set, they are chained (`IntrinsicScaleOffsetDisto.hpp`):

```
addDistortion(p):     p ──Distortion::addDistortion──▶ ──cam2ima──▶ Undistortion::inverse ──ima2cam──▶ p_d
removeDistortion(p_d): p_d ──cam2ima──▶ Undistortion::undistort ──ima2cam──▶ ──Distortion::removeDistortion──▶ p
```

The `Undistortion` runs in pixels, so the chain goes through `cam2ima` / `ima2cam` around it.
`addDistortionOnly` / `removeDistortionOnly` apply the `Distortion` alone.

### Undistorting an image

`UndistortImage` (`cameraUndistortImage.hpp`) creates the image a lens-free camera would see.
It works backwards: for each pixel of the *output* image it computes where that pixel comes from in
the *input* image, then samples the input there (bilinear). So undistorting an image uses the
*add* direction, which avoids holes in the output. There are two overloads:

- **One intrinsic** (used by `aliceVision_prepareDenseScene`): input pixel = `getDistortedPixel(output pixel)`,
  i.e. `cam2ima(addDistortion(ima2cam(·)))` on the same camera. With `correctPrincipalPoint`, a
  `Pinhole` output is also re-centered so its principal point is the image center.
- **Source and output intrinsics**, plus an optional output `Undistortion`:

```
output pixel ──[Undistortion::inverse]──▶ ──ima2cam (output)──▶ ──addDistortion (source)──▶ ──cam2ima (source)──▶ input pixel
```

When an `Undistortion` is attached, the add direction is `Undistortion::inverse`: Newton iterations
for every pixel, so undistorting such an image is noticeably slower.

### Undistortion normalization

`Undistortion::undistort` centers the pixel on the lens center $c$ and divides by $d$, the
half-diagonal of the image (`getDiagonal()`). The lens center is the image center plus the
`Undistortion`'s own offset (`Undistortion::getOffset()`), separate from the intrinsic's
principal-point offset. The image center is computed with integer division ($\lfloor w/2 \rfloor$,
$\lfloor h/2 \rfloor$), so it differs by half a pixel from `IntrinsicScaleOffset` for odd sizes.

$$
n_x = \frac{x - c_x}{d}, \qquad n_y = \frac{y - c_y}{a\, d}, \qquad
d = \tfrac{1}{2}\sqrt{w^2 + (h / a)^2}
$$

where $a$ is the pixel aspect ratio (`getPixelAspectRatio()`); $a = 1$ when the image is already
desqueezed (`isDesqueezed()`). The model formula (`undistortNormalized`) is applied to $n$,
then the result is converted back to pixels the same way.
`setDiagonal` overrides $d$, for plates whose size differs from the calibration grid.

## Distortion models

All `Distortion` models act on the camera-plane point $p = (x, y)$, with $r = \lVert p \rVert$.
They are created with `createDistortion(EDISTORTION, params)` (`camera.hpp`).
Parameters are listed in storage order (`getParameters()`).

### DistortionRadialK1

`DistortionRadialK1` (`DistortionRadial.hpp`) — parameters: $k_1$. A simple radial model for
lenses with mild barrel or pincushion distortion.

$$
p_d = p\,(1 + k_1 r^2)
$$

**Inverse:** the undistorted radius is found by bisection on $r^2$ (`bisection_Radius_Solve`).

### DistortionRadialK3

`DistortionRadialK3` (`DistortionRadial.hpp`) — parameters: $k_1, k_2, k_3$. The standard
polynomial radial model (the radial part of the OpenCV model).

$$
p_d = p\,(1 + k_1 r^2 + k_2 r^4 + k_3 r^6)
$$

**Inverse:** bisection on $r^2$, as for `DistortionRadialK1`.

### DistortionRadialK3PT

`DistortionRadialK3PT` (`DistortionRadial.hpp`) — parameters: $k_1, k_2, k_3$.
The same polynomial, normalized so that the radius $r = 1$ is unchanged:

$$
p_d = p\,\frac{1 + k_1 r^2 + k_2 r^4 + k_3 r^6}{1 + k_1 + k_2 + k_3}
$$

With `Equidistant`, $r = 1$ is the edge of the field of view: the distortion reshapes the image
without changing the field of view, so it does not compete with the focal length during optimization.

**Inverse:** bisection on $r^2$, as for `DistortionRadialK1`.

### DistortionBrown

`DistortionBrown` (`DistortionBrown.hpp`) — parameters: $k_1, k_2, k_3, t_1, t_2$.
Radial plus tangential distortion (Brown–Conrady). Tangential terms model a lens not exactly
parallel to the sensor. Same as OpenCV's model with $t_1 = p_1$, $t_2 = p_2$.

$$
\begin{aligned}
x_d &= x\,(1 + k_1 r^2 + k_2 r^4 + k_3 r^6) + 2 t_1 x y + t_2 (r^2 + 2x^2) \\
y_d &= y\,(1 + k_1 r^2 + k_2 r^4 + k_3 r^6) + t_1 (r^2 + 2y^2) + 2 t_2 x y
\end{aligned}
$$

**Inverse:** Newton iterations, until the error is below $10^{-8}$ or after 11 steps.

### DistortionFisheye

`DistortionFisheye` (`DistortionFisheye.hpp`) — parameters: $k_1, k_2, k_3, k_4$.
Fisheye model of Kannala–Brandt, as in OpenCV's `fisheye` module. Used on a `Pinhole` camera:
$r$ is the tangent of the angle $\theta$ to the optical axis, and the model works on the angle.

$$
\theta = \arctan r, \qquad
\theta_d = \theta\,(1 + k_1 \theta^2 + k_2 \theta^4 + k_3 \theta^6 + k_4 \theta^8), \qquad
p_d = p\,\frac{\theta_d}{r}
$$

Only for full-frame fisheyes (field of view < 180°), since the pinhole plane cannot hold rays
at 90° or more.

**Inverse:** fixed-point iterations on $\theta$ (20 iterations), then $r = \tan\theta$.

### DistortionFisheye1

`DistortionFisheye1` (`DistortionFisheye1.hpp`) — parameter: $\omega$ (stored as $k_1$).
The FOV model of Devernay and Faugeras, with a single parameter. Used on a `Pinhole` camera.

$$
r_d = \frac{\arctan\!\left(2 r \tan\frac{\omega}{2}\right)}{\omega}, \qquad p_d = p\,\frac{r_d}{r}
$$

**Inverse:** closed form, $r = \dfrac{\tan(r_d\,\omega)}{2 \tan\frac{\omega}{2}}$.

## Undistortion models

All `Undistortion` models act on the normalized distorted point $n = (x, y)$
(see [Undistortion normalization](#undistortion-normalization)), with $r^2 = x^2 + y^2$, and
return the undistorted point. They are created with `createUndistortion(EUNDISTORTION, …)`.
The inverse (`inverseNormalized`) is always solved by Newton iterations, until the error is below $10^{-8}$ or after 101 steps.

### UndistortionRadialK3

`UndistortionRadialK3` (`UndistortionRadial.hpp`) — parameters: $k_1, k_2, k_3$.
The radial polynomial, but in the undistort direction:

$$
n_u = n\,(1 + k_1 r^2 + k_2 r^4 + k_3 r^6)
$$

### Undistortion3DEClassicLD

`Undistortion3DEClassicLD` (`Undistortion3DEClassicLD.hpp`) — 3DEqualizer *Classic LD model*.
Parameters: distortion $c_2$, anamorphic squeeze $s_q$, curvature $c_x$, curvature $c_y$,
quartic distortion $c_4$.

$$
\begin{aligned}
x_u &= x \left(1 + \frac{c_2}{s_q} x^2 + \frac{c_2 + c_x}{s_q} y^2
      + \frac{c_4}{s_q} (x^4 + 2x^2y^2 + y^4)\right) \\
y_u &= y \left(1 + (c_2 + c_y)\, x^2 + c_2\, y^2 + c_4 (x^4 + 2x^2y^2 + y^4)\right)
\end{aligned}
$$

### Undistortion3DERadial4

`Undistortion3DERadial4` (`Undistortion3DERadial4.hpp`) — 3DEqualizer *Radial – Standard, Degree 4*.
Parameters: $c_2$ (distortion degree 2), $u_1$, $v_1$ (decentering degree 2), $c_4$ (quartic
distortion degree 4), $u_3$, $v_3$ (decentering degree 4), $\varphi$ (cylindric direction),
$b$ (cylindric bending).

Radial and decentering part:

$$
\begin{aligned}
x' &= x\,(1 + c_2 r^2 + c_4 r^4) + (r^2 + 2x^2)(u_1 + u_3 r^2) + 2xy\,(v_1 + v_3 r^2) \\
y' &= y\,(1 + c_2 r^2 + c_4 r^4) + (r^2 + 2y^2)(v_1 + v_3 r^2) + 2xy\,(u_1 + u_3 r^2)
\end{aligned}
$$

Then the cylindric bending, a stretch by $q = \sqrt{1 + b}$ along the direction $\varphi$:

$$
n_u = \begin{bmatrix}
\cos^2\!\varphi\, q + \frac{\sin^2\!\varphi}{q} & (q - \frac{1}{q}) \cos\varphi \sin\varphi \\
(q - \frac{1}{q}) \cos\varphi \sin\varphi & \frac{\cos^2\!\varphi}{q} + \sin^2\!\varphi\, q
\end{bmatrix}
\begin{bmatrix} x' \\ y' \end{bmatrix}
$$

3DEqualizer uses a *y up* convention and AliceVision *y down*: the code negates $v_1$, $v_3$ and
$\varphi$ before applying these formulas. The stored parameters keep the 3DEqualizer values.

### Undistortion3DEAnamorphic4

`Undistortion3DEAnamorphic4` (`Undistortion3DEA4.hpp`) — 3DEqualizer *Anamorphic – Standard, Degree 4*,
for anamorphic lenses, whose distortion differs horizontally and vertically.
Parameters: $c_{x02}, c_{y02}, c_{x22}, c_{y22}, c_{x04}, c_{y04}, c_{x24}, c_{y24}, c_{x44}, c_{y44}$,
then the lens rotation $\varphi$ and the squeeze factors $s_x$, $s_y$.

Here $a$ is always the stored pixel aspect ratio (`getPixelAspectRatio()`), even when the image is
desqueezed: unlike the normalization above, this model does not replace it by 1.

**Step 1.** Undo the pixel aspect ratio and rotate by $\varphi$:
$(x_r, y_r) = R(\varphi)\,(x / a,\ y)$.

**Step 2.** Apply the base model, with $r^2 = x_r^2 + y_r^2$ and $\theta = \operatorname{atan2}(y_r, x_r)$:

$$
\begin{aligned}
x' &= x_r \left(1 + c_{x02} r^2 + c_{x04} r^4 + c_{x22} r^2 \cos 2\theta + c_{x24} r^4 \cos 2\theta + c_{x44} r^4 \cos 4\theta\right) \\
y' &= y_r \left(1 + c_{y02} r^2 + c_{y04} r^4 + c_{y22} r^2 \cos 2\theta + c_{y24} r^4 \cos 2\theta + c_{y44} r^4 \cos 4\theta\right)
\end{aligned}
$$

**Step 3.** Squeeze and rotate back: $n_u = R(-\varphi)\,(a\, s_x\, x',\ s_y\, y')$.

### Undistortion3DEAnamorphic4Fisheye

`Undistortion3DEAnamorphic4Fisheye` (`Undistortion3DEA4Fisheye.hpp`) — `Undistortion3DEAnamorphic4` followed by
an equidistant to rectilinear step, for very wide anamorphic lenses (about 100° horizontally), whose edges
an even polynomial on a pinhole base cannot follow. The undistorted image is still rectilinear: the
intrinsic stays a `Pinhole`.
Parameters: the 13 parameters of `Undistortion3DEAnamorphic4`, in the same order, then $F$.

**Steps 1 to 3** as `Undistortion3DEAnamorphic4`, giving $n_u$.

**Step 4.** With $r = \lVert n_u \rVert$:

$$
n_u' = n_u \, \frac{F \tan(r / F)}{r} \qquad (n_u' = n_u \text{ at } r = 0)
$$

The step is applied on $n_u$ because that space is isotropic in the scene for both kinds of plates:
`undistort` turns it into pixels as $(n_x\, h,\ n_y\, h\, a)$ ($a = 1$ if desqueezed), so $n_u$ is the
desqueezed offset from the center divided by the half diagonal $h$. A squeezed plate and the same plate
desqueezed (twice as wide, so twice the diagonal) give the same $n_u$, hence the same $F$. In the
polynomial's own space (steps 1 and 2) the step would be an ellipse in the scene.

$F$ is in the units of $n_u$ (desqueezed pixels divided by $h$). As $F \to \infty$ the model tends to
`Undistortion3DEAnamorphic4`; the default $F = 10^6$ makes the default parameters (almost) the identity.
Points with $r / F \geq \pi / 2$ have no rectilinear image: their undistortion is NaN. The inverse undoes
step 4 in closed form ($n_u = n_u'\, F \arctan(\lVert n_u' \rVert / F) / \lVert n_u' \rVert$), then steps 1 to 3 by
Newton iterations.

**Stretch.** Step 4 stretches the image: by $1/\cos^2(r/F) = 1 + \rho^2$ radially and
$\tan(r/F)/(r/F) = \rho / \arctan\rho$ tangentially, with $\rho = \lVert n_u' \rVert / F$.
`getResidualScaling` returns it as a 2×2 matrix in the isotropic undistorted pixel space
$(x,\ y / a)$, and `hasResidualScaling` is true: the calibration divides its residuals by it
(see `calibration/THEORY_distortionCalibration.md`). Other models return the identity and false.

**Nuke export.** `aliceVision_exportDistortion` writes the model as a Nuke group of two 3DE nodes, in this order:
`LD_3DE4_Anamorphic_Standard_Degree_4` (steps 1 to 3, the same node as for `3deanamorphic4`), then
`LD_3DE4_Radial_Fisheye_Equidistant_Degree_8` with all coefficients at zero (step 4). The fisheye node shares the
filmback, lens center offset and pixel aspect of the anamorphic node, and its focal length is $F$ converted from
diagonal units to filmback units: $F \cdot d \cdot w_{cm} / w$, with $d$ the normalization diagonal, $w_{cm}$ the
filmback width and $w$ the image width in pixels. The reverse order does not match the model.

The inverse of the model applies the inverse steps in the reverse order: switching the `direction` knob of both
nodes is not enough. The group therefore holds two chains, the undistort chain above and a distort chain (the
fisheye node, then the anamorphic node, both in the distort direction), and a `direction` knob on the group
(`undistort` or `distort`) selects one through a `Switch` node.
