__version__ = "1.0"

import logging

from meshroom.core import desc
from meshroom.core.utils import VERBOSE_LEVEL

# Special values of the numeric fields meaning "keep the value of the input intrinsic":
# -1 for the positive fields, a large negative value for the offsets and coordinates (which can be negative)
AUTO = -1.0
AUTO_OFFSET = -1000000.0

CAMERA_TYPES = ["pinhole", "equidistant", "equirectangular"]

LOCK_STATES = ["keep", "lock", "unlock"]


class IntrinsicsEditing(desc.Node):
    """
Edit the intrinsic of an SfMData by hand.

The input SfMData must contain exactly one intrinsic, whose camera type must match the selected camera type.
Only the fields of the selected camera type are shown. A field set to 'Keep' keeps the value of the input
intrinsic. Distortion and undistortion are not modified.
"""

    size = desc.DynamicNodeSize("input")
    category = "Calibration/Lens"

    inputs = [
        desc.File(
            name="input",
            label="SfMData",
            description="Input SfMData file.",
            value="",
        ),
        desc.ChoiceParam(
            name="cameraType",
            label="Camera Type",
            description="Camera type of the intrinsic to edit. It must match the type of the input intrinsic.",
            values=CAMERA_TYPES,
            value="pinhole",
        ),
        desc.ChoiceParam(
            name="intrinsicLocked",
            label="Intrinsic Lock",
            description="Lock the whole intrinsic (all its parameters are constant during the refinement).\n"
                        " - keep: Keep the lock state of the input intrinsic.\n"
                        " - lock: Do not refine it.\n"
                        " - unlock: Allow its refinement.",
            values=LOCK_STATES,
            value="keep",
        ),
        desc.FloatParam(
            name="focalLength",
            label="Focal Length (mm)",
            description="Focal length in millimeters (converted to pixels with the sensor width).\n"
                        "'Keep' keeps the value of the input intrinsic.",
            value=AUTO,
            range=(1.0, 500.0, 0.1),
            autoValue=AUTO,
            autoLabel="Keep",
            enabled=lambda node: node.cameraType.value in ("pinhole", "equidistant"),
        ),
        desc.ChoiceParam(
            name="focalLengthLocked",
            label="Focal Length Lock",
            description="Lock the focal length (scale) during the refinement.\n"
                        " - keep: Keep the lock state of the input intrinsic.\n"
                        " - lock: Do not refine it.\n"
                        " - unlock: Allow its refinement.",
            values=LOCK_STATES,
            value="keep",
        ),
        desc.FloatParam(
            name="pixelAspectRatio",
            label="Pixel Aspect Ratio",
            description="Pixel aspect ratio (fy / fx), e.g. the squeeze of an anamorphic lens.\n"
                        "'Keep' keeps the value of the input intrinsic.",
            value=AUTO,
            range=(0.1, 10.0, 0.01),
            autoValue=AUTO,
            autoLabel="Keep",
            enabled=lambda node: node.cameraType.value in ("pinhole", "equidistant"),
        ),
        desc.ChoiceParam(
            name="pixelAspectRatioLocked",
            label="Pixel Aspect Ratio Lock",
            description="Lock the pixel aspect ratio (fy / fx) during the refinement.\n"
                        " - keep: Keep the lock state of the input intrinsic.\n"
                        " - lock: Do not refine it.\n"
                        " - unlock: Allow its refinement.",
            values=LOCK_STATES,
            value="keep",
        ),
        desc.FloatParam(
            name="sensorWidth",
            label="Sensor Width (mm)",
            description="Sensor width in millimeters. The focal length in millimeters is kept (its value in pixels changes),\n"
                        "unless the focal length is edited.\n"
                        "'Keep' keeps the value of the input intrinsic.",
            value=AUTO,
            range=(1.0, 100.0, 0.1),
            autoValue=AUTO,
            autoLabel="Keep",
            enabled=lambda node: node.cameraType.value in ("pinhole", "equidistant"),
        ),
        desc.FloatParam(
            name="sensorHeight",
            label="Sensor Height (mm)",
            description="Sensor height in millimeters (informative only, it does not change the projection).\n"
                        "'Keep' keeps the value of the input intrinsic.",
            value=AUTO,
            range=(1.0, 100.0, 0.1),
            autoValue=AUTO,
            autoLabel="Keep",
            enabled=lambda node: node.cameraType.value in ("pinhole", "equidistant"),
        ),
        desc.GroupAttribute(
            name="principalPoint",
            label="Principal Point (px)",
            description="Principal point, as an offset from the image center in pixels.",
            items=[
                desc.FloatParam(
                    name="x",
                    label="x",
                    description="Horizontal offset from the image center, in pixels.\n"
                                "'Keep' keeps the value of the input intrinsic.",
                    value=AUTO_OFFSET,
                    range=(-10000.0, 10000.0, 1.0),
                    autoValue=AUTO_OFFSET,
                    autoLabel="Keep",
                ),
                desc.FloatParam(
                    name="y",
                    label="y",
                    description="Vertical offset from the image center, in pixels.\n"
                                "'Keep' keeps the value of the input intrinsic.",
                    value=AUTO_OFFSET,
                    range=(-10000.0, 10000.0, 1.0),
                    autoValue=AUTO_OFFSET,
                    autoLabel="Keep",
                ),
            ],
            joinChar=",",
        ),
        desc.ChoiceParam(
            name="principalPointLocked",
            label="Principal Point Lock",
            description="Lock the principal point (offset) during the refinement.\n"
                        " - keep: Keep the lock state of the input intrinsic.\n"
                        " - lock: Do not refine it.\n"
                        " - unlock: Allow its refinement.",
            values=LOCK_STATES,
            value="keep",
        ),
        desc.GroupAttribute(
            name="circleCenter",
            label="Fisheye Circle Center (px)",
            description="Center of the fisheye circle, in absolute pixel coordinates (from the image top-left corner).",
            items=[
                desc.FloatParam(
                    name="x",
                    label="x",
                    description="Horizontal coordinate of the circle center, in pixels.\n"
                                "'Keep' keeps the value of the input intrinsic.",
                    value=AUTO_OFFSET,
                    range=(0.0, 10000.0, 1.0),
                    autoValue=AUTO_OFFSET,
                    autoLabel="Keep",
                ),
                desc.FloatParam(
                    name="y",
                    label="y",
                    description="Vertical coordinate of the circle center, in pixels.\n"
                                "'Keep' keeps the value of the input intrinsic.",
                    value=AUTO_OFFSET,
                    range=(0.0, 10000.0, 1.0),
                    autoValue=AUTO_OFFSET,
                    autoLabel="Keep",
                ),
            ],
            joinChar=",",
            enabled=lambda node: node.cameraType.value == "equidistant",
        ),
        desc.FloatParam(
            name="circleRadius",
            label="Fisheye Circle Radius (px)",
            description="Radius of the fisheye circle, in pixels.\n"
                        "'Keep' keeps the value of the input intrinsic.",
            value=AUTO,
            range=(1.0, 10000.0, 1.0),
            autoValue=AUTO,
            autoLabel="Keep",
            enabled=lambda node: node.cameraType.value == "equidistant",
        ),
        desc.ChoiceParam(
            name="verboseLevel",
            label="Verbose Level",
            description="Verbosity level (fatal, error, warning, info, debug, trace).",
            values=VERBOSE_LEVEL,
            value="info",
        ),
    ]

    outputs = [
        desc.File(
            name="output",
            label="SfMData",
            description="Path to the output SfMData file.",
            value="{nodeCacheFolder}/sfmData.usda",
        ),
    ]

    @staticmethod
    def applyLock(attr, label, getter, setter):
        """ Set the lock state of a parameter from a 'keep'/'lock'/'unlock' choice attribute. """
        if attr.value == "keep":
            return
        locked = attr.value == "lock"
        logging.info(f"{label} locked: {getter()} -> {locked}")
        setter(locked)

    def processChunk(self, chunk):
        import math

        import numpy as np
        from pyalicevision import camera, sfmData, sfmDataIO

        node = chunk.node
        # Python logging has no 'fatal' nor 'trace' level names: map the AliceVision verbose levels
        logLevels = {"fatal": logging.CRITICAL, "error": logging.ERROR, "warning": logging.WARNING,
                     "info": logging.INFO, "debug": logging.DEBUG, "trace": logging.DEBUG}
        logging.getLogger().setLevel(logLevels.get(node.verboseLevel.value, logging.INFO))

        cameraType = node.cameraType.value

        def edited(attr):
            """ Value of the field, or None if it is 'Keep' or not shown for this camera type. """
            if not attr.enabled or attr.value == attr.desc.autoValue:
                return None
            if attr.desc.autoValue == AUTO and attr.value <= 0.0:
                raise RuntimeError(f"Invalid value for {attr.fullName}: {attr.value} (must be positive).")
            return attr.value

        data = sfmData.SfMData()
        if not sfmDataIO.load(data, node.input.value, sfmDataIO.ALL):
            raise RuntimeError(f"Can't open the SfMData file at {node.input.value}")

        intrinsics = data.getIntrinsics()
        if len(intrinsics) != 1:
            raise RuntimeError(f"The input SfMData must contain exactly one intrinsic, found {len(intrinsics)}.")
        intrinsicId = list(intrinsics.keys())[0]
        intrinsic = intrinsics[intrinsicId]

        inputType = intrinsic.getTypeStr()
        if inputType != cameraType:
            raise RuntimeError(f"The input intrinsic {intrinsicId} is of type '{inputType}', "
                               f"but the selected camera type is '{cameraType}'.")

        scaleOffset = camera.IntrinsicScaleOffset.cast(intrinsic)

        def logChange(label, old, new):
            logging.info(f"{label}: {old} -> {new}")

        # Read the input focal length in mm before editing the sensor size: the sensor width converts it to pixels,
        # so a sensor width edit must keep the focal length in mm, not in pixels
        inputFocalLength = scaleOffset.getFocalLength()
        inputPixelAspectRatio = scaleOffset.getPixelAspectRatio()


        # Edit the sensor size if specified in the node inputs
        sensorWidth = edited(node.sensorWidth)
        if sensorWidth is not None:
            logChange("Sensor width (mm)", intrinsic.sensorWidth(), sensorWidth)
            intrinsic.setSensorWidth(sensorWidth)
        sensorHeight = edited(node.sensorHeight)
        if sensorHeight is not None:
            logChange("Sensor height (mm)", intrinsic.sensorHeight(), sensorHeight)
            intrinsic.setSensorHeight(sensorHeight)

        # Edit the focal length and pixel aspect ratio if specified in the node inputs
        focalLength = edited(node.focalLength)
        pixelAspectRatio = edited(node.pixelAspectRatio)
        focalLengthEdited = focalLength is not None
        if focalLength is not None or pixelAspectRatio is not None or sensorWidth is not None:
            if focalLength is None:
                focalLength = inputFocalLength
            if pixelAspectRatio is None:
                pixelAspectRatio = inputPixelAspectRatio
            # A kept value read from the input can be invalid (e.g. a NaN ratio from a null scale,
            # or a focal length in mm from an unknown input sensor width)
            for label, value in (("focal length (mm)", focalLength), ("pixel aspect ratio", pixelAspectRatio),
                                 ("sensor width (mm)", intrinsic.sensorWidth())):
                if not math.isfinite(value) or value <= 0.0:
                    raise RuntimeError(f"Invalid {label}: {value}. Set it explicitly to a positive value.")
            logChange("Focal length (mm)", inputFocalLength, focalLength)
            logChange("Pixel aspect ratio", inputPixelAspectRatio, pixelAspectRatio)
            oldScale = tuple(np.asarray(scaleOffset.getScale(), dtype=float).ravel())
            scaleOffset.setFocalLength(focalLength, pixelAspectRatio)
            scale = np.asarray(scaleOffset.getScale(), dtype=float).ravel()
            if not np.all(np.isfinite(scale)) or np.any(scale <= 0.0):
                raise RuntimeError(f"The focal length edit gives an invalid focal length in pixels: {scale.tolist()}.")
            logChange("Focal length (px)", oldScale, tuple(scale))
            # The focal length prior follows the focal length in pixels. An unused prior (-1) stays unused,
            # unless the focal length itself is edited
            oldInitialScale = np.asarray(scaleOffset.getInitialScale(), dtype=float).ravel()
            priorUsed = oldInitialScale[0] > 0.0
            if priorUsed or focalLengthEdited:
                scaleOffset.setInitialScale(scale)
                logChange("Initial focal length (px)", tuple(oldInitialScale), tuple(scale))

        # Edit the principal point offset if specified in the node inputs
        offsetX = edited(node.principalPoint.x)
        offsetY = edited(node.principalPoint.y)
        if offsetX is not None or offsetY is not None:
            offset = np.asarray(scaleOffset.getOffset(), dtype=float).ravel()
            newOffset = offset.copy()
            if offsetX is not None:
                newOffset[0] = offsetX
            if offsetY is not None:
                newOffset[1] = offsetY
            logChange("Principal point offset (px)", tuple(offset), tuple(newOffset))
            scaleOffset.setOffset(newOffset)

        # Edit the fisheye circle parameters if specified in the node inputs
        if cameraType == "equidistant":
            equidistant = camera.Equidistant.cast(intrinsic)
            centerX = edited(node.circleCenter.x)
            if centerX is not None:
                logChange("Fisheye circle center X (px)", equidistant.getCircleCenterX(), centerX)
                equidistant.setCircleCenterX(centerX)
            centerY = edited(node.circleCenter.y)
            if centerY is not None:
                logChange("Fisheye circle center Y (px)", equidistant.getCircleCenterY(), centerY)
                equidistant.setCircleCenterY(centerY)
            radius = edited(node.circleRadius)
            if radius is not None:
                logChange("Fisheye circle radius (px)", equidistant.getCircleRadius(), radius)
                equidistant.setCircleRadius(radius)

        # Apply locks to the intrinsic parameters if specified in the node inputs
        self.applyLock(node.intrinsicLocked, "Intrinsic", intrinsic.isLocked,
                       lambda locked: intrinsic.lock() if locked else intrinsic.unlock())
        self.applyLock(node.focalLengthLocked, "Focal length", scaleOffset.isScaleLocked, scaleOffset.setScaleLocked)
        self.applyLock(node.pixelAspectRatioLocked, "Pixel aspect ratio", scaleOffset.isRatioLocked, scaleOffset.setRatioLocked)
        self.applyLock(node.principalPointLocked, "Principal point", scaleOffset.isOffsetLocked, scaleOffset.setOffsetLocked)

        if not sfmDataIO.save(data, node.output.value, sfmDataIO.ALL):
            raise RuntimeError(f"Can't save the SfMData file at {node.output.value}")
            
        logging.info(f"Saved the edited SfMData to {node.output.value}")
