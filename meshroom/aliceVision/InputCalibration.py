__version__ = "1.0"

from meshroom.core import desc

# Special value of the fields meaning "unknown": it is passed as is to the connected nodes
# (e.g. IntrinsicsEditing, where it keeps the value of the input intrinsic)
AUTO = -1.0


def _syncShotSensor(node):
    """If the shot is not cropped, set the shot sensor size to the lens grid sensor size."""
    if node.shotIsCropped.value:
        return
    node.shotSensorWidth.value = node.lensGridSensorWidth.value
    node.shotSensorHeight.value = node.lensGridSensorHeight.value


class InputCalibration(desc.InitNode):
    """
Provide the calibration of a camera: the focal length and the sensor sizes used for the lens grid and for the shot.

A field set to 'Unknown' is not provided.

If "Shot Is Cropped" is disabled, the shot uses the same sensor area as the lens grid:
the shot sensor size is set to the lens grid sensor size and cannot be edited.
"""

    category = "Calibration/Lens"

    inputs = [
        desc.FloatParam(
            name="focalLength",
            label="Focal Length",
            description="Focal length (in mm).\n"
                        "'Unknown' if it is not provided.",
            value=AUTO,
            range=(1.0, 500.0, 0.1),
            autoValue=AUTO,
            autoLabel="Unknown",
            exposed=True,
        ),
        desc.FloatParam(
            name="lensGridSensorWidth",
            label="Lens Grid Sensor Width",
            description="Width of the sensor area used to shoot the lens grid (in mm).\n"
                        "'Unknown' if it is not provided.",
            value=AUTO,
            range=(1.0, 100.0, 0.1),
            autoValue=AUTO,
            autoLabel="Unknown",
            exposed=True,
        ),
        desc.FloatParam(
            name="lensGridSensorHeight",
            label="Lens Grid Sensor Height",
            description="Height of the sensor area used to shoot the lens grid (in mm).\n"
                        "'Unknown' if it is not provided.",
            value=AUTO,
            range=(1.0, 100.0, 0.1),
            autoValue=AUTO,
            autoLabel="Unknown",
            exposed=True,
        ),
        desc.BoolParam(
            name="shotIsCropped",
            label="Shot Is Cropped",
            description="Whether the shot uses a different sensor area than the lens grid.\n"
                        "If disabled, the shot sensor size is set to the lens grid sensor size.",
            value=False,
        ),
        desc.FloatParam(
            name="shotSensorWidth",
            label="Shot Sensor Width",
            description="Width of the sensor area used for the shot (in mm).\n"
                        "Set to the lens grid sensor width if the shot is not cropped.\n"
                        "'Unknown' if it is not provided.",
            value=AUTO,
            range=(1.0, 100.0, 0.1),
            autoValue=AUTO,
            autoLabel="Unknown",
            exposed=True,
        ),
        desc.FloatParam(
            name="shotSensorHeight",
            label="Shot Sensor Height",
            description="Height of the sensor area used for the shot (in mm).\n"
                        "Set to the lens grid sensor height if the shot is not cropped.\n"
                        "'Unknown' if it is not provided.",
            value=AUTO,
            range=(1.0, 100.0, 0.1),
            autoValue=AUTO,
            autoLabel="Unknown",
            exposed=True,
        ),
    ]

    def onNodeCreated(self, node):
        _syncShotSensor(node)

    def onShotIsCroppedChanged(self, node):
        _syncShotSensor(node)

    def onLensGridSensorWidthChanged(self, node):
        _syncShotSensor(node)

    def onLensGridSensorHeightChanged(self, node):
        _syncShotSensor(node)

    # Undo the edits of the shot sensor size while the shot is not cropped
    def onShotSensorWidthChanged(self, node):
        _syncShotSensor(node)

    def onShotSensorHeightChanged(self, node):
        _syncShotSensor(node)
