__version__ = "1.0"

from meshroom.core import desc
from meshroom.core.utils import VERBOSE_LEVEL


class ConvertDistortion(desc.AVCommandLineNode):
    """
Convert the lens distortion model of cameras in an SfMData scene between different representations.

Some algorithms operate on distortion models (which map from distorted image coordinates to
undistorted coordinates), while others use undistortion models (the inverse mapping).
This node converts all camera intrinsics in the scene from one representation to the other,
fitting a new model that approximates the inverse of the original.
"""

    commandLine = "aliceVision_convertDistortion {allParams}"
    size = desc.DynamicNodeSize("input")

    category = "Calibration/Lens"
    inputs = [
        desc.File(
            name="input",
            label="Input",
            description="Input SfMData file.",
            value="",
        ),
        desc.ChoiceParam(
            name="from",
            label="From",
            description="Distortion model to convert from.",
            value="distortion",
            values=["distortion", "undistortion"],
        ),
        desc.ChoiceParam(
            name="to",
            label="To",
            description="Distortion model to convert to.",
            value="undistortion",
            values=["distortion", "undistortion"],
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
            label="Output",
            description="Path to the output SfMData file.",
            value="{nodeCacheFolder}/sfm.usda",
        ),
    ]
