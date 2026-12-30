__version__ = "1.0"

from meshroom.core import desc
from meshroom.core.utils import DESCRIBER_TYPES, VERBOSE_LEVEL


class FocalLengthEstimating(desc.AVCommandLineNode):
    """
Estimate the focal length of the cameras from the matches between their images.

The focal length is found without 3D reconstruction, from the fundamental matrices computed by GeometricFilterEstimating
and from their matches. All the images which share an intrinsic are used together. The camera can rotate without moving,
and the parallax can be low: the same estimation is valid for all these motions. The first radial distortion coefficient
can be estimated at the same time.

The camera must rotate between the images: there is no information on the focal length in a pure translation.
An intrinsic is not modified if its focal length can't be estimated reliably. The reason is written in the log.

The distortion of an anamorphic lens can't be estimated: it must be known, for example from a lens grid.

Only the pinhole cameras are supported. The locked and the calibrated intrinsics are not modified.
"""

    commandLine = "aliceVision_focalLengthEstimating {allParams}"
    size = desc.DynamicNodeSize("input")
    cpu = desc.Level.INTENSIVE
    ram = desc.Level.NORMAL

    category = "Sparse Reconstruction/Structure from Motion"
    inputs = [
        desc.File(
            name="input",
            label="SfMData",
            description="Input SfMData file.",
            value="",
        ),
        desc.ListAttribute(
            elementDesc=desc.File(
                name="featuresFolder",
                label="Features Folder",
                description="Folder containing some extracted features and descriptors.",
                value="",
            ),
            name="featuresFolders",
            label="Features Folders",
            description="Folder(s) containing the extracted features and descriptors.",
            exposed=True,
        ),
        desc.ListAttribute(
            elementDesc=desc.File(
                name="matchesFolder",
                label="Matches Folder",
                description="Folder containing some matches.",
                value="",
            ),
            name="matchesFolders",
            label="Matches Folders",
            description="Folder(s) in which the matches given to GeometricFilterEstimating are stored.",
            exposed=True,
        ),
        desc.File(
            name="filters",
            label="Filters Folder",
            description="Folder containing the fundamental matrices computed by GeometricFilterEstimating.",
            value="",
            exposed=True,
        ),
        desc.ChoiceParam(
            name="describerTypes",
            label="Describer Types",
            description="Describer types used to describe an image.",
            values=DESCRIBER_TYPES,
            value=["dspsift"],
            exclusive=False,
            joinChar=",",
            exposed=True,
        ),
        desc.BoolParam(
            name="estimateDistortion",
            label="Estimate Distortion",
            description="Estimate the first radial distortion coefficient with the focal length.\n"
                        "A distortion which is neither known nor estimated makes the focal length wrong.\n"
                        "This option is ignored for the intrinsics which already have a distortion.",
            value=True,
        ),
        desc.FloatParam(
            name="maxUncertainty",
            label="Max Uncertainty",
            description="An intrinsic is not modified if the standard deviation of its focal length, relative to the focal length, is greater.",
            value=0.05,
            range=(0.001, 1.0, 0.001),
        ),
        desc.FloatParam(
            name="maxError",
            label="Max Error",
            description="Maximum epipolar error (in pixels) of the matches used by the estimation.",
            value=4.0,
            range=(0.1, 20.0, 0.1),
            advanced=True,
        ),
        desc.IntParam(
            name="maxPairs",
            label="Max Pairs",
            description="Maximum number of pairs of images used for each intrinsic.",
            value=500,
            range=(1, 5000, 1),
            advanced=True,
        ),
        desc.IntParam(
            name="randomSeed",
            label="Random Seed",
            description="This seed value will generate a sequence using a linear random generator.\n"
                        "Set -1 to use a random seed.",
            value=5489,
            range=(-1, 10000, 1),
            advanced=True,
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
            description="Output SfMData file, with the estimated intrinsics.",
            value="{nodeCacheFolder}/sfm.sfm",
        ),
    ]
