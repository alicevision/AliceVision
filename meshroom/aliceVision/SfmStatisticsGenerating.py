__version__ = "1.0"

from meshroom.core import desc
from meshroom.core.utils import VERBOSE_LEVEL


class SfmStatisticsGenerating(desc.AVCommandLineNode):
    """
Generate per-view statistics of an SfMData scene in a json file.

For each view, the file gives its frameId, the number of landmarks it observes and the reprojection error
of these observations (in pixels): the mean, and the residuals under which lie 15.87% / 84.13% (+/- 1 sigma)
and 0.135% / 99.865% (+/- 3 sigma) of the observations.

The same statistics are also stored as curves along the frames, displayed in the Curve Editor when the node
is double-clicked: the reprojection error with its quantiles as envelopes, the number of observed landmarks,
and whether each view is reconstructed.
"""

    commandLine = "aliceVision_sfmStatisticsGenerating {allParams}"
    size = desc.DynamicNodeSize("input")

    category = "Utils"
    inputs = [
        desc.File(
            name="input",
            label="SfMData",
            description="Input SfMData file.",
            value="",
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
            label="Statistics",
            description="Path to the output json file with per-view statistics: frameId, number of observed landmarks\n"
                        "and reprojection error: mean, and the residuals under which lie 15.87% / 84.13% (+/- 1 sigma)\n"
                        "and 0.135% / 99.865% (+/- 3 sigma) of the observations.\n"
                        "Displayed along the frames in the Curve Editor.",
            value="{nodeCacheFolder}/statistics.json",
            semantic="curves",
        ),
    ]
