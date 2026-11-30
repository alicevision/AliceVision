__version__ = "2.2"

from meshroom.core import desc
from meshroom.core.utils import VERBOSE_LEVEL


class ImageMatchingMultiSfM(desc.AVCommandLineNode):
    """
The goal of this node is to select the image pairs to match in the context of an SfM augmentation.
The ambition is to find the images that are looking to the same areas of the scene.
Thanks to this node, the FeatureMatching node will only compute the matches between the selected image pairs.

## Online
[https://alicevision.org/#photogrammetry/image_matching](https://alicevision.org/#photogrammetry/image_matching)
"""

    commandLine = "aliceVision_imageMatching {allParams}"
    # use both SfM inputs to define Node's size
    size = desc.MultiDynamicNodeSize(["input", "inputB"])

    category = "Sparse Reconstruction/Image Pairing"
    inputs = [
        desc.File(
            name="input",
            label="Input A",
            description="First input SfMData file.",
            value="",
        ),
        desc.File(
            name="inputB",
            label="Input B",
            description="Second input SfMData file.",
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
            enabled=lambda node: node.method.value not in ("Exhaustive", "Sequential", "KeyframesWindow"),
        ),
        desc.ChoiceParam(
            name="method",
            label="Method",
            description="Method used to select the image pairs to match:\n"
                        " - VocabularyTree:  It uses image retrieval techniques to find images that share some content "
                        "without the cost of resolving all \n"
                        "feature matches in details. Each image is represented in a compact image descriptor which "
                        "allows to compute the distance between all \n"
                        "images descriptors very efficiently. If your scene contains less than 'Voc Tree: Minimal "
                        "Number of Images', all image pairs will be selected.\n"
                        " - SequentialAndVocabularyTree:  Combines sequential approach with VocTree to enable "
                        "connections between keyframes at different times.\n"
                        " - Exhaustive: Export all image pairs.\n"
                        " - Frustum: If images have known poses, computes the intersection between cameras frustums "
                        "to create the list of image pairs.\n"
                        " - FrustumOrVocabularyTree: If images have known poses, use frustum intersection. Otherwise, "
                        "use VocabularyTree.\n"
                        " - KeyframesWindow: Input A contains all the views and Input B the keyframes. Views are sorted "
                        "by frameId (which must be unique) and each view is matched with all the views on each side \n"
                        "up to and including the 'Nb Keyframes'-th keyframe.\n",
            value="SequentialAndVocabularyTree",
            values=["VocabularyTree", "SequentialAndVocabularyTree", "Exhaustive", "Frustum", "KeyframesWindow"],
        ),
        desc.File(
            name="tree",
            label="Voc Tree: Tree",
            description="Input name for the vocabulary tree file.",
            value="${ALICEVISION_VOCTREE}",
            invalidate=False,
            enabled=lambda node: "VocabularyTree" in node.method.value,
        ),
        desc.File(
            name="weights",
            label="Voc Tree: Weights",
            description="Input name for the weight file.\n"
                        "If not provided, the weights will be computed on the database built with the provided set.",
            value="",
            advanced=True,
            enabled=lambda node: "VocabularyTree" in node.method.value,
        ),
        desc.ChoiceParam(
            name="matchingMode",
            label="Matching Mode",
            description="The mode to combine image matching between the input SfMData A and B:\n"
                        "- 'a/a+a/b' for A with A + A with B.\n"
                        "- 'a/ab' for A with A and B.\n"
                        "- 'a/b' for A with B.",
            value="a/a+a/b",
            values=["a/a+a/b","a/ab", "a/b"],
            enabled=lambda node: node.method.value != "KeyframesWindow",
        ),
        desc.BoolParam(
            name="removeDuplicates",
            label="Remove duplicates",
            description="If enabled, views that belong to both A and B will be ignored in A.",
            value=True,
            advanced=True,
            enabled=lambda node: node.method.value != "KeyframesWindow",
        ),
        desc.IntParam(
            name="minNbImages",
            label="Voc Tree: Minimum Number Of Images",
            description="Minimum number of images to use the vocabulary tree.\n"
                        "If we have less features than this threshold, we will compute all the matching combinations.",
            value=200,
            range=(0, 500, 1),
            advanced=True,
            enabled=lambda node: "VocabularyTree" in node.method.value,
        ),
        desc.IntParam(
            name="maxDescriptors",
            label="Voc Tree: Max Descriptors",
            description="Limit the number of descriptors you load per image. 0 means no limit.",
            value=500,
            range=(0, 100000, 1),
            advanced=True,
            enabled=lambda node: "VocabularyTree" in node.method.value,
        ),
        desc.IntParam(
            name="nbMatches",
            label="Voc Tree: Nb Matches",
            description="The number of matches to retrieve for each image. (If 0, it will retrieve all the matches).",
            value=40,
            range=(0, 1000, 1),
            advanced=True,
            enabled=lambda node: "VocabularyTree" in node.method.value,
        ),
        desc.IntParam(
            name="nbNeighbors",
            label="Sequential: Nb Neighbors",
            description="The number of neighbors to retrieve for each image. (If 0, it will retrieve all the neighbors).",
            value=5,
            range=(0, 1000, 1),
            advanced=True,
            enabled=lambda node: "Sequential" in node.method.value,
        ),
        desc.IntParam(
            name="nbKeyframes",
            label="Keyframes Window: Nb Keyframes",
            description="Number of keyframes to reach on each side of a view (inclusive).\n"
                        "Each view is matched with all the views until this keyframe.",
            value=1,
            range=(1, 100, 1),
            enabled=lambda node: node.method.value == "KeyframesWindow",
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
            label="List File",
            description="Filepath to the output file with the list of selected image pairs.",
            value="{nodeCacheFolder}/imageMatches.txt",
        ),
        desc.File(
            name="outputCombinedSfM",
            label="Combined SfM",
            description="Path for the combined SfMData file.",
            value="{nodeCacheFolder}/combineSfM.sfm",
        ),
    ]
