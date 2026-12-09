import json
import os
import re
from typing import Callable, List, Optional

from meshroom.core import desc

FIELDS: List[desc.Field] = [
    desc.Field("viewId", "View ID", desc.FieldType.INT),
    desc.Field("path", "Image", desc.FieldType.IMAGE),
    desc.Field("intrinsicId", "Intrinsic ID", desc.FieldType.INT),
    desc.Field("poseId", "Pose ID", desc.FieldType.INT),
    desc.Field("frameId", "Frame ID", desc.FieldType.INT),
    desc.Field("width", "Width", desc.FieldType.INT),
    desc.Field("height", "Height", desc.FieldType.INT),
    # The image metadata, as a JSON object: shown by the metadata panel of the Image Viewer
    desc.Field("metadata", "Metadata", desc.FieldType.STR),
]

RECONSTRUCTED = desc.Field("reconstructed", "Reconstructed", desc.FieldType.BOOL)

_SFM_EXTENSIONS = (".sfm", ".json", ".abc")

# AliceVision's UndefinedIndexT (max uint32): an id that is not set
_UNDEFINED_INDEX = 2 ** 32 - 1

# Same pattern as sfmDataIO::extractNumberFromFileStem (src/aliceVision/sfmDataIO/viewIO.cpp): an optional prefix ending
# with a non digit, the number, and an optional suffix starting with a separator and holding at least one letter
_FRAME_NUMBER = re.compile(r"^(.*\D)?([0-9]+)([\-_\.].*[A-Za-z].*)?$")


def frameIdFromPath(imagePath: str) -> Optional[int]:
    """ Return the frame id CameraInit gives to an image: the number in the stem of its file name.

    Returns:
        None if the stem has no number, or a number that does not fit an AliceVision index.
    """
    stem = os.path.splitext(os.path.basename(imagePath))[0]
    match = _FRAME_NUMBER.search(stem)
    if not match:
        return None
    number = int(match.group(2))
    return number if number < _UNDEFINED_INDEX else None


def sfmDataLoader(sfmFile: str, withReconstructed: bool) -> Optional[Callable[[], desc.BrowsableData]]:
    """ Build a loader providing the views of an SfMData file to the Data Browser.

    Meant to be called from getBrowsableData (main thread): only the existence of the file is checked here,
    the file is read with the AliceVision Python bindings by the returned loader, which runs in a worker thread.

    Args:
        sfmFile: Path of the SfMData file.
        withReconstructed: Whether to add a 'reconstructed' field (the pose of the view is defined).

    Returns:
        None if the file does not exist (e.g. node not computed) or is not an SfMData file (.sfm/.json/.abc),
        else a loader returning the BrowsableData with one record per view.
    """
    if not sfmFile or not os.path.isfile(sfmFile) or os.path.splitext(sfmFile)[-1].lower() not in _SFM_EXTENSIONS:
        return None

    def load() -> desc.BrowsableData:
        # imported here: the node descriptor files must not depend on pyalicevision at import time
        from pyalicevision import sfmData, sfmDataIO

        data = sfmData.SfMData()
        partsToLoad = sfmDataIO.VIEWS | sfmDataIO.EXTRINSICS if withReconstructed else sfmDataIO.VIEWS
        if not sfmDataIO.load(data, sfmFile, partsToLoad):
            raise RuntimeError(f"Cannot load the SfMData file: {sfmFile}")
        fields = FIELDS + [RECONSTRUCTED] if withReconstructed else list(FIELDS)
        records = []
        for view in data.getViews().values():
            image = view.getImage()
            record = {"path": image.getImagePath(), "width": image.getWidth(), "height": image.getHeight(),
                      "metadata": json.dumps(dict(image.getMetadata()))}
            for name, value in (("viewId", view.getViewId()), ("intrinsicId", view.getIntrinsicId()),
                                ("poseId", view.getPoseId()), ("frameId", view.getFrameId())):
                if value != _UNDEFINED_INDEX:
                    record[name] = value
            if withReconstructed:
                record["reconstructed"] = bool(data.isPoseDefined(view))
            records.append(record)
        return desc.BrowsableData(fields, records, key="viewId")

    return load
