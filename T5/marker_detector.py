"""Shared OpenCV detector for raw and compressed Go1 camera frames."""

import cv2

MAX_FRAME_AGE_NS = 200_000_000


def frame_is_fresh(stamp_ns, now_ns):
    return stamp_ns > 0 and -20_000_000 <= now_ns - stamp_ns <= MAX_FRAME_AGE_NS


def create_marker_detector(dictionary_name='DICT_4X4_50'):
    aruco = cv2.aruco
    dictionary_id = getattr(aruco, dictionary_name, None)
    if not dictionary_name.startswith('DICT_') or not isinstance(dictionary_id, int):
        raise ValueError(f'Unsupported ArUco dictionary: {dictionary_name}')
    dictionary = aruco.getPredefinedDictionary(dictionary_id)
    detector_type = getattr(aruco, 'ArucoDetector', None)
    if detector_type is not None:
        parameters = aruco.DetectorParameters()
    else:
        parameters = aruco.DetectorParameters_create()

    # Two threshold passes cover small and large projected markers.
    parameters.adaptiveThreshWinSizeMin = 5
    parameters.adaptiveThreshWinSizeMax = 19
    parameters.adaptiveThreshWinSizeStep = 14
    parameters.minDistanceToBorder = 1
    # Read the inner four pixels per cell after correcting perspective.
    parameters.perspectiveRemovePixelPerCell = 6
    parameters.perspectiveRemoveIgnoredMarginPerCell = 0.20

    if detector_type is not None:
        return detector_type(dictionary, parameters).detectMarkers
    return lambda gray: aruco.detectMarkers(gray, dictionary, parameters=parameters)
