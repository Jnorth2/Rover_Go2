"""ArUco markers: id, corners and pose, for old (4.6) and new (4.7+) OpenCV."""
import cv2
import numpy as np


class Aruco:
    def __init__(self, dictionary='DICT_4X4_50', size=0.20):
        """size: side of the black square in metres."""
        self.size = size
        self._dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
        if hasattr(cv2.aruco, 'ArucoDetector'):
            params = cv2.aruco.DetectorParameters()
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self._detector = cv2.aruco.ArucoDetector(self._dict, params)
        else:
            self._params = cv2.aruco.DetectorParameters_create()
            self._params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self._detector = None
        h = size / 2       # marker corners in its own frame: top-left, top-right, bottom-right, bottom-left
        self._model = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)

    def detect(self, gray, K=None, dist=None):
        """[(id, corners 4x2, position in the camera's optical frame or None)]."""
        if self._detector is not None:
            corners, ids, _ = self._detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self._dict, parameters=self._params)
        found = []
        for c, i in zip(corners, ids.reshape(-1) if ids is not None else []):
            c = c.reshape(4, 2)
            position = None
            if K is not None:
                ok, _, t = cv2.solvePnP(self._model, c, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if ok and t[2, 0] > 0:
                    position = t.reshape(3)
            found.append((int(i), c, position))
        return found
