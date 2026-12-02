"""Find the landing pad's ArUco markers in a camera image and estimate where the pad is.

Pure OpenCV and NumPy, no ROS, so it can be tested on its own.

The pad carries two markers with the same centre: a large one for flying
height and a small one inside it, which still fits in the image when the
camera is too close to see the large one whole.

The result is the position of that shared centre in the camera's optical
frame: x to the right in the image, y down in the image, z out of the lens.
All distances are in metres.
"""
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Detection:
    position: np.ndarray      # marker centre in the camera optical frame, metres, shape (3,)
    rvec: np.ndarray          # marker orientation as a Rodrigues vector, shape (3,)
    corners: np.ndarray       # the four marker corners in pixels, shape (4, 2)
    marker_id: int = 0        # which of the pad's markers this came from
    marker_size: float = 1.0  # its side in metres

    @property
    def distance(self):
        return float(np.linalg.norm(self.position))


class PadDetector:
    def __init__(self, marker_size=1.0, marker_id=16, small_marker_size=0.16, small_marker_id=3,
                 dictionary_id=cv2.aruco.DICT_4X4_50, through_shadow=True):
        """Pass small_marker_id=None for a pad with one marker only.

        through_shadow=False reads the image as it comes and nothing more, as the detector
        did before shadows were tried on it.
        """
        self.marker_id = marker_id
        self.through_shadow = through_shadow
        self.doubt = 0.03            # sizes further apart than this share (and 3 pixels) disagree
        self.helped = 0              # detections that needed the shadow taken out first
        # Side length of each marker we accept, in order of preference. The large marker
        # comes first: when both are readable the small one is only a few pixels wide.
        self.sizes = {marker_id: float(marker_size)}
        if small_marker_id is not None:
            self.sizes[small_marker_id] = float(small_marker_size)
        dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
        if hasattr(cv2.aruco, 'ArucoDetector'):                 # OpenCV 4.7 and newer
            parameters = cv2.aruco.DetectorParameters()
        else:                                                   # OpenCV 4.6 and older
            parameters = cv2.aruco.DetectorParameters_create()
        # Sub-pixel corners matter here: the marker is only a few dozen pixels wide
        # from flying height, and without refinement the range reads several percent long.
        parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        if hasattr(cv2.aruco, 'ArucoDetector'):
            self._find = cv2.aruco.ArucoDetector(dictionary, parameters).detectMarkers
        else:
            self._find = lambda image: cv2.aruco.detectMarkers(image, dictionary, parameters=parameters)

    @staticmethod
    def object_points(marker_size):
        """Marker corners in the marker's own frame, in the order ArUco reports them.

        Top-left, top-right, bottom-right, bottom-left.
        """
        h = marker_size / 2.0
        return np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]], dtype=np.float64)

    def read_markers(self, gray):
        """Return {marker id: pixel corners} for every marker of ours that OpenCV reports."""
        corners, ids, _ = self._find(gray)
        if ids is None:
            return {}
        return {int(marker_id): np.asarray(marker_corners, dtype=np.float64).reshape(4, 2)
                for marker_corners, marker_id in zip(corners, ids.ravel()) if int(marker_id) in self.sizes}

    def read_both(self, gray):
        """Return {marker id: pixel corners}, looking for the large marker behind the small one."""
        found = self.read_markers(gray)
        if self.marker_id not in found and found:
            # Only the small marker was reported. Older OpenCV reports both markers of a
            # nested pair, newer OpenCV only the inner one once it can be read, and from
            # a few metres up that one is about ten pixels wide. If the large marker
            # should still fit in the image, paint over the small one and look again.
            small_id, corners = next(iter(found.items()))
            side = np.linalg.norm(corners - np.roll(corners, 1, axis=0), axis=1).mean()
            if side * self.sizes[self.marker_id] / self.sizes[small_id] < 0.9 * min(gray.shape[:2]):
                centre = corners.mean(axis=0)
                cover = np.round(centre + 1.4 * (corners - centre)).astype(np.int32)
                x, y, w, h = cv2.boundingRect(cover)
                white = int(gray[max(y, 0):y + h, max(x, 0):x + w].max())
                found.update(self.read_markers(cv2.fillConvexPoly(gray.copy(), cover, white)))
        return found

    def find_marker(self, gray):
        """Return (marker id, pixel corners) of the best of our markers in view, or None."""
        found = self.read_both(gray)
        if self.marker_id in found and self.through_shadow:
            # Read, but a shadow's edge across the marker can still pull its corners along
            # the edge when they are refined, which hardly moves the centre and changes the
            # apparent size, and so the range, by up to 15%. Now that the marker's size in
            # the image is known, take the uneven light out at that scale and use the
            # corners found in the flattened image when the marker is found there too.
            corners = found[self.marker_id]
            side = np.linalg.norm(corners - np.roll(corners, 1, axis=0), axis=1).mean()
            window = int(max(9, min(0.45 * side, 0.4 * min(gray.shape[:2])))) | 1
            again = self.read_both(self.flatten(gray, window))
            if self.marker_id in again:
                found[self.marker_id] = again[self.marker_id]
            # A shadow thinner than that window, a mast's, is still there and still pulls
            # corners. The image cut into black and white has no shadow left in it at all,
            # but its corners are a little coarser, so it is used as a check: when the size
            # it gives differs by more than a few percent, a thin shadow is the likely
            # reason and its corners are taken.
            cut = self.read_both(self.cut(gray, window))
            if self.marker_id in cut:
                seen = self.side(found[self.marker_id])
                if abs(self.side(cut[self.marker_id]) - seen) > max(self.doubt * seen, 3.0):
                    found[self.marker_id] = cut[self.marker_id]
        if self.marker_id not in found and self.through_shadow:
            # The large marker was not read. A shadow across it is the usual reason: the
            # marker is read by sorting its cells into dark and light halves, and white in
            # shadow falls in the dark half. Take the shadow out and look again, at several
            # scales because the marker's size in the image is not known. Only if that fails
            # is the small marker accepted, which from a few metres up is a poor ruler.
            for flat in self.without_shadow(gray):
                again = self.read_both(flat)
                if self.marker_id in again:
                    self.helped += 1
                    return self.marker_id, again[self.marker_id]
                for marker_id, corners in again.items():
                    found.setdefault(marker_id, corners)
        for marker_id in self.sizes:
            if marker_id in found:
                return marker_id, found[marker_id]
        return None

    @staticmethod
    def flatten(gray, window):
        """The image divided by the brightness white would have at each pixel (see without_shadow)."""
        white = cv2.morphologyEx(gray, cv2.MORPH_CLOSE, np.ones((window, window), np.uint8))
        level = gray.astype(np.float32) / np.maximum(white.astype(np.float32), 8.0)
        return np.clip(220.0 * level, 0.0, 255.0).astype(np.uint8)

    @staticmethod
    def without_shadow(gray, windows=(17, 41, 95), dark=0.17):
        """Yield versions of the image with uneven light taken out, the mildest first.

        The brightness that white would have at each pixel is estimated by a closing: a
        dark feature smaller than the window, which is what a marker's cells are, is filled
        from its surroundings, while a shadow larger than the window keeps its own level and
        its sharp edge. Dividing by that level leaves white equally white on both sides of
        a shadow's edge.

        That cannot help with a shadow thinner than the window, a mast's or the drone's
        arm, which looks like part of the pattern. For those each flattened image is also
        cut into black and white at a low level, `dark` of the local white: black print
        stays under it and white in shadow stays over it as long as the shadow keeps more
        than that share of the light.
        """
        for window in windows:
            yield PadDetector.flatten(gray, window)
        for window in windows:
            yield PadDetector.cut(gray, window, dark)

    @staticmethod
    def cut(gray, window, dark=0.17):
        """The image in black and white only: white wherever more than `dark` of the lit level nearby."""
        white = cv2.morphologyEx(gray, cv2.MORPH_CLOSE, np.ones((window, window), np.uint8))
        wide = cv2.dilate(white, np.ones((window, window), np.uint8))
        return np.where(gray.astype(np.float32) > dark * wide.astype(np.float32), 255, 0).astype(np.uint8)

    @staticmethod
    def side(corners):
        """Mean side of a marker in the image, pixels."""
        return float(np.linalg.norm(corners - np.roll(corners, 1, axis=0), axis=1).mean())

    def find_corners(self, gray):
        """Return the pixel corners of the marker in use, or None."""
        found = self.find_marker(gray)
        return None if found is None else found[1]

    def detect(self, gray, camera_matrix, dist_coeffs=None):
        """Return a Detection of the pad, or None if neither marker is readable."""
        found = self.find_marker(gray)
        if found is None:
            return None
        marker_id, corners = found
        size = self.sizes[marker_id]
        if dist_coeffs is None:
            dist_coeffs = np.zeros(5)
        camera_matrix = np.asarray(camera_matrix, dtype=np.float64).reshape(3, 3)
        dist_coeffs = np.asarray(dist_coeffs, dtype=np.float64)
        # IPPE_SQUARE is the solver meant for a single square marker. It can return
        # NaN when the marker faces the camera exactly, so fall back to the iterative solver.
        for solver in (cv2.SOLVEPNP_IPPE_SQUARE, cv2.SOLVEPNP_ITERATIVE):
            ok, rvec, tvec = cv2.solvePnP(self.object_points(size), corners, camera_matrix,
                                          dist_coeffs, flags=solver)
            if ok and np.all(np.isfinite(tvec)) and np.all(np.isfinite(rvec)):
                break
        else:
            return None
        position = np.asarray(tvec, dtype=np.float64).reshape(3)
        # A flat square seen from nearly straight above fits two tilts almost equally well,
        # and which of them the solver picks can change from one image to the next with a
        # fraction of a pixel in a corner. The two put the centre centimetres apart sideways
        # and hardly differ in range. The centre does not need the tilt: the diagonals of the
        # square cross at it whatever the tilt, so take the direction to it from the image
        # and only the range from the solver.
        centre = self.centre_ray(corners, camera_matrix, dist_coeffs)
        if centre is not None:
            position[:2] = centre * position[2]
        return Detection(position, np.asarray(rvec).reshape(3), corners, marker_id, size)

    @staticmethod
    def centre_ray(corners, camera_matrix, dist_coeffs):
        """Where the square's diagonals cross, as (x/z, y/z) in the camera frame, or None."""
        flat = cv2.undistortPoints(np.asarray(corners, np.float64).reshape(-1, 1, 2), camera_matrix, dist_coeffs)
        a, b, c, d = flat.reshape(4, 2)
        along, across = c - a, d - b
        cross = along[0] * across[1] - along[1] * across[0]
        if abs(cross) < 1e-12:
            return None
        t = ((b[0] - a[0]) * across[1] - (b[1] - a[1]) * across[0]) / cross
        return a + t * along

    def is_mirrored(self, gray):
        """True if the marker is only found in the left-right flipped image.

        A mirrored marker means the texture is applied back to front in the simulator.
        """
        return self.find_corners(gray) is None and self.find_corners(cv2.flip(gray, 1)) is not None
