"""A less than perfect camera: what a real one does to the image before the detector sees it.

The simulator's camera is ideal. Every frame is sharp, evenly exposed, free of noise
and arrives at once. This module spoils an image the way a small real camera would:

    noise      grain on every pixel, more in poor light
    blur       a lens slightly out of focus
    smear      motion blur, a streak of a few pixels in a direction that changes from
               frame to frame, as the drone shakes and moves during the exposure
    exposure   the picture getting brighter and darker over some seconds, as an
               automatic exposure hunts
    drop       frames that never arrive
    delay      frames that arrive late, still carrying the time they were taken

It is applied inside the detector node, to the image as received, so everything after
it (detection, tilt correction, tracking, landing) runs on the spoiled image. It is a
picture-level imitation, not optics: there is no rolling shutter, no lens distortion,
no glare off the water and no shadow. The levels are named, and what they do to the
detector is measured in test/test_camera_faults.py.
"""
import math
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class CameraFaults:
    noise: float = 0.0           # grey levels of 255, standard deviation
    blur: float = 0.0            # pixels, standard deviation of the defocus
    smear: float = 0.0           # pixels, the longest motion streak
    exposure: float = 0.0        # how far the brightness swings, as a fraction
    drop: float = 0.0            # share of frames lost
    delay: float = 0.0           # s between a frame being taken and the detector seeing it

    def lost(self, rng):
        return self.drop > 0.0 and rng.random() < self.drop

    def apply(self, image, rng, time=0.0):
        """Return the spoiled copy of `image` (grey or colour, 8 bits) taken at `time` seconds."""
        out = image.astype(np.float32)
        if self.exposure > 0.0:
            # Two slow swings that do not line up, so the brightness never settles into a rhythm.
            swing = 0.6 * math.sin(2.0 * math.pi * time / 9.0) + 0.4 * math.sin(2.0 * math.pi * time / 3.7 + 1.0)
            out = out * (1.0 + self.exposure * swing) + 20.0 * self.exposure * swing
        if self.blur > 0.0:
            out = cv2.GaussianBlur(out, (0, 0), self.blur)
        if self.smear > 0.0:
            length = rng.uniform(0.0, self.smear)
            if length >= 1.0:
                out = cv2.filter2D(out, -1, streak(length, rng.uniform(0.0, math.pi)))
        if self.noise > 0.0:
            grain = rng.normal(0.0, self.noise, out.shape[:2]).astype(np.float32)
            out = out + (grain if out.ndim == 2 else grain[:, :, None])
        return np.clip(out, 0.0, 255.0).astype(np.uint8)


def streak(length, angle):
    """A kernel that smears an image along a line `length` pixels long at `angle`."""
    size = int(math.ceil(length)) | 1
    kernel = np.zeros((size, size), np.float32)
    centre = size // 2
    dx, dy = 0.5 * length * math.cos(angle), 0.5 * length * math.sin(angle)
    cv2.line(kernel, (int(round(centre - dx)), int(round(centre - dy))),
             (int(round(centre + dx)), int(round(centre + dy))), 1.0, 1)
    return kernel / kernel.sum()


# clean: the simulator's camera as it is.
# mild:  a decent small camera in daylight.
# harsh: a poor one in poor conditions; chosen to make the detector lose a real share of
#        frames at the height the landing starts from without blinding it.
LEVELS = {
    'clean': CameraFaults(),
    'mild': CameraFaults(noise=4.0, blur=0.6, smear=2.5, exposure=0.15, drop=0.02, delay=0.05),
    'harsh': CameraFaults(noise=10.0, blur=1.0, smear=5.0, exposure=0.35, drop=0.10, delay=0.15),
}
