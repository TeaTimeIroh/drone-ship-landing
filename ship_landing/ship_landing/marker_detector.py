"""Detect the landing pad in the drone's camera image and publish where it is.

    ros2 run ship_landing marker_detector --ros-args -p use_sim_time:=true

Publishes:
    landing_pad/pose         geometry_msgs/PoseStamped  marker centre in the camera optical frame
                                                        (x right in the image, y down, z out of the lens)
    landing_pad/debug_image  sensor_msgs/Image          camera image with the detection drawn on it

With -p camera:=mild or -p camera:=harsh the image is first spoiled the way a real camera
would spoil it (noise, blur, smear, changing exposure, lost and late frames; see
camera_faults.py). The debug image then shows what the detector was given.
"""
import os
from collections import deque

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from ship_landing.camera_faults import LEVELS
from ship_landing.pad_detection import PadDetector

# Bytes per pixel and conversion to grey / BGR for the encodings Gazebo can produce.
ENCODINGS = {
    'rgb8': (3, cv2.COLOR_RGB2GRAY, cv2.COLOR_RGB2BGR),
    'bgr8': (3, cv2.COLOR_BGR2GRAY, None),
    'rgba8': (4, cv2.COLOR_RGBA2GRAY, cv2.COLOR_RGBA2BGR),
    'bgra8': (4, cv2.COLOR_BGRA2GRAY, cv2.COLOR_BGRA2BGR),
    'mono8': (1, None, cv2.COLOR_GRAY2BGR),
}
LOG_EVERY_FRAMES = 20


def decode_image(msg):
    """Convert a sensor_msgs/Image to (grey, bgr) NumPy arrays without cv_bridge."""
    if msg.encoding not in ENCODINGS:
        raise ValueError(f'unsupported image encoding {msg.encoding!r}')
    channels, to_gray, to_bgr = ENCODINGS[msg.encoding]
    rows = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)
    pixels = rows[:, :msg.width * channels].reshape(msg.height, msg.width, channels)
    if channels == 1:
        pixels = pixels[:, :, 0]
    gray = pixels if to_gray is None else cv2.cvtColor(pixels, to_gray)
    bgr = pixels.copy() if to_bgr is None else cv2.cvtColor(pixels, to_bgr)
    return gray, bgr


def rvec_to_quaternion(rvec):
    """Rodrigues rotation vector to quaternion (x, y, z, w)."""
    angle = float(np.linalg.norm(rvec))
    if angle < 1e-9:
        return 0.0, 0.0, 0.0, 1.0
    axis = np.asarray(rvec, dtype=float) / angle
    s = np.sin(angle / 2.0)
    return float(axis[0] * s), float(axis[1] * s), float(axis[2] * s), float(np.cos(angle / 2.0))


class MarkerDetector(Node):
    def __init__(self):
        super().__init__('marker_detector')
        image_topic = self.declare_parameter('image_topic', '/camera/image').value
        info_topic = self.declare_parameter('camera_info_topic', '/camera/camera_info').value
        marker_size = self.declare_parameter('marker_size', 1.0).value
        marker_id = self.declare_parameter('marker_id', 16).value
        small_size = self.declare_parameter('small_marker_size', 0.16).value
        small_id = self.declare_parameter('small_marker_id', 3).value      # -1: the pad has one marker only
        self.publish_debug = self.declare_parameter('publish_debug_image', True).value
        camera = self.declare_parameter('camera', 'clean').value
        if camera not in LEVELS:
            raise ValueError(f'camera must be one of {list(LEVELS)}, not {camera!r}')
        self.faults = LEVELS[camera]
        self.rng = np.random.default_rng(int(self.declare_parameter('camera_seed', 1).value))
        self.late = deque(maxlen=60)     # frames waiting out the camera's delay
        # False: read each image as it comes and do not look through shadows (before step 7b).
        through_shadow = bool(self.declare_parameter('through_shadow', True).value)
        # Keep one camera image every so many seconds in this folder, to look at afterwards.
        self.frames_dir = str(self.declare_parameter('frames_dir', '').value)
        self.frames_every = float(self.declare_parameter('frames_every', 2.0).value)
        self.frame_kept = None
        if self.frames_dir:
            os.makedirs(self.frames_dir, exist_ok=True)
        self.lost = 0

        self.detector = PadDetector(
            marker_size=float(marker_size), marker_id=int(marker_id),
            small_marker_size=float(small_size), small_marker_id=int(small_id) if int(small_id) >= 0 else None,
            through_shadow=through_shadow)
        self.recent_helped = 0           # recent detections that needed the shadow taken out
        self.recent_small = 0            # recent detections that came from the small marker
        self.camera_matrix = None
        self.dist_coeffs = None
        self.frames = 0
        self.hits = 0
        self.recent_hits = 0
        self.last = None
        self.warned_mirrored = False

        self.pose_pub = self.create_publisher(PoseStamped, 'landing_pad/pose', 10)
        self.debug_pub = self.create_publisher(Image, 'landing_pad/debug_image', 1)
        self.create_subscription(CameraInfo, info_topic, self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, image_topic, self.on_image, qos_profile_sensor_data)
        self.get_logger().info(
            f'Looking for marker {marker_id} ({marker_size} m) and, close up, marker {small_id} '
            f'({small_size} m) in {image_topic}, OpenCV {cv2.__version__}')
        if camera != 'clean':
            self.create_timer(0.01, self.release_late)
            f = self.faults
            self.get_logger().info(
                f'Camera: {camera}. Noise {f.noise:.0f} of 255, blur {f.blur:.1f} px, smear up to {f.smear:.1f} px, '
                f'exposure swinging {100 * f.exposure:.0f}%, {100 * f.drop:.0f}% of frames lost, '
                f'every frame {1000 * f.delay:.0f} ms late')

    def on_info(self, msg):
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.dist_coeffs = np.array(msg.d, dtype=np.float64) if len(msg.d) else np.zeros(5)
            self.get_logger().info(
                f'Camera calibration received: {msg.width}x{msg.height}, '
                f'focal length {self.camera_matrix[0, 0]:.1f} px')

    def on_image(self, msg):
        if self.faults.lost(self.rng):
            self.lost += 1
            return
        if self.faults.delay > 0.0:
            self.late.append(msg)       # release_late hands it on when its delay has passed
        else:
            self.process(msg)

    def release_late(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        while self.late:
            stamp = self.late[0].header.stamp
            if now - (stamp.sec + stamp.nanosec * 1e-9) < self.faults.delay:
                break
            self.process(self.late.popleft())

    def process(self, msg):
        if self.camera_matrix is None:
            return                      # cannot turn pixels into metres yet
        try:
            gray, bgr = decode_image(msg)
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=5.0)
            return
        if self.faults is not LEVELS['clean']:
            stamp = msg.header.stamp
            bgr = self.faults.apply(bgr, self.rng, stamp.sec + stamp.nanosec * 1e-9)
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)

        helped = self.detector.helped
        detection = self.detector.detect(gray, self.camera_matrix, self.dist_coeffs)
        self.recent_helped += self.detector.helped - helped
        self.keep_frame(msg, gray, detection)
        self.frames += 1
        if detection is not None:
            self.hits += 1
            self.recent_hits += 1
            self.recent_small += detection.marker_id != self.detector.marker_id
            self.last = detection
            self.publish_pose(msg, detection)
        elif not self.warned_mirrored and self.detector.is_mirrored(gray):
            self.warned_mirrored = True
            self.get_logger().error(
                'The marker is only readable when the image is flipped: its texture is '
                'mirrored in the simulator and needs flipping in tools/make_marker.py')

        if self.publish_debug:
            self.publish_debug_image(msg, bgr, detection)
        if self.frames % LOG_EVERY_FRAMES == 0:
            self.report()

    def keep_frame(self, msg, gray, detection):
        """Save the image the detector saw, named by its time and whether the marker was found."""
        if not self.frames_dir:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.frame_kept is not None and stamp - self.frame_kept < self.frames_every:
            return
        self.frame_kept = stamp
        found = 'none' if detection is None else f'{detection.position[2]:.1f}m'
        cv2.imwrite(os.path.join(self.frames_dir, f'{stamp:08.1f}_{found}.png'), gray)

    def publish_pose(self, image_msg, detection):
        pose = PoseStamped()
        pose.header.stamp = image_msg.header.stamp
        pose.header.frame_id = 'camera_optical'
        x, y, z = (float(v) for v in detection.position)
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x, y, z
        qx, qy, qz, qw = rvec_to_quaternion(detection.rvec)
        pose.pose.orientation.x, pose.pose.orientation.y = qx, qy
        pose.pose.orientation.z, pose.pose.orientation.w = qz, qw
        self.pose_pub.publish(pose)

    def publish_debug_image(self, image_msg, bgr, detection):
        if detection is not None:
            outline = detection.corners.astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(bgr, [outline], True, (0, 255, 0), 2)
            centre = tuple(int(v) for v in detection.corners.mean(axis=0))
            cv2.drawMarker(bgr, centre, (0, 0, 255), cv2.MARKER_CROSS, 12, 2)
            x, y, z = detection.position
            which = 'large' if detection.marker_id == self.detector.marker_id else 'small'
            cv2.putText(bgr, f'{which}  x {x:+.2f}  y {y:+.2f}  z {z:.2f} m', (8, 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
        else:
            cv2.putText(bgr, 'no marker', (8, 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1, cv2.LINE_AA)
        out = Image()
        out.header = image_msg.header
        out.height, out.width = bgr.shape[:2]
        out.encoding = 'bgr8'
        out.is_bigendian = 0
        out.step = out.width * 3
        out.data = bgr.tobytes()
        self.debug_pub.publish(out)

    def report(self):
        recent, self.recent_hits = self.recent_hits, 0
        small, self.recent_small = self.recent_small, 0
        helped, self.recent_helped = self.recent_helped, 0
        if self.last is None:
            self.get_logger().info(f'{self.frames} frames, marker not seen yet')
        elif recent == 0:
            self.get_logger().info(
                f'marker not visible in the last {LOG_EVERY_FRAMES} frames '
                f'(seen in {self.hits} of {self.frames} so far)')
        else:
            x, y, z = self.last.position
            self.get_logger().info(
                f'seen in {recent}/{LOG_EVERY_FRAMES} recent frames, {small} of them by the small marker, '
                f'{helped} only after taking a shadow out | right {x:+.2f} m, '
                f'down-image {y:+.2f} m, range along lens {z:.2f} m, sideways offset {np.hypot(x, y):.2f} m')


def main():
    rclpy.init()
    node = MarkerDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
