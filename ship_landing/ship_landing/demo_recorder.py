"""Record the demo video from the camera that travels with the boat.

    ros2 run ship_landing demo_recorder --ros-args -p use_sim_time:=true -p output:=results/demo

Start the simulator with demo:=true first (that is what turns the camera on), start
this, then fly. Stop it with Ctrl+C, or let it stop by itself: it ends 8 s after the
last frame arrives, which is when the simulator is shut down.

It writes
    <output>/chase.mp4    the view from the boat's quarter, nothing drawn on it
    <output>/frames.csv   the simulation time of every frame, by which the video is cut afterwards

Frames are placed by their simulation time, so the video plays at true speed however
slowly the simulator ran. tools/make_demo.py then cuts the video to the flight and
makes the GIF. With -p inset:=true the drone's own camera view is drawn in a corner.
"""
import csv
import time
from pathlib import Path

import cv2
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image

from ship_landing.demo_video import FrameClock, add_inset
from ship_landing.marker_detector import decode_image


class DemoRecorder(Node):
    def __init__(self):
        super().__init__('demo_recorder')
        chase_topic = self.declare_parameter('image_topic', '/ship/chase_camera').value
        inset_topic = self.declare_parameter('inset_topic', '/landing_pad/debug_image').value
        self.fps = float(self.declare_parameter('fps', 15.0).value)       # the camera's own rate
        self.use_inset = bool(self.declare_parameter('inset', False).value)
        self.output = Path(self.declare_parameter('output', 'results/demo').value)
        self.output.mkdir(parents=True, exist_ok=True)
        self.clock_ = FrameClock(self.fps)
        self.writer = None
        self.video_path = None
        self.inset = None
        self.frames = 0
        self.received = 0
        self.longest_hole = 0.0
        self.repeats = 0
        self.last_stamp = None
        self.last_arrival = None
        self.stamps = open(self.output / 'frames.csv', 'w', newline='')
        self.stamp_writer = csv.writer(self.stamps)
        self.stamp_writer.writerow(['frame', 'time'])
        # Reliable and with a long queue: this node is slower than the camera now and then, and
        # with the usual sensor setting (best effort, 5 deep) the frames it was late for were
        # dropped, which showed as stutter in the first recordings.
        self.create_subscription(Image, chase_topic, self.on_frame,
                                 QoSProfile(depth=60, reliability=ReliabilityPolicy.RELIABLE))
        if self.use_inset:
            self.create_subscription(Image, inset_topic, self.on_inset, qos_profile_sensor_data)
        self.create_timer(1.0, self.watch, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            f'Recording {chase_topic} to {self.output}/chase.mp4 at {self.fps:.0f} frames per second of '
            'simulation time. Waiting for the first frame; if none comes, the simulator was not started with demo:=true.')

    def open_writer(self, width, height):
        for name, code in (('chase.mp4', 'mp4v'), ('chase.avi', 'MJPG')):
            path = self.output / name
            writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*code), self.fps, (width, height))
            if writer.isOpened():
                self.video_path = path
                self.get_logger().info(f'First frame, {width} x {height}. Writing {path}')
                return writer
            self.get_logger().warning(f'This OpenCV cannot write {name}; trying another format')
        raise RuntimeError('OpenCV could not open a video file for writing')

    def on_inset(self, msg):
        try:
            self.inset = decode_image(msg)[1]
        except ValueError:
            self.inset = None

    def on_frame(self, msg):
        try:
            frame = decode_image(msg)[1]
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=5.0)
            return
        self.last_arrival = time.monotonic()
        self.received += 1
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_stamp is not None:
            self.longest_hole = max(self.longest_hole, stamp - self.last_stamp)
        self.last_stamp = stamp
        copies = self.clock_.copies(stamp)
        if copies == 0:
            return
        if self.writer is None:
            self.writer = self.open_writer(frame.shape[1], frame.shape[0])
        if self.use_inset:
            add_inset(frame, self.inset)
        self.repeats += copies - 1
        for _ in range(copies):
            self.writer.write(frame)
            self.stamp_writer.writerow([self.frames, f'{stamp:.3f}'])
            self.frames += 1
        if self.frames % int(self.fps * 10) < copies:
            self.get_logger().info(f'{self.frames / self.fps:.0f} s recorded ({self.received} frames received)')

    def watch(self):
        """Stop when the simulator has stopped sending frames."""
        if self.last_arrival is not None and time.monotonic() - self.last_arrival > 8.0:
            self.get_logger().info('No frame for 8 s; the simulator has stopped. Finishing the video.')
            raise SystemExit

    def close(self):
        if self.writer is not None:
            self.writer.release()
            self.writer = None
        if not self.stamps.closed:
            self.stamps.close()
        if self.video_path:
            self.get_logger().info(
                f'{self.frames / self.fps:.1f} s of video in {self.video_path}. {self.repeats} of {self.frames} frames '
                f'repeat the one before because the camera\'s frame did not arrive; the longest hole was '
                f'{self.longest_hole:.2f} s (smooth is {1.0 / self.fps:.2f} s)')
        else:
            self.get_logger().warning('No frame arrived, so there is no video')


def main(args=None):
    rclpy.init(args=args)
    node = DemoRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
