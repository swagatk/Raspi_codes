#!/usr/bin/env python
"""
Low-latency PiCamera2 image publisher.

Publishes:
  /pirobot/camera             sensor_msgs/Image            (raw bgr8, 160x120)
  /pirobot/camera/compressed  sensor_msgs/CompressedImage  (JPEG, ~3-6 KB/frame)

Speed-ups compared to the previous version:
  * Frame size reduced to 160x120 (4x less data than 320x240).
  * msg.data is filled with array.frombytes() instead of `msg.data = bytes`.
    The latter makes rclpy validate every byte in a Python loop, which
    was the main bottleneck (hundreds of thousands of checks per frame).
  * BEST_EFFORT QoS: a lost/late frame is dropped instead of being
    retransmitted, so the subscriber never stalls waiting for old frames.
  * A JPEG compressed stream is published too. It is ~10x smaller than the
    raw image, which avoids UDP fragmentation/loss over WiFi (the cause of
    the "frozen" frames on a remote subscriber).
  * Frames are captured in a dedicated thread, paced by the camera itself
    (no timer jitter, no blocking of the ROS executor).
  * Removed the useless cv2.waitKey() call (no window on the publisher).
  * Raw/compressed messages are only built when someone is subscribed.
"""
import threading

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import Image, CompressedImage
from picamera2 import Picamera2
from libcamera import Transform

FRAME_WIDTH = 160
FRAME_HEIGHT = 120
FRAME_RATE = 30.0
JPEG_QUALITY = 80


def init_camera(hflip=True, vflip=False):
    picam2 = Picamera2()
    config = picam2.create_video_configuration(
        # Picamera2's "RGB888" stores pixels as [B, G, R] in memory, which is
        # exactly OpenCV's bgr8 layout ("BGR888" would give swapped colours).
        main={"size": (FRAME_WIDTH, FRAME_HEIGHT), "format": "RGB888"},
        transform=Transform(hflip=int(hflip), vflip=int(vflip)),
        buffer_count=4,
        controls={"FrameRate": FRAME_RATE},
    )
    picam2.configure(config)
    picam2.start()
    return picam2


class ImagePublisher(Node):
    def __init__(self, camera):
        super().__init__('image_publisher')
        self.camera = camera

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.raw_pub = self.create_publisher(Image, '/pirobot/camera', qos_profile)
        self.jpeg_pub = self.create_publisher(
            CompressedImage, '/pirobot/camera/compressed', qos_profile)

        self.encode_params = [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY]
        self.frame_count = 0
        self.last_log_time = self.get_clock().now()

        self.running = True
        self.capture_thread = threading.Thread(target=self.capture_loop, daemon=True)
        self.capture_thread.start()
        self.get_logger().info(
            f'Publishing {FRAME_WIDTH}x{FRAME_HEIGHT} @ {FRAME_RATE:.0f} FPS')

    def capture_loop(self):
        while self.running and rclpy.ok():
            # Blocks until the next camera frame is ready -> camera paces the loop
            frame = self.camera.capture_array("main")
            stamp = self.get_clock().now().to_msg()

            if self.raw_pub.get_subscription_count() > 0:
                self.publish_raw(frame, stamp)
            if self.jpeg_pub.get_subscription_count() > 0:
                self.publish_jpeg(frame, stamp)

            self.log_fps()

    def publish_raw(self, frame, stamp):
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = 'camera'
        msg.height = frame.shape[0]
        msg.width = frame.shape[1]
        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = frame.shape[1] * 3
        # Fast path: avoids rclpy's per-byte Python validation
        msg.data.frombytes(frame.tobytes())
        self.raw_pub.publish(msg)

    def publish_jpeg(self, frame, stamp):
        ok, buf = cv2.imencode('.jpg', frame, self.encode_params)
        if not ok:
            return
        msg = CompressedImage()
        msg.header.stamp = stamp
        msg.header.frame_id = 'camera'
        msg.format = 'jpeg'
        msg.data.frombytes(buf.tobytes())
        self.jpeg_pub.publish(msg)

    def log_fps(self):
        self.frame_count += 1
        now = self.get_clock().now()
        elapsed = (now - self.last_log_time).nanoseconds * 1e-9
        if elapsed >= 5.0:
            self.get_logger().info(f'Capture rate: {self.frame_count / elapsed:.1f} FPS')
            self.frame_count = 0
            self.last_log_time = now

    def stop(self):
        self.running = False
        self.capture_thread.join(timeout=1.0)


def main(args=None):
    rclpy.init(args=args)
    # Read the flip parameters before opening the camera
    # e.g. ros2 run pirobot imagepub --ros-args -p vflip:=true -p hflip:=false
    param_node = rclpy.create_node('image_publisher_params')
    hflip = param_node.declare_parameter('hflip', True).value
    vflip = param_node.declare_parameter('vflip', False).value
    param_node.destroy_node()

    camera = init_camera(hflip, vflip)
    image_publisher = ImagePublisher(camera)
    image_publisher.get_logger().info(f'hflip={hflip}, vflip={vflip}')
    try:
        rclpy.spin(image_publisher)
    except (KeyboardInterrupt, SystemExit):
        rclpy.logging.get_logger('image_publisher').info('Quitting. Done!')
    finally:
        image_publisher.stop()
        image_publisher.destroy_node()
        camera.stop()
        camera.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
