#!/usr/bin/env python
"""
Low-latency image subscriber.

By default it subscribes to the JPEG stream /pirobot/camera/compressed
(much smaller messages -> smooth over WiFi). To use the raw stream instead:

    ros2 run pirobot imagesub --ros-args -p use_compressed:=false
"""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import Image, CompressedImage


def imgmsg_to_cv2(img_msg):
    """Zero-copy conversion of a bgr8 sensor_msgs/Image to a numpy array."""
    buf = np.frombuffer(img_msg.data, dtype=np.uint8)
    # Honour the row stride in case the publisher padded the rows
    img = buf.reshape(img_msg.height, img_msg.step)[:, :img_msg.width * 3]
    return img.reshape(img_msg.height, img_msg.width, 3)


def compressed_to_cv2(msg):
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    return cv2.imdecode(buf, cv2.IMREAD_COLOR)


class ImageSubscriber(Node):
    def __init__(self):
        super().__init__('image_subscriber')
        self.use_compressed = self.declare_parameter('use_compressed', True).value

        # BEST_EFFORT + depth 1: always show the newest frame, never queue old ones
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        if self.use_compressed:
            self.subscription = self.create_subscription(
                CompressedImage, '/pirobot/camera/compressed',
                self.compressed_callback, qos_profile)
        else:
            self.subscription = self.create_subscription(
                Image, '/pirobot/camera', self.raw_callback, qos_profile)

        cv2.namedWindow('Subscriber', cv2.WINDOW_NORMAL)
        self.frame_count = 0
        self.last_log_time = self.get_clock().now()
        self.get_logger().info(
            f"Subscribed to {'compressed' if self.use_compressed else 'raw'} stream")

    def raw_callback(self, msg):
        if msg.encoding != 'bgr8':
            self.get_logger().error(f"Unsupported encoding '{msg.encoding}', expected 'bgr8'")
            return
        self.show(imgmsg_to_cv2(msg))

    def compressed_callback(self, msg):
        img = compressed_to_cv2(msg)
        if img is not None:
            self.show(img)

    def show(self, img):
        cv2.imshow('Subscriber', img)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            raise SystemExit

        self.frame_count += 1
        now = self.get_clock().now()
        elapsed = (now - self.last_log_time).nanoseconds * 1e-9
        if elapsed >= 5.0:
            self.get_logger().info(f'Receive rate: {self.frame_count / elapsed:.1f} FPS')
            self.frame_count = 0
            self.last_log_time = now


def main(args=None):
    rclpy.init(args=args)
    image_subscriber = ImageSubscriber()
    try:
        rclpy.spin(image_subscriber)
    except (KeyboardInterrupt, SystemExit):
        rclpy.logging.get_logger('image_subscriber').info('Quitting. Done!')
    finally:
        cv2.destroyAllWindows()
        image_subscriber.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
