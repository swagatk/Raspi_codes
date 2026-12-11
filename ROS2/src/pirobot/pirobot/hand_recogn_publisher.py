#!/usr/bin/env python3
"""
Hand Gesture Publisher for PiRobot
==================================

Uses the MediaPipe Tasks *GestureRecognizer* (same pipeline as
mediapipe/examples/gesture_recog.py) to turn hand poses into one of five
robot commands, published as std_msgs/String on ``/pirobot/command`` so that
the ``motionsub`` node (motion_subscriber.py -> motor_control.exec_cmd) can
drive the motors.

Gesture -> command mapping
--------------------------
    Open_Palm / Closed_Fist          -> STOP
    Thumb_Up                         -> UP     (forward)
    Thumb_Down                       -> DOWN   (backward)
    Index finger pointing up         -> UP
    Index finger pointing down       -> DOWN
    Index finger pointing left       -> LEFT
    Index finger pointing right      -> RIGHT
    No hand / anything else          -> STOP

A command is only accepted after it has been seen for ``stable_frames``
consecutive frames, which removes flicker between gestures.

ROS parameters
--------------
    model_path        path to gesture_recognizer.task
    use_usbcam        False -> Picamera2, True -> OpenCV/V4L2 USB camera
    camera_index      USB camera index (default -1 = first available)
    frame_width       capture width  (default 640)
    frame_height      capture height (default 480)
    hflip             mirror the image horizontally (default True)
    swap_left_right   swap LEFT/RIGHT commands (default False)
    stable_frames     frames a gesture must persist (default 3)
    min_score         minimum gesture-classifier score (default 0.5)
    show_image        show annotated camera window (default True)
    publish_rate      Hz (default 10.0)
    topic             output topic (default /pirobot/command)

Press 'q' in the image window (or Ctrl+C) to quit; a final STOP is sent.

Run (on the machine with the camera):
    source /opt/ros/<distro>/setup.bash
    source ~/mp_env/bin/activate
    source <ws>/install/setup.bash
    python3 -m pirobot.hand_recogn_publisher --ros-args -p model_path:=/path/to/gesture_recognizer.task
"""
import math
import os
import time

import cv2
import mediapipe as mp
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

DEFAULT_MODEL = os.path.expanduser(
    '~/GIT/Raspi_codes/mediapipe/examples/gesture_recognizer.task')

# Commands understood by motor_control.exec_cmd()
UP, DOWN, LEFT, RIGHT, STOP = 'UP', 'DOWN', 'LEFT', 'RIGHT', 'STOP'

# MediaPipe hand landmark indices
WRIST = 0
INDEX_MCP, INDEX_PIP, INDEX_TIP = 5, 6, 8
MIDDLE_PIP, MIDDLE_TIP = 10, 12
RING_PIP, RING_TIP = 14, 16
PINKY_PIP, PINKY_TIP = 18, 20

# Skeleton for drawing
HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12),
    (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (17, 18), (18, 19), (19, 20), (0, 17),
]


class HandRecognPublisher(Node):
    def __init__(self):
        super().__init__('handrecog_publisher')

        # ---------------- parameters ----------------
        self.declare_parameter('model_path', DEFAULT_MODEL)
        self.declare_parameter('use_usbcam', False)
        self.declare_parameter('camera_index', -1)
        self.declare_parameter('frame_width', 640)
        self.declare_parameter('frame_height', 480)
        self.declare_parameter('hflip', True)
        self.declare_parameter('swap_left_right', False)
        self.declare_parameter('stable_frames', 3)
        self.declare_parameter('min_score', 0.5)
        self.declare_parameter('show_image', True)
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('topic', '/pirobot/command')

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.model_path = os.path.expanduser(gp('model_path'))
        self.use_usbcam = gp('use_usbcam')
        self.camera_index = gp('camera_index')
        self.width = gp('frame_width')
        self.height = gp('frame_height')
        self.hflip = gp('hflip')
        self.swap_lr = gp('swap_left_right')
        self.stable_frames = max(1, gp('stable_frames'))
        self.min_score = gp('min_score')
        self.show_image = gp('show_image')
        rate = gp('publish_rate')
        topic = gp('topic')

        # ---------------- publisher ----------------
        self.publisher_ = self.create_publisher(String, topic, 10)

        # ---------------- camera & recognizer ----------------
        self._init_camera()
        self._init_recognizer()

        # ---------------- state ----------------
        self.current_cmd = STOP     # debounced command being published
        self.candidate_cmd = STOP   # last raw command
        self.candidate_count = 0
        self.last_ts_ms = 0
        self.quit_requested = False

        self.timer = self.create_timer(1.0 / rate, self.timer_callback)
        self.get_logger().info(
            f'Hand gesture publisher started on "{topic}" '
            f'({"USB cam" if self.use_usbcam else "PiCamera"}, model: {self.model_path})')

    # ------------------------------------------------------------------
    # Initialisation
    # ------------------------------------------------------------------
    def _init_camera(self):
        if self.use_usbcam:
            self.capture = cv2.VideoCapture(self.camera_index, cv2.CAP_V4L2)
            self.capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            if not self.capture.isOpened():
                raise RuntimeError('Could not open USB camera')
        else:
            from picamera2 import Picamera2
            from libcamera import Transform
            self.picam2 = Picamera2()
            self.picam2.preview_configuration.size = (self.width, self.height)
            self.picam2.preview_configuration.format = 'RGB888'
            self.picam2.preview_configuration.transform = Transform(
                hflip=int(self.hflip), vflip=0)
            self.picam2.start()

    def _init_recognizer(self):
        if not os.path.isfile(self.model_path):
            raise FileNotFoundError(
                f'Gesture model not found: {self.model_path}. Download it with '
                'mediapipe/examples/setup.sh or set the model_path parameter.')
        BaseOptions = mp.tasks.BaseOptions
        GestureRecognizer = mp.tasks.vision.GestureRecognizer
        GestureRecognizerOptions = mp.tasks.vision.GestureRecognizerOptions
        VisionRunningMode = mp.tasks.vision.RunningMode
        options = GestureRecognizerOptions(
            base_options=BaseOptions(model_asset_path=self.model_path),
            running_mode=VisionRunningMode.VIDEO,
            num_hands=1)
        self.recognizer = GestureRecognizer.create_from_options(options)

    # ------------------------------------------------------------------
    # Frame acquisition
    # ------------------------------------------------------------------
    def _read_frame(self):
        """Return a BGR frame or None."""
        if self.use_usbcam:
            ok, image = self.capture.read()
            if not ok:
                return None
            if self.hflip:
                image = cv2.flip(image, 1)
            return image
        # Picamera2 'RGB888' gives a BGR-ordered array (as in gesture_recog.py)
        return self.picam2.capture_array()

    # ------------------------------------------------------------------
    # Gesture -> command
    # ------------------------------------------------------------------
    def _pointing_direction(self, lm):
        """Direction of an extended index finger (others curled) or None."""
        w, h = self.width, self.height
        pts = [(p.x * w, p.y * h) for p in lm]
        d = lambda a, b: math.dist(pts[a], pts[b])  # noqa: E731

        index_extended = d(WRIST, INDEX_TIP) > 1.1 * d(WRIST, INDEX_PIP)
        others_curled = all(
            d(WRIST, tip) < d(WRIST, pip) * 1.05
            for tip, pip in ((MIDDLE_TIP, MIDDLE_PIP),
                             (RING_TIP, RING_PIP),
                             (PINKY_TIP, PINKY_PIP)))
        if not (index_extended and others_curled):
            return None

        dx = pts[INDEX_TIP][0] - pts[INDEX_MCP][0]
        dy = pts[INDEX_MCP][1] - pts[INDEX_TIP][1]   # image y grows downwards
        angle = math.degrees(math.atan2(dy, dx))     # 0 = right, 90 = up
        if -45 <= angle <= 45:
            return RIGHT
        if 45 < angle < 135:
            return UP
        if -135 < angle < -45:
            return DOWN
        return LEFT

    def _gesture_to_command(self, result):
        """Map a GestureRecognizerResult to (command, label)."""
        if not result.hand_landmarks:
            return STOP, 'no hand'

        name, score = 'None', 0.0
        if result.gestures and result.gestures[0]:
            name = result.gestures[0][0].category_name
            score = result.gestures[0][0].score

        if score >= self.min_score:
            if name in ('Open_Palm', 'Closed_Fist'):
                return STOP, f'{name} ({score:.2f})'
            if name == 'Thumb_Up':
                return UP, f'{name} ({score:.2f})'
            if name == 'Thumb_Down':
                return DOWN, f'{name} ({score:.2f})'

        direction = self._pointing_direction(result.hand_landmarks[0])
        if direction is not None:
            if self.swap_lr and direction in (LEFT, RIGHT):
                direction = RIGHT if direction == LEFT else LEFT
            return direction, f'pointing {direction}'
        return STOP, f'{name} ({score:.2f})'

    def _debounce(self, raw_cmd):
        if raw_cmd == self.candidate_cmd:
            self.candidate_count += 1
        else:
            self.candidate_cmd = raw_cmd
            self.candidate_count = 1
        if (self.candidate_count >= self.stable_frames
                and raw_cmd != self.current_cmd):
            self.current_cmd = raw_cmd
            self.get_logger().info(f'Command -> {self.current_cmd}')
        return self.current_cmd

    # ------------------------------------------------------------------
    # Visualisation
    # ------------------------------------------------------------------
    def _draw(self, image, result, label, cmd):
        h, w = image.shape[:2]
        for lm in result.hand_landmarks:
            pts = [(int(p.x * w), int(p.y * h)) for p in lm]
            for a, b in HAND_CONNECTIONS:
                cv2.line(image, pts[a], pts[b], (0, 255, 0), 2)
            for p in pts:
                cv2.circle(image, p, 4, (0, 0, 255), -1)
        cv2.putText(image, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                    0.8, (255, 255, 0), 2)
        cv2.putText(image, f'CMD: {cmd}', (10, 65), cv2.FONT_HERSHEY_SIMPLEX,
                    1.0, (0, 0, 255), 2)
        cv2.imshow('Hand Gesture Control', image)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            self.quit_requested = True

    # ------------------------------------------------------------------
    # Main loop
    # ------------------------------------------------------------------
    def timer_callback(self):
        image = self._read_frame()
        if image is None:
            self.get_logger().error('Failed to read frame from camera')
            self.publish(STOP)
            return

        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)

        # VIDEO mode needs strictly increasing timestamps
        ts = int(time.monotonic() * 1000)
        if ts <= self.last_ts_ms:
            ts = self.last_ts_ms + 1
        self.last_ts_ms = ts

        result = self.recognizer.recognize_for_video(mp_image, ts)
        raw_cmd, label = self._gesture_to_command(result)
        cmd = self._debounce(raw_cmd)
        self.publish(cmd)

        if self.show_image:
            self._draw(image, result, label, cmd)

        if self.quit_requested:
            raise SystemExit

    def publish(self, cmd):
        msg = String()
        msg.data = cmd
        self.publisher_.publish(msg)
        self.get_logger().debug(f'Publishing: "{cmd}"')

    def shutdown(self):
        """Send a final STOP and release resources."""
        try:
            for _ in range(3):
                self.publish(STOP)
                time.sleep(0.05)
        except Exception:
            pass
        try:
            self.recognizer.close()
        except Exception:
            pass
        if self.use_usbcam:
            self.capture.release()
        else:
            self.picam2.stop()
        cv2.destroyAllWindows()


def main(args=None):
    rclpy.init(args=args)
    handpub = HandRecognPublisher()
    try:
        rclpy.spin(handpub)
    except (SystemExit, KeyboardInterrupt):
        pass
    finally:
        handpub.shutdown()
        handpub.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
