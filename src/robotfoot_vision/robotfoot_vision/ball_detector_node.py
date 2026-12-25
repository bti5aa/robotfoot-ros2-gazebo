import math
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


# Broad, indoor + Gazebo-friendly OpenCV HSV ranges: H in [0, 179], S in [0, 255], V in [0, 255]
COLOR_PRESETS = {
    'orange': [((2, 75, 60), (28, 255, 255))],
    'red': [((0, 80, 60), (11, 255, 255)), ((165, 80, 60), (179, 255, 255))],
    'yellow': [((18, 75, 70), (38, 255, 255))],
    'green': [((36, 65, 55), (86, 255, 255))],
    'blue': [((92, 75, 55), (135, 255, 255))],
    'white': [((0, 0, 185), (179, 55, 255))],
}

WINDOW_NAME = 'RobotFoot OpenCV Ball Detector'


class BallDetectorNode(Node):
    """
    OpenCV soccer ball detector modeled on RobotFoot-master's ColorFinder.cpp:
      1. Gaussian blur + BGR -> HSV conversion
      2. HSV color mask (orange RoboCup ball by default, or red/yellow/green/blue/white)
      3. Morphological erode + dilate cleanup
      4. Circular contour filtering + minimum enclosing circle
      5. Interactive click-to-pick ball color in the OpenCV window!
         - Left-click on ANY ball in the window to lock onto its exact HSV color
         - Press 'm' to toggle the binary mask preview
         - Press 'r' to reset back to the default color preset

    Publishes /ball_detection (geometry_msgs/PointStamped):
      - point.x : normalized horizontal offset [-1.0 (left) .. +1.0 (right)]
      - point.y : normalized vertical offset   [-1.0 (top)  .. +1.0 (bottom)]
      - point.z : normalized apparent radius   [radius / (width / 2)], 0.0 when NOT detected
    """

    def __init__(self):
        super().__init__('ball_detector_node')

        self.declare_parameter('image_topic', '/usb_camera/image_raw')
        self.declare_parameter('ball_color', 'orange')
        self.declare_parameter('min_radius_px', 7.0)
        self.declare_parameter('min_circularity', 0.30)
        self.declare_parameter('show_window', True)

        self.image_topic = str(self.get_parameter('image_topic').value)
        self.ball_color = str(self.get_parameter('ball_color').value).lower()
        self.min_radius_px = float(self.get_parameter('min_radius_px').value)
        self.min_circularity = float(self.get_parameter('min_circularity').value)
        self.show_window = bool(self.get_parameter('show_window').value)

        if self.ball_color not in COLOR_PRESETS:
            self.get_logger().warning(
                f'Unknown ball_color "{self.ball_color}", falling back to "orange".'
            )
            self.ball_color = 'orange'

        self.custom_hsv_range = None  # Set when user clicks on a ball in the OpenCV window
        self.show_mask = False
        self._last_hsv = None

        self.bridge = CvBridge()
        self.robot_state = 'INITIALIZING'
        self._gui_initialized = False
        self._gui_failed = False
        self._frames_received = 0
        self._start_time = time.monotonic()

        # qos_profile_sensor_data connects cleanly to both RELIABLE and BEST_EFFORT camera publishers
        self.image_sub = self.create_subscription(
            Image, self.image_topic, self._image_callback, qos_profile_sensor_data
        )
        self.state_sub = self.create_subscription(String, '/robotfoot/state', self._state_callback, 10)

        self.detection_pub = self.create_publisher(PointStamped, '/ball_detection', 10)
        self.annotated_pub = self.create_publisher(Image, '/ball_detection/image_annotated', 10)

        # Watchdog timer warns clearly if no camera frames arrive
        self.watchdog_timer = self.create_timer(5.0, self._watchdog_check)

        self.get_logger().info(
            f'BallDetectorNode started | topic={self.image_topic} | color={self.ball_color} '
            f'| show_window={self.show_window}'
        )

    def _watchdog_check(self):
        if self._frames_received == 0:
            elapsed = time.monotonic() - self._start_time
            self.get_logger().warning(
                f'No camera frames received on "{self.image_topic}" after {elapsed:.0f}s! '
                'Check `ros2 topic hz ' + self.image_topic + '` or verify camera_source:=usb / sim.'
            )

    def _state_callback(self, msg: String):
        self.robot_state = msg.data

    def _on_mouse_click(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and self._last_hsv is not None:
            h_img, w_img = self._last_hsv.shape[:2]
            if 0 <= x < w_img and 0 <= y < h_img:
                # Sample a small 7x7 patch around the click for robust color lock
                x0, x1 = max(0, x - 3), min(w_img, x + 4)
                y0, y1 = max(0, y - 3), min(h_img, y + 4)
                patch = self._last_hsv[y0:y1, x0:x1].reshape(-1, 3)
                med = np.median(patch, axis=0)
                h_c, s_c, v_c = int(med[0]), int(med[1]), int(med[2])

                h_tol, s_tol, v_tol = 16, 75, 85
                s_lo = max(35, s_c - s_tol)
                v_lo = max(35, v_c - v_tol)
                s_hi = min(255, s_c + s_tol)
                v_hi = min(255, v_c + v_tol)

                if h_c - h_tol < 0:
                    self.custom_hsv_range = [
                        ((0, s_lo, v_lo), (h_c + h_tol, s_hi, v_hi)),
                        ((180 + (h_c - h_tol), s_lo, v_lo), (179, s_hi, v_hi)),
                    ]
                elif h_c + h_tol > 179:
                    self.custom_hsv_range = [
                        ((h_c - h_tol, s_lo, v_lo), (179, s_hi, v_hi)),
                        ((0, s_lo, v_lo), ((h_c + h_tol) - 180, s_hi, v_hi)),
                    ]
                else:
                    self.custom_hsv_range = [
                        ((h_c - h_tol, s_lo, v_lo), (h_c + h_tol, s_hi, v_hi))
                    ]

                self.get_logger().info(
                    f'Locked custom ball color at click ({x},{y}): HSV=({h_c}, {s_c}, {v_c})'
                )

    def _build_color_mask(self, hsv_frame: np.ndarray) -> np.ndarray:
        ranges = self.custom_hsv_range if self.custom_hsv_range is not None else COLOR_PRESETS[self.ball_color]
        mask = np.zeros(hsv_frame.shape[:2], dtype=np.uint8)
        for lower, upper in ranges:
            part = cv2.inRange(hsv_frame, np.array(lower, dtype=np.uint8), np.array(upper, dtype=np.uint8))
            mask = cv2.bitwise_or(mask, part)
        return mask

    def _image_callback(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().error(f'cv_bridge conversion failed: {exc}')
            return

        height, width = frame.shape[:2]
        if self._frames_received == 0:
            self.get_logger().info(
                f'Camera stream connected on {self.image_topic}! Resolution: {width}x{height}'
            )
        self._frames_received += 1

        cx_img = width / 2.0
        cy_img = height / 2.0

        # Step 1 & 2: Smooth + BGR to HSV + color mask (ColorFinder.cpp pipeline)
        blurred = cv2.GaussianBlur(frame, (7, 7), 0)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
        self._last_hsv = hsv
        mask = self._build_color_mask(hsv)

        # Step 3: Morphological open + close to eliminate background noise
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.erode(mask, kernel, iterations=1)
        mask = cv2.dilate(mask, kernel, iterations=2)

        # Step 4: Find best circular contour
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        best_ball = None
        best_score = 0.0

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < math.pi * (self.min_radius_px ** 2) * 0.45:
                continue

            perimeter = cv2.arcLength(cnt, True)
            if perimeter <= 1e-6:
                continue

            circularity = (4.0 * math.pi * area) / (perimeter * perimeter)
            if circularity < self.min_circularity:
                continue

            (bx, by), radius = cv2.minEnclosingCircle(cnt)
            if radius < self.min_radius_px:
                continue

            score = area * min(circularity, 1.0)
            if score > best_score:
                best_score = score
                best_ball = (bx, by, radius, circularity)

        det_msg = PointStamped()
        det_msg.header = msg.header

        annotated = frame.copy()
        if self.show_mask:
            mask_bgr = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
            annotated = cv2.addWeighted(annotated, 0.55, mask_bgr, 0.45, 0)

        # Center crosshairs
        cv2.line(annotated, (int(cx_img), 0), (int(cx_img), height), (180, 180, 180), 1)
        cv2.line(annotated, (0, int(cy_img)), (width, int(cy_img)), (180, 180, 180), 1)

        color_label = 'CUSTOM' if self.custom_hsv_range is not None else self.ball_color.upper()

        if best_ball is not None:
            bx, by, radius, circularity = best_ball
            norm_x = (bx - cx_img) / cx_img
            norm_y = (by - cy_img) / cy_img
            norm_r = radius / cx_img

            det_msg.point.x = float(norm_x)
            det_msg.point.y = float(norm_y)
            det_msg.point.z = float(norm_r)

            cv2.circle(annotated, (int(bx), int(by)), int(radius), (0, 255, 0), 3)
            cv2.circle(annotated, (int(bx), int(by)), 5, (0, 0, 255), -1)
            cv2.putText(
                annotated,
                f'BALL [{color_label}] x={norm_x:+.2f} y={norm_y:+.2f} size={norm_r:.2f}',
                (12, 62),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 255, 0),
                2,
            )
        else:
            det_msg.point.x = 0.0
            det_msg.point.y = 0.0
            det_msg.point.z = 0.0
            cv2.putText(
                annotated,
                f'BALL [{color_label}]: NOT DETECTED (click ball to lock color)',
                (12, 62),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 165, 255),
                2,
            )

        # Top state banner + bottom hotkey hint
        cv2.rectangle(annotated, (0, 0), (width, 36), (25, 25, 35), -1)
        cv2.putText(
            annotated,
            f'RobotFoot State: {self.robot_state}',
            (12, 25),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (255, 255, 255),
            2,
        )
        cv2.putText(
            annotated,
            'Click ball = pick color | [m] toggle mask | [r] reset color',
            (12, height - 12),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (230, 230, 230),
            1,
        )

        self.detection_pub.publish(det_msg)

        out_msg = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
        out_msg.header = msg.header
        self.annotated_pub.publish(out_msg)

        if self.show_window and not self._gui_failed:
            try:
                if not self._gui_initialized:
                    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
                    cv2.setMouseCallback(WINDOW_NAME, self._on_mouse_click)
                    self._gui_initialized = True
                cv2.imshow(WINDOW_NAME, annotated)
                key = cv2.waitKey(1) & 0xFF
                if key == ord('m'):
                    self.show_mask = not self.show_mask
                elif key == ord('r'):
                    self.custom_hsv_range = None
                    self.get_logger().info(f'Reset ball color to preset: {self.ball_color}')
            except Exception as exc:
                self._gui_failed = True
                self.get_logger().warning(
                    f'OpenCV GUI window unavailable ({exc}). View /ball_detection/image_annotated via rqt_image_view.'
                )

    def destroy_node(self):
        if self.show_window and self._gui_initialized and not self._gui_failed:
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BallDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
