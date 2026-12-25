import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


# OpenCV HSV ranges: H in [0, 179], S in [0, 255], V in [0, 255]
COLOR_PRESETS = {
    'orange': [((4, 120, 90), (24, 255, 255))],
    'red': [((0, 120, 80), (10, 255, 255)), ((168, 120, 80), (179, 255, 255))],
    'yellow': [((20, 110, 90), (36, 255, 255))],
    'green': [((38, 90, 70), (85, 255, 255))],
    'blue': [((95, 110, 70), (130, 255, 255))],
}


class BallDetectorNode(Node):
    """
    OpenCV soccer ball detector modeled on RobotFoot-master's ColorFinder.cpp:
      1. Gaussian blur + BGR -> HSV conversion
      2. HSV color mask (orange RoboCup ball by default, or red/yellow/green/blue)
      3. Morphological erode + dilate (noise cleanup)
      4. Circular contour filtering + minimum enclosing circle

    Publishes /ball_detection (geometry_msgs/PointStamped):
      - point.x : normalized horizontal offset [-1.0 (left) .. +1.0 (right)]
      - point.y : normalized vertical offset   [-1.0 (top)  .. +1.0 (bottom)]
      - point.z : normalized apparent radius   [radius / (width / 2)], 0.0 when NOT detected
    """

    def __init__(self):
        super().__init__('ball_detector_node')

        self.declare_parameter('image_topic', '/usb_camera/image_raw')
        self.declare_parameter('ball_color', 'orange')
        self.declare_parameter('min_radius_px', 10.0)
        self.declare_parameter('min_circularity', 0.42)
        self.declare_parameter('show_window', True)

        image_topic = str(self.get_parameter('image_topic').value)
        self.ball_color = str(self.get_parameter('ball_color').value).lower()
        self.min_radius_px = float(self.get_parameter('min_radius_px').value)
        self.min_circularity = float(self.get_parameter('min_circularity').value)
        self.show_window = bool(self.get_parameter('show_window').value)

        if self.ball_color not in COLOR_PRESETS:
            self.get_logger().warning(
                f'Unknown ball_color "{self.ball_color}", falling back to "orange".'
            )
            self.ball_color = 'orange'

        self.bridge = CvBridge()
        self.robot_state = 'INITIALIZING'
        self._gui_failed = False

        self.image_sub = self.create_subscription(Image, image_topic, self._image_callback, 10)
        self.state_sub = self.create_subscription(String, '/robotfoot/state', self._state_callback, 10)

        self.detection_pub = self.create_publisher(PointStamped, '/ball_detection', 10)
        self.annotated_pub = self.create_publisher(Image, '/ball_detection/image_annotated', 10)

        self.get_logger().info(
            f'BallDetectorNode started | topic={image_topic} | color={self.ball_color} | show_window={self.show_window}'
        )

    def _state_callback(self, msg: String):
        self.robot_state = msg.data

    def _build_color_mask(self, hsv_frame: np.ndarray) -> np.ndarray:
        mask = np.zeros(hsv_frame.shape[:2], dtype=np.uint8)
        for lower, upper in COLOR_PRESETS[self.ball_color]:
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
        cx_img = width / 2.0
        cy_img = height / 2.0

        # Step 1 & 2: Smooth + BGR to HSV + color thresholding (ColorFinder.cpp pipeline)
        blurred = cv2.GaussianBlur(frame, (7, 7), 0)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
        mask = self._build_color_mask(hsv)

        # Step 3: Morphological erode + dilate
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.erode(mask, kernel, iterations=2)
        mask = cv2.dilate(mask, kernel, iterations=2)

        # Step 4: Find best circular contour
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        best_ball = None
        best_score = 0.0

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < math.pi * (self.min_radius_px ** 2) * 0.6:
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

            # Score prefers large, highly circular detections
            score = area * min(circularity, 1.0)
            if score > best_score:
                best_score = score
                best_ball = (bx, by, radius, circularity)

        det_msg = PointStamped()
        det_msg.header = msg.header

        annotated = frame.copy()
        # Draw center alignment guides
        cv2.line(annotated, (int(cx_img), 0), (int(cx_img), height), (180, 180, 180), 1)
        cv2.line(annotated, (0, int(cy_img)), (width, int(cy_img)), (180, 180, 180), 1)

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
                f'BALL ({self.ball_color}) x={norm_x:+.2f} y={norm_y:+.2f} size={norm_r:.2f}',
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
                f'BALL ({self.ball_color}): NOT DETECTED',
                (12, 62),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 165, 255),
                2,
            )

        # Draw RobotFoot state banner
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

        self.detection_pub.publish(det_msg)

        out_msg = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
        out_msg.header = msg.header
        self.annotated_pub.publish(out_msg)

        if self.show_window and not self._gui_failed:
            try:
                cv2.imshow('RobotFoot OpenCV Ball Detector', annotated)
                cv2.waitKey(1)
            except Exception as exc:
                self._gui_failed = True
                self.get_logger().warning(
                    f'OpenCV GUI window unavailable ({exc}). View /ball_detection/image_annotated via rqt_image_view.'
                )

    def destroy_node(self):
        if self.show_window and not self._gui_failed:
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
