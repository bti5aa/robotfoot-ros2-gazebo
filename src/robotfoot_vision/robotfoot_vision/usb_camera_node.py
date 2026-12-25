import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image


class UsbCameraNode(Node):
    """Publishes frames from a physical USB webcam to /usb_camera/image_raw using OpenCV."""

    def __init__(self):
        super().__init__('usb_camera_node')

        self.declare_parameter('camera_index', 0)
        self.declare_parameter('frame_rate', 20.0)
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('topic', '/usb_camera/image_raw')

        self.camera_index = int(self.get_parameter('camera_index').value)
        frame_rate = float(self.get_parameter('frame_rate').value)
        width = int(self.get_parameter('width').value)
        height = int(self.get_parameter('height').value)
        topic = str(self.get_parameter('topic').value)

        self.publisher = self.create_publisher(Image, topic, 10)
        self.bridge = CvBridge()

        self.get_logger().info(
            f'Opening USB camera index {self.camera_index} ({width}x{height} @ {frame_rate:.1f} FPS)...'
        )
        self.cap = cv2.VideoCapture(self.camera_index)
        if not self.cap.isOpened():
            self.get_logger().error(
                f'Could not open USB webcam at index {self.camera_index} (/dev/video{self.camera_index}). '
                'Check camera connection/permissions, try camera_index:=1, or launch with camera_source:=sim.'
            )
        else:
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            self.get_logger().info(f'USB camera opened! Publishing frames to {topic}')

        period = 1.0 / max(frame_rate, 1.0)
        self.timer = self.create_timer(period, self._capture_and_publish)
        self._warned_once = False

    def _capture_and_publish(self):
        if self.cap is None or not self.cap.isOpened():
            return

        ret, frame = self.cap.read()
        if not ret or frame is None:
            if not self._warned_once:
                self.get_logger().warning('Failed to read frame from USB webcam.')
                self._warned_once = True
            return

        self._warned_once = False
        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'usb_camera_frame'
        self.publisher.publish(msg)

    def destroy_node(self):
        if self.cap is not None and self.cap.isOpened():
            self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = UsbCameraNode()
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
