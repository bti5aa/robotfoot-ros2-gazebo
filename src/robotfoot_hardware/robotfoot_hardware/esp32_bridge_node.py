import socket
import time
from typing import Dict, List, Tuple

import rclpy
from geometry_msgs.msg import Vector3
from rclpy.node import Node
from std_msgs.msg import Float32
from trajectory_msgs.msg import JointTrajectory

try:
    import serial
except ImportError:
    serial = None


# Exact 14-DOF PCA9685 channel order matching firmware/robotfoot_esp32/config.h
JOINT_ORDER: List[str] = [
    'head_pan',
    'head_tilt',
    'r_hip_yaw',
    'r_hip_roll',
    'r_hip_pitch',
    'r_knee_pitch',
    'r_ankle_pitch',
    'r_ankle_roll',
    'l_hip_yaw',
    'l_hip_roll',
    'l_hip_pitch',
    'l_knee_pitch',
    'l_ankle_pitch',
    'l_ankle_roll',
]


class Esp32BridgeNode(Node):
    """
    Streams ROS 2 JointTrajectory commands (/whole_body_controller/joint_trajectory)
    to the real 14-DOF ESP32 RobotFoot controller over USB Serial or Wi-Fi UDP,
    and publishes ESP32 battery voltage & IMU telemetry back into ROS 2.
    """

    def __init__(self):
        super().__init__('esp32_bridge_node')

        self.declare_parameter('transport', 'serial')        # 'serial' or 'udp'
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('esp32_ip', '192.168.1.50')
        self.declare_parameter('udp_port', 8888)
        self.declare_parameter('stream_hz', 50.0)

        self.transport = str(self.get_parameter('transport').value).lower()
        self.serial_port = str(self.get_parameter('serial_port').value)
        self.baud_rate = int(self.get_parameter('baud_rate').value)
        self.esp32_ip = str(self.get_parameter('esp32_ip').value)
        self.udp_port = int(self.get_parameter('udp_port').value)
        stream_hz = float(self.get_parameter('stream_hz').value)

        self.ser = None
        self.udp_sock = None
        self._connect_transport()

        # Active multi-waypoint trajectory buffer: list of (t_sec, positions[14])
        self.current_joints: List[float] = [0.0] * len(JOINT_ORDER)
        self.traj_start_time = time.monotonic()
        self.traj_start_joints: List[float] = list(self.current_joints)
        self.traj_waypoints: List[Tuple[float, List[float]]] = []

        self.traj_sub = self.create_subscription(
            JointTrajectory,
            '/whole_body_controller/joint_trajectory',
            self._traj_callback,
            10,
        )
        self.batt_pub = self.create_publisher(Float32, '/robotfoot/battery_voltage', 10)
        self.imu_pub = self.create_publisher(Vector3, '/robotfoot/imu_rpy', 10)

        period = 1.0 / max(stream_hz, 10.0)
        self.timer = self.create_timer(period, self._tick)

    def _connect_transport(self):
        if self.transport == 'udp':
            self.udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.udp_sock.setblocking(False)
            self.get_logger().info(
                f'ESP32 Bridge ready (Wi-Fi UDP -> {self.esp32_ip}:{self.udp_port})'
            )
            return

        if serial is None:
            self.get_logger().error(
                'pyserial is not installed! Run: sudo apt install -y python3-serial'
            )
            return

        try:
            self.ser = serial.Serial(self.serial_port, self.baud_rate, timeout=0.01)
            time.sleep(1.5)  # Allow ESP32 to settle after serial open
            self.get_logger().info(
                f'ESP32 Bridge connected via USB Serial ({self.serial_port} @ {self.baud_rate})'
            )
        except Exception as exc:
            self.get_logger().error(
                f'Failed to open {self.serial_port}: {exc}. '
                'Check USB cable / permissions (sudo usermod -aG dialout $USER).'
            )
            self.ser = None

    def _traj_callback(self, msg: JointTrajectory):
        if not msg.points or not msg.joint_names:
            return

        name_to_idx: Dict[str, int] = {name: i for i, name in enumerate(msg.joint_names)}
        waypoints: List[Tuple[float, List[float]]] = []

        for pt in msg.points:
            t_sec = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
            vals = list(self.current_joints)
            for j_idx, j_name in enumerate(JOINT_ORDER):
                if j_name in name_to_idx and name_to_idx[j_name] < len(pt.positions):
                    vals[j_idx] = float(pt.positions[name_to_idx[j_name]])
            waypoints.append((max(t_sec, 0.01), vals))

        self.traj_start_time = time.monotonic()
        self.traj_start_joints = list(self.current_joints)
        self.traj_waypoints = waypoints

    def _sample_active_trajectory(self, now: float) -> List[float]:
        if not self.traj_waypoints:
            return self.current_joints

        elapsed = now - self.traj_start_time
        prev_t = 0.0
        prev_q = self.traj_start_joints

        for wp_t, wp_q in self.traj_waypoints:
            if elapsed <= wp_t:
                span = max(wp_t - prev_t, 1e-4)
                alpha = max(0.0, min(1.0, (elapsed - prev_t) / span))
                return [p + alpha * (q - p) for p, q in zip(prev_q, wp_q)]
            prev_t = wp_t
            prev_q = wp_q

        # Past final waypoint -> hold final waypoint
        return list(self.traj_waypoints[-1][1])

    def _send_line(self, line: str):
        payload = (line + '\n').encode('ascii')
        if self.transport == 'udp' and self.udp_sock is not None:
            try:
                self.udp_sock.sendto(payload, (self.esp32_ip, self.udp_port))
            except Exception as exc:
                self.get_logger().warning(f'UDP send error: {exc}')
        elif self.ser is not None and self.ser.is_open:
            try:
                self.ser.write(payload)
            except Exception as exc:
                self.get_logger().warning(f'Serial write error: {exc}')

    def _poll_telemetry(self):
        if self.ser is None or not self.ser.is_open:
            return
        try:
            while self.ser.in_waiting > 0:
                raw = self.ser.readline().decode('ascii', errors='ignore').strip()
                if raw.startswith('TEL:'):
                    # TEL:V=11.82,P=1.2,R=-0.5,EN=1,MODE=ROS
                    fields = {}
                    for part in raw[4:].split(','):
                        if '=' in part:
                            k, v = part.split('=', 1)
                            fields[k.strip()] = v.strip()
                    if 'V' in fields:
                        bmsg = Float32()
                        bmsg.data = float(fields['V'])
                        self.batt_pub.publish(bmsg)
                    if 'P' in fields and 'R' in fields:
                        imsg = Vector3()
                        imsg.x = float(fields['R'])
                        imsg.y = float(fields['P'])
                        imsg.z = 0.0
                        self.imu_pub.publish(imsg)
        except Exception:
            pass

    def _tick(self):
        now = time.monotonic()
        self.current_joints = self._sample_active_trajectory(now)
        csv_vals = ','.join(f'{v:.3f}' for v in self.current_joints)
        self._send_line(f'J:{csv_vals}')
        self._poll_telemetry()

    def destroy_node(self):
        self._send_line('CMD:STOP')
        if self.ser is not None and self.ser.is_open:
            self.ser.close()
        if self.udp_sock is not None:
            self.udp_sock.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Esp32BridgeNode()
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
