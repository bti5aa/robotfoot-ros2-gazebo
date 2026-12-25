import math
import time
from typing import Dict, List, Tuple

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PointStamped, Twist
from rclpy.node import Node
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


# Exact 14 actuated joints of SolidWorks RobotFoot (matching config.xml)
JOINT_NAMES: List[str] = [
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


def clamp(val: float, low: float, high: float) -> float:
    return max(low, min(high, val))


def standing_pose() -> Dict[str, float]:
    """Balanced athletic stance for the 14-DOF SolidWorks RobotFoot."""
    pose = {name: 0.0 for name in JOINT_NAMES}
    pose['head_tilt'] = 0.28
    pose['r_hip_pitch'] = -0.14
    pose['r_knee_pitch'] = 0.28
    pose['r_ankle_pitch'] = -0.14
    pose['l_hip_pitch'] = -0.14
    pose['l_knee_pitch'] = 0.28
    pose['l_ankle_pitch'] = -0.14
    return pose


class SoccerBehaviorNode(Node):
    """
    Autonomous 14-DOF SolidWorks RobotFoot soccer state machine:
      SEARCH -> RUN_TO_BALL -> SHOOT -> VICTORY -> COOLDOWN -> SEARCH

    Works with both:
      - camera_source='usb': hold a colored ball in front of your USB webcam (or click the ball
        in the OpenCV window to lock onto its color) to steer, bring it close to shoot & celebrate.
      - camera_source='sim': uses RobotFoot's Gazebo head camera to find the orange soccer ball
        on the pitch, run to it, kick it into the goal, and perform a celebratory victory dance!
    """

    def __init__(self):
        super().__init__('soccer_behavior_node')

        self.declare_parameter('camera_source', 'usb')
        self.declare_parameter('kick_size_sim', 0.22)
        self.declare_parameter('kick_size_usb', 0.26)
        self.declare_parameter('run_speed', 0.45)

        self.camera_source = str(self.get_parameter('camera_source').value).lower()
        self.kick_size_threshold = (
            float(self.get_parameter('kick_size_usb').value)
            if self.camera_source == 'usb'
            else float(self.get_parameter('kick_size_sim').value)
        )
        self.run_speed = float(self.get_parameter('run_speed').value)

        self.ball_sub = self.create_subscription(
            PointStamped, '/ball_detection', self._ball_callback, 10
        )
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.traj_pub = self.create_publisher(
            JointTrajectory, '/whole_body_controller/joint_trajectory', 10
        )
        self.state_pub = self.create_publisher(String, '/robotfoot/state', 10)

        # Latest OpenCV ball detection
        self.ball_x = 0.0
        self.ball_y = 0.0
        self.ball_size = 0.0
        self.last_ball_seen_time = 0.0

        # Head tracking angles
        self.head_pan = 0.0
        self.head_tilt = 0.28

        # State machine variables
        self.state = 'SEARCH'
        self.state_enter_time = time.monotonic()
        self.gait_phase = 0.0
        self.last_tick_time = time.monotonic()
        self.close_frames = 0

        # 20 Hz control loop
        self.timer = self.create_timer(0.05, self._control_loop)
        self.get_logger().info(
            f'SoccerBehaviorNode (14-DOF SolidWorks RobotFoot) active | '
            f'camera_source={self.camera_source} | kick_threshold={self.kick_size_threshold:.3f}'
        )

    def _set_state(self, new_state: str):
        if new_state != self.state:
            self.get_logger().info(f'State transition: {self.state} -> {new_state}')
            self.state = new_state
            self.state_enter_time = time.monotonic()
            self.close_frames = 0

    def _ball_callback(self, msg: PointStamped):
        self.ball_x = float(msg.point.x)
        self.ball_y = float(msg.point.y)
        self.ball_size = float(msg.point.z)
        if self.ball_size > 0.02:
            self.last_ball_seen_time = time.monotonic()

    def _publish_cmd_vel(self, linear_x: float, angular_z: float):
        twist = Twist()
        twist.linear.x = float(linear_x)
        twist.angular.z = float(angular_z)
        self.cmd_vel_pub.publish(twist)

    def _publish_pose(self, pose: Dict[str, float], duration_sec: float = 0.10):
        traj = JointTrajectory()
        traj.joint_names = JOINT_NAMES

        pt = JointTrajectoryPoint()
        pt.positions = [float(pose[name]) for name in JOINT_NAMES]
        sec = int(duration_sec)
        nanosec = int((duration_sec - sec) * 1e9)
        pt.time_from_start = Duration(sec=sec, nanosec=nanosec)

        traj.points.append(pt)
        self.traj_pub.publish(traj)

    def _build_running_pose(self, phase: float, stride_scale: float) -> Dict[str, float]:
        """Synchronized 12-DOF bipedal running gait."""
        pose = standing_pose()
        pose['head_pan'] = self.head_pan
        pose['head_tilt'] = self.head_tilt

        s = math.sin(phase)
        c = math.cos(phase)

        r_swing = stride_scale * s
        l_swing = -stride_scale * s

        pose['r_hip_pitch'] = -0.26 + 0.50 * r_swing
        pose['r_knee_pitch'] = 0.34 + 0.58 * max(0.0, -r_swing)
        pose['r_ankle_pitch'] = -0.14 - 0.35 * pose['r_knee_pitch'] - 0.24 * r_swing

        pose['l_hip_pitch'] = -0.26 + 0.50 * l_swing
        pose['l_knee_pitch'] = 0.34 + 0.58 * max(0.0, -l_swing)
        pose['l_ankle_pitch'] = -0.14 - 0.35 * pose['l_knee_pitch'] - 0.24 * l_swing

        pose['r_hip_roll'] = 0.06 * c * stride_scale
        pose['l_hip_roll'] = 0.06 * c * stride_scale

        return pose

    def _build_kick_pose(self, elapsed: float) -> Tuple[Dict[str, float], float]:
        """
        Right-leg power kick modeled on RobotFoot-master's MouvementKickRightLeg.m:
          1. Shift weight onto left leg + cock right leg backward
          2. Explosive forward strike with right foot plate
          3. Follow-through hold
          4. Recover to standing stance
        """
        pose = standing_pose()
        pose['head_pan'] = 0.0
        pose['head_tilt'] = 0.65

        if elapsed < 0.45:
            # Phase 1: Wind-up
            pose['l_hip_roll'] = 0.14
            pose['l_ankle_roll'] = -0.14
            pose['r_hip_roll'] = 0.10
            pose['r_hip_pitch'] = 0.60
            pose['r_knee_pitch'] = 1.15
            pose['r_ankle_pitch'] = -0.20
            return pose, 0.0

        if elapsed < 0.80:
            # Phase 2: Power strike forward!
            pose['l_hip_roll'] = 0.12
            pose['l_ankle_roll'] = -0.12
            pose['r_hip_roll'] = 0.04
            pose['r_hip_pitch'] = -1.00
            pose['r_knee_pitch'] = 0.05
            pose['r_ankle_pitch'] = 0.12
            vx = 0.22 if elapsed < 0.65 else 0.0
            return pose, vx

        if elapsed < 1.30:
            # Phase 3: Follow-through
            pose['l_hip_roll'] = 0.08
            pose['r_hip_pitch'] = -0.72
            pose['r_knee_pitch'] = 0.20
            pose['r_ankle_pitch'] = 0.0
            return pose, 0.0

        # Phase 4: Recover
        return standing_pose(), 0.0

    def _build_victory_pose(self, elapsed: float) -> Tuple[Dict[str, float], float]:
        """
        Celebratory 14-DOF SolidWorks RobotFoot Victory Movement:
          - Phase 1 (0.0 - 2.6s): Joyful 360-degree victory twirl with rhythmic knee-bounce & head cheers
          - Phase 2 (2.6 - 4.4s): Happy alternating heel-tap dance + side-to-side hip sway
          - Phase 3 (4.4 - 5.6s): Proud bow & high-kick salute!
        Returns (pose_dict, angular_z_spin).
        """
        pose = standing_pose()

        if elapsed < 2.6:
            # Joyful victory spin + knee bounce + cheering head nods
            bounce = 0.5 * (1.0 + math.sin(elapsed * 7.5))
            pose['r_hip_pitch'] = -0.15 - 0.32 * bounce
            pose['r_knee_pitch'] = 0.30 + 0.64 * bounce
            pose['r_ankle_pitch'] = -0.15 - 0.32 * bounce

            pose['l_hip_pitch'] = -0.15 - 0.32 * bounce
            pose['l_knee_pitch'] = 0.30 + 0.64 * bounce
            pose['l_ankle_pitch'] = -0.15 - 0.32 * bounce

            pose['head_tilt'] = -0.35 + 0.20 * math.sin(elapsed * 7.5)
            pose['head_pan'] = 0.45 * math.sin(elapsed * 4.0)
            return pose, 2.45  # ~360 deg joyful spin over 2.6 s

        if elapsed < 4.4:
            # Happy alternating victory leg-tap & sway
            t2 = elapsed - 2.6
            sway = math.sin(t2 * 5.5)
            pose['r_hip_roll'] = 0.20 * sway
            pose['l_hip_roll'] = 0.20 * sway
            pose['r_ankle_roll'] = -0.20 * sway
            pose['l_ankle_roll'] = -0.20 * sway

            # Alternating knee kicks
            pose['r_hip_pitch'] = -0.20 - 0.40 * max(0.0, sway)
            pose['r_knee_pitch'] = 0.30 + 0.70 * max(0.0, sway)
            pose['l_hip_pitch'] = -0.20 - 0.40 * max(0.0, -sway)
            pose['l_knee_pitch'] = 0.30 + 0.70 * max(0.0, -sway)

            pose['head_pan'] = 0.55 * sway
            pose['head_tilt'] = -0.25
            return pose, 0.0

        # Proud victory salute (right leg lifted forward + head looking up proudly)
        pose['l_hip_roll'] = 0.14
        pose['l_ankle_roll'] = -0.14
        pose['r_hip_pitch'] = -0.85
        pose['r_knee_pitch'] = 0.25
        pose['r_ankle_pitch'] = 0.25
        pose['head_tilt'] = -0.38
        pose['head_pan'] = 0.0
        return pose, 0.0

    def _control_loop(self):
        now = time.monotonic()
        dt = clamp(now - self.last_tick_time, 0.01, 0.2)
        self.last_tick_time = now

        elapsed = now - self.state_enter_time
        ball_visible = (now - self.last_ball_seen_time) < 0.75 and self.ball_size > 0.02

        state_msg = String()
        state_msg.data = self.state
        self.state_pub.publish(state_msg)

        if self.state == 'SEARCH':
            # Sweep head gently looking for the ball
            self.head_pan = 0.55 * math.sin(elapsed * 1.4)
            self.head_tilt = 0.28
            pose = standing_pose()
            pose['head_pan'] = self.head_pan
            pose['head_tilt'] = self.head_tilt
            self._publish_pose(pose, duration_sec=0.12)

            if self.camera_source == 'sim' and elapsed > 3.5:
                self._publish_cmd_vel(0.0, 0.35)
            else:
                self._publish_cmd_vel(0.0, 0.0)

            if ball_visible:
                self._set_state('RUN_TO_BALL')

        elif self.state == 'RUN_TO_BALL':
            if not ball_visible:
                self._publish_cmd_vel(0.0, 0.0)
                self._set_state('SEARCH')
                return

            # Aim slightly left of ball (+0.07) in sim so right foot lines up straight behind ball
            target_x = 0.07 if self.camera_source == 'sim' else 0.0
            err_x = self.ball_x - target_x

            if self.camera_source == 'sim':
                self.head_pan = clamp(self.head_pan - 0.18 * self.ball_x, -0.8, 0.8)
                self.head_tilt = clamp(self.head_tilt + 0.20 * self.ball_y, 0.15, 1.05)
            else:
                self.head_pan = clamp(-0.55 * self.ball_x, -0.7, 0.7)
                self.head_tilt = 0.22

            angular_z = clamp(-1.35 * err_x + 0.5 * self.head_pan, -0.95, 0.95)
            turn_factor = max(0.35, 1.0 - 0.75 * abs(err_x))
            dist_factor = 0.55 if self.ball_size > (self.kick_size_threshold * 0.75) else 1.0
            linear_x = self.run_speed * turn_factor * dist_factor

            self._publish_cmd_vel(linear_x, angular_z)

            self.gait_phase += dt * (9.5 + 3.5 * dist_factor)
            stride_scale = clamp(linear_x / max(self.run_speed, 0.1), 0.35, 1.0)
            pose = self._build_running_pose(self.gait_phase, stride_scale)
            self._publish_pose(pose, duration_sec=0.08)

            aligned = abs(err_x) < 0.35
            if self.ball_size >= self.kick_size_threshold and aligned:
                self.close_frames += 1
            else:
                self.close_frames = max(0, self.close_frames - 1)

            if self.close_frames >= 3:
                self._publish_cmd_vel(0.0, 0.0)
                self._set_state('SHOOT')

        elif self.state == 'SHOOT':
            pose, vx = self._build_kick_pose(elapsed)
            self._publish_cmd_vel(vx, 0.0)
            dur = 0.10 if (0.45 <= elapsed < 0.80) else 0.15
            self._publish_pose(pose, duration_sec=dur)

            if elapsed >= 1.90:
                self._publish_cmd_vel(0.0, 0.0)
                self._set_state('VICTORY')

        elif self.state == 'VICTORY':
            pose, wz = self._build_victory_pose(elapsed)
            self._publish_cmd_vel(0.0, wz)
            self._publish_pose(pose, duration_sec=0.09)

            if elapsed >= 5.6:
                self._publish_cmd_vel(0.0, 0.0)
                self._set_state('COOLDOWN')

        elif self.state == 'COOLDOWN':
            self._publish_cmd_vel(0.0, 0.0)
            self._publish_pose(standing_pose(), duration_sec=0.25)

            if elapsed >= 3.0:
                if self.camera_source == 'usb' and self.ball_size >= self.kick_size_threshold:
                    return
                self._set_state('SEARCH')


def main(args=None):
    rclpy.init(args=args)
    node = SoccerBehaviorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_cmd_vel(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
