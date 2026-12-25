import math
import time
from typing import Dict, List, Tuple

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PointStamped, Twist
from rclpy.node import Node
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


JOINT_NAMES: List[str] = [
    'head_pan',
    'head_tilt',
    'r_shoulder_pitch',
    'r_shoulder_roll',
    'r_elbow_pitch',
    'l_shoulder_pitch',
    'l_shoulder_roll',
    'l_elbow_pitch',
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
    """Balanced athletic ready stance."""
    pose = {name: 0.0 for name in JOINT_NAMES}
    pose['head_tilt'] = 0.32
    pose['r_shoulder_pitch'] = -0.20
    pose['r_shoulder_roll'] = -0.15
    pose['r_elbow_pitch'] = -0.60
    pose['l_shoulder_pitch'] = -0.20
    pose['l_shoulder_roll'] = 0.15
    pose['l_elbow_pitch'] = -0.60
    pose['r_hip_pitch'] = -0.15
    pose['r_knee_pitch'] = 0.30
    pose['r_ankle_pitch'] = -0.15
    pose['l_hip_pitch'] = -0.15
    pose['l_knee_pitch'] = 0.30
    pose['l_ankle_pitch'] = -0.15
    return pose


class SoccerBehaviorNode(Node):
    """
    Autonomous RobotFoot soccer state machine:
      SEARCH -> RUN_TO_BALL -> SHOOT -> VICTORY -> COOLDOWN -> SEARCH

    Works with both:
      - camera_source='usb': hold a colored ball in front of your USB webcam to steer,
        bring it close to trigger the Gazebo kick & victory dance.
      - camera_source='sim': uses RobotFoot's Gazebo head camera to find the orange
        soccer ball on the field, run to it, kick it into the goal, and celebrate!
    """

    def __init__(self):
        super().__init__('soccer_behavior_node')

        self.declare_parameter('camera_source', 'usb')
        self.declare_parameter('kick_size_sim', 0.205)
        self.declare_parameter('kick_size_usb', 0.28)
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
        self.head_tilt = 0.32

        # State machine variables
        self.state = 'SEARCH'
        self.state_enter_time = time.monotonic()
        self.gait_phase = 0.0
        self.last_tick_time = time.monotonic()
        self.close_frames = 0

        # 20 Hz control loop
        self.timer = self.create_timer(0.05, self._control_loop)
        self.get_logger().info(
            f'SoccerBehaviorNode active | camera_source={self.camera_source} '
            f'| kick_threshold={self.kick_size_threshold:.3f}'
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
        if self.ball_size > 0.025:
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
        """Dynamic bipedal running/walking joint trajectory synchronized with forward speed."""
        pose = standing_pose()
        pose['head_pan'] = self.head_pan
        pose['head_tilt'] = self.head_tilt

        s = math.sin(phase)
        c = math.cos(phase)

        # Leg swing (opposite phases for right & left legs)
        r_swing = stride_scale * s
        l_swing = -stride_scale * s

        pose['r_hip_pitch'] = -0.28 + 0.52 * r_swing
        pose['r_knee_pitch'] = 0.35 + 0.60 * max(0.0, -r_swing)
        pose['r_ankle_pitch'] = -0.15 - 0.35 * pose['r_knee_pitch'] - 0.25 * r_swing

        pose['l_hip_pitch'] = -0.28 + 0.52 * l_swing
        pose['l_knee_pitch'] = 0.35 + 0.60 * max(0.0, -l_swing)
        pose['l_ankle_pitch'] = -0.15 - 0.35 * pose['l_knee_pitch'] - 0.25 * l_swing

        # Slight pelvic roll shift for natural gait look
        pose['r_hip_roll'] = 0.06 * c * stride_scale
        pose['l_hip_roll'] = 0.06 * c * stride_scale

        # Counter-swinging arms while running
        pose['r_shoulder_pitch'] = -0.35 - 0.65 * r_swing
        pose['l_shoulder_pitch'] = -0.35 - 0.65 * l_swing
        pose['r_elbow_pitch'] = -0.95
        pose['l_elbow_pitch'] = -0.95
        pose['r_shoulder_roll'] = -0.18
        pose['l_shoulder_roll'] = 0.18

        return pose

    def _build_kick_pose(self, elapsed: float) -> Tuple[Dict[str, float], float]:
        """
        Right-leg soccer kick modeled on RobotFoot-master's MouvementKickRightLeg.m:
          1. Weight shift to left leg + right leg wind-up
          2. Fast power strike forward with right boot
          3. Follow-through
          4. Return to standing
        Returns (pose_dict, forward_impulse_vx).
        """
        pose = standing_pose()
        pose['head_pan'] = 0.0
        pose['head_tilt'] = 0.70

        if elapsed < 0.45:
            # Phase 1: Balance on left leg & wind up right leg backward
            pose['l_hip_roll'] = 0.12
            pose['l_ankle_roll'] = -0.12
            pose['r_hip_roll'] = 0.10
            pose['r_hip_pitch'] = 0.58       # thigh back
            pose['r_knee_pitch'] = 1.15      # shin cocked back
            pose['r_ankle_pitch'] = -0.20
            # Arms out for kick balance
            pose['l_shoulder_pitch'] = -0.50
            pose['l_shoulder_roll'] = 0.55
            pose['r_shoulder_pitch'] = 0.35
            pose['r_shoulder_roll'] = -0.35
            return pose, 0.0

        if elapsed < 0.80:
            # Phase 2: Explosive right-leg forward strike!
            pose['l_hip_roll'] = 0.10
            pose['l_ankle_roll'] = -0.10
            pose['r_hip_roll'] = 0.04
            pose['r_hip_pitch'] = -0.98      # thigh swings powerfully forward
            pose['r_knee_pitch'] = 0.05      # knee snaps straight into the ball
            pose['r_ankle_pitch'] = 0.12
            # Counter-swing arms
            pose['l_shoulder_pitch'] = 0.30
            pose['l_shoulder_roll'] = 0.40
            pose['r_shoulder_pitch'] = -0.80
            pose['r_shoulder_roll'] = -0.25
            # Slight lunge velocity ensures clean physical boot-to-ball strike
            vx = 0.22 if elapsed < 0.65 else 0.0
            return pose, vx

        if elapsed < 1.30:
            # Phase 3: Follow-through hold
            pose['l_hip_roll'] = 0.08
            pose['r_hip_pitch'] = -0.70
            pose['r_knee_pitch'] = 0.20
            pose['r_ankle_pitch'] = 0.0
            pose['l_shoulder_roll'] = 0.30
            pose['r_shoulder_roll'] = -0.30
            return pose, 0.0

        # Phase 4: Recover to balanced stance
        return standing_pose(), 0.0

    def _build_victory_pose(self, elapsed: float) -> Dict[str, float]:
        """Celebratory victory movement: both arms raised high, cheering wave, happy knee bounce!"""
        pose = standing_pose()

        wave = math.sin(elapsed * 6.0)
        bounce = 0.5 * (1.0 + math.sin(elapsed * 6.0))

        # Raise both arms straight overhead & wave triumphantly
        pose['r_shoulder_pitch'] = -2.85 + 0.12 * wave
        pose['l_shoulder_pitch'] = -2.85 - 0.12 * wave
        pose['r_shoulder_roll'] = -0.38 - 0.28 * wave
        pose['l_shoulder_roll'] = 0.38 + 0.28 * wave
        pose['r_elbow_pitch'] = -0.25 - 0.30 * abs(wave)
        pose['l_elbow_pitch'] = -0.25 - 0.30 * abs(wave)

        # Joyful knee-bounce cheer
        pose['r_hip_pitch'] = -0.15 - 0.28 * bounce
        pose['r_knee_pitch'] = 0.30 + 0.56 * bounce
        pose['r_ankle_pitch'] = -0.15 - 0.28 * bounce

        pose['l_hip_pitch'] = -0.15 - 0.28 * bounce
        pose['l_knee_pitch'] = 0.30 + 0.56 * bounce
        pose['l_ankle_pitch'] = -0.15 - 0.28 * bounce

        # Proud head cheer look up & side-to-side
        pose['head_tilt'] = -0.30 + 0.12 * wave
        pose['head_pan'] = 0.35 * math.sin(elapsed * 3.0)

        return pose

    def _control_loop(self):
        now = time.monotonic()
        dt = clamp(now - self.last_tick_time, 0.01, 0.2)
        self.last_tick_time = now

        elapsed = now - self.state_enter_time
        ball_visible = (now - self.last_ball_seen_time) < 0.75 and self.ball_size > 0.025

        # Broadcast live state for OpenCV HUD
        state_msg = String()
        state_msg.data = self.state
        self.state_pub.publish(state_msg)

        if self.state == 'SEARCH':
            # Sweep head left & right looking for the ball
            self.head_pan = 0.65 * math.sin(elapsed * 1.5)
            self.head_tilt = 0.32
            pose = standing_pose()
            pose['head_pan'] = self.head_pan
            pose['head_tilt'] = self.head_tilt
            self._publish_pose(pose, duration_sec=0.12)

            # In Gazebo sim mode, slowly spin in place if ball isn't in initial FOV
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

            # Aim slightly left of ball (+0.08) in sim so the right boot lines up cleanly
            target_x = 0.08 if self.camera_source == 'sim' else 0.0
            err_x = self.ball_x - target_x

            # Head tracking
            if self.camera_source == 'sim':
                self.head_pan = clamp(self.head_pan - 0.18 * self.ball_x, -0.8, 0.8)
                self.head_tilt = clamp(self.head_tilt + 0.20 * self.ball_y, 0.20, 1.02)
            else:
                self.head_pan = clamp(-0.55 * self.ball_x, -0.7, 0.7)
                self.head_tilt = 0.25

            # Steer body toward ball + run forward
            angular_z = clamp(-1.35 * err_x + 0.5 * self.head_pan, -0.95, 0.95)
            # Slow down slightly when turning hard or nearing kick distance
            turn_factor = max(0.35, 1.0 - 0.75 * abs(err_x))
            dist_factor = 0.55 if self.ball_size > (self.kick_size_threshold * 0.75) else 1.0
            linear_x = self.run_speed * turn_factor * dist_factor

            self._publish_cmd_vel(linear_x, angular_z)

            # Synchronized bipedal running motion
            self.gait_phase += dt * (9.5 + 3.5 * dist_factor)
            stride_scale = clamp(linear_x / max(self.run_speed, 0.1), 0.35, 1.0)
            pose = self._build_running_pose(self.gait_phase, stride_scale)
            self._publish_pose(pose, duration_sec=0.08)

            # Check kick readiness (require 3 consecutive close frames to avoid false triggers)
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
            self._publish_cmd_vel(0.0, 0.0)
            pose = self._build_victory_pose(elapsed)
            self._publish_pose(pose, duration_sec=0.09)

            if elapsed >= 5.5:
                self._set_state('COOLDOWN')

        elif self.state == 'COOLDOWN':
            self._publish_cmd_vel(0.0, 0.0)
            self._publish_pose(standing_pose(), duration_sec=0.25)

            # Ready to play again once cooldown finishes (and in USB mode, once ball is moved back)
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
