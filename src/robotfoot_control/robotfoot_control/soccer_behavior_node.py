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

# Fixed camera geometry for exact ground-plane (dx, dy) ball localization in sim mode:
#   Camera mounted on head_link at x=+0.035 m, z=0.417 m; ball radius=0.075 m -> dz=0.342 m
#   Locked head_tilt=0.70 rad (~40 deg down) with hfov=1.25 rad keeps ball visible from 1.45 m down to 0.17 m!
CAM_X_OFFSET = 0.035
CAM_DZ = 0.417 - 0.075
CAM_HFOV = 1.25
CAM_TAN_H = math.tan(CAM_HFOV / 2.0)
CAM_TAN_V = CAM_TAN_H * (480.0 / 640.0)
LOCKED_HEAD_TILT = 0.70

# Ideal standing position of robot relative to ball center for a clean right-foot strike:
#   Ball center at x = +0.20 m in front of robot, y = -0.037 m directly ahead of the right boot!
TARGET_KICK_DX = 0.20
TARGET_KICK_DY = -0.037


def clamp(val: float, low: float, high: float) -> float:
    return max(low, min(high, val))


def make_duration(seconds: float) -> Duration:
    sec = int(seconds)
    nanosec = int((seconds - sec) * 1e9)
    return Duration(sec=sec, nanosec=nanosec)


def standing_pose(head_pan: float = 0.0, head_tilt: float = LOCKED_HEAD_TILT) -> Dict[str, float]:
    """Balanced athletic stance for the 14-DOF SolidWorks RobotFoot."""
    pose = {name: 0.0 for name in JOINT_NAMES}
    pose['head_pan'] = head_pan
    pose['head_tilt'] = head_tilt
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
      SEARCH -> RUN_TO_BALL -> ALIGN_KICK -> SHOOT -> VICTORY -> COOLDOWN -> SEARCH

    Fixes standing precision & kicking power:
      - Locks head_pan=0, head_tilt=0.70 rad during approach/alignment (zero oscillation!)
      - Computes exact ground-plane ball position (dx, dy) in meters in sim mode
      - Dedicated ALIGN_KICK state uses holonomic (vx, vy, wz) to stand at the exact kick spot
        (dx = 0.20 m, dy = -0.037 m directly behind the right boot) and stop cleanly
      - Publishes ONE uninterrupted multi-waypoint JointTrajectory for SHOOT so the right boot
        swings at full speed through the ball into the goal!
    """

    def __init__(self):
        super().__init__('soccer_behavior_node')

        self.declare_parameter('camera_source', 'usb')
        self.declare_parameter('kick_size_usb', 0.24)
        self.declare_parameter('run_speed', 0.42)

        self.camera_source = str(self.get_parameter('camera_source').value).lower()
        self.kick_size_usb = float(self.get_parameter('kick_size_usb').value)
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

        # Smoothed ground-plane estimate (sim mode)
        self.est_dx = 1.25
        self.est_dy = 0.0

        # State machine
        self.state = 'SEARCH'
        self.state_enter_time = time.monotonic()
        self.gait_phase = 0.0
        self.last_tick_time = time.monotonic()
        self.aligned_frames = 0
        self.kick_traj_sent = False

        # 20 Hz control loop
        self.timer = self.create_timer(0.05, self._control_loop)
        self.get_logger().info(
            f'SoccerBehaviorNode (14-DOF SolidWorks) ready | camera_source={self.camera_source} '
            f'| kick_spot=({TARGET_KICK_DX:.2f}m, {TARGET_KICK_DY:.3f}m)'
        )

    def _set_state(self, new_state: str):
        if new_state != self.state:
            self.get_logger().info(f'State transition: {self.state} -> {new_state}')
            self.state = new_state
            self.state_enter_time = time.monotonic()
            self.aligned_frames = 0
            self.kick_traj_sent = False

    def _estimate_ball_ground_xy(self, norm_x: float, norm_y: float) -> Tuple[float, float]:
        """Exact pin-hole ground-plane projection when head_pan=0, head_tilt=LOCKED_HEAD_TILT."""
        alpha = LOCKED_HEAD_TILT + math.atan(norm_y * CAM_TAN_V)
        alpha = clamp(alpha, 0.12, 1.42)
        dx_cam = CAM_DZ / math.tan(alpha)
        dx_robot = dx_cam + CAM_X_OFFSET
        # Lateral position (+Y left, -Y right); image norm_x > 0 is right -> dy < 0
        dy_robot = -norm_x * CAM_TAN_H * dx_cam
        return dx_robot, dy_robot

    def _ball_callback(self, msg: PointStamped):
        self.ball_x = float(msg.point.x)
        self.ball_y = float(msg.point.y)
        self.ball_size = float(msg.point.z)
        if self.ball_size > 0.018:
            self.last_ball_seen_time = time.monotonic()
            if self.camera_source == 'sim':
                dx, dy = self._estimate_ball_ground_xy(self.ball_x, self.ball_y)
                # Exponential smoothing removes single-frame jitter
                self.est_dx = 0.65 * self.est_dx + 0.35 * dx
                self.est_dy = 0.65 * self.est_dy + 0.35 * dy

    def _publish_cmd_vel(self, linear_x: float, linear_y: float, angular_z: float):
        twist = Twist()
        twist.linear.x = float(linear_x)
        twist.linear.y = float(linear_y)
        twist.angular.z = float(angular_z)
        self.cmd_vel_pub.publish(twist)

    def _publish_pose(self, pose: Dict[str, float], duration_sec: float = 0.10):
        traj = JointTrajectory()
        traj.joint_names = JOINT_NAMES
        pt = JointTrajectoryPoint()
        pt.positions = [float(pose[name]) for name in JOINT_NAMES]
        pt.time_from_start = make_duration(duration_sec)
        traj.points.append(pt)
        self.traj_pub.publish(traj)

    def _publish_power_kick_trajectory(self):
        """
        Publishes ONE uninterrupted 4-waypoint JointTrajectory for a full-speed right-leg kick!
        Not preempted every 50 ms, so the right boot whips through the ball at maximum speed.
        """
        # Waypoint 1 (t=0.40s): Shift weight onto left leg + cock right leg backward
        p1 = standing_pose(head_pan=0.0, head_tilt=LOCKED_HEAD_TILT)
        p1['l_hip_roll'] = 0.14
        p1['l_ankle_roll'] = -0.14
        p1['r_hip_roll'] = 0.08
        p1['r_hip_pitch'] = 0.62       # thigh back
        p1['r_knee_pitch'] = 1.15      # knee cocked back
        p1['r_ankle_pitch'] = -0.15

        # Waypoint 2 (t=0.56s -> 0.16s explosive strike!): Right boot smashes through ball center
        p2 = standing_pose(head_pan=0.0, head_tilt=LOCKED_HEAD_TILT)
        p2['l_hip_roll'] = 0.10
        p2['l_ankle_roll'] = -0.10
        p2['r_hip_roll'] = 0.02
        p2['r_hip_pitch'] = -1.08      # full forward whip
        p2['r_knee_pitch'] = 0.03      # leg snapped straight
        p2['r_ankle_pitch'] = 0.25     # flat sole angled into ball

        # Waypoint 3 (t=1.05s): Hold follow-through briefly
        p3 = standing_pose(head_pan=0.0, head_tilt=0.45)
        p3['l_hip_roll'] = 0.06
        p3['r_hip_pitch'] = -0.65
        p3['r_knee_pitch'] = 0.20
        p3['r_ankle_pitch'] = 0.05

        # Waypoint 4 (t=1.65s): Recover cleanly to standing pose
        p4 = standing_pose(head_pan=0.0, head_tilt=0.35)

        traj = JointTrajectory()
        traj.joint_names = JOINT_NAMES
        for pose, t_sec in [(p1, 0.40), (p2, 0.56), (p3, 1.05), (p4, 1.65)]:
            pt = JointTrajectoryPoint()
            pt.positions = [float(pose[name]) for name in JOINT_NAMES]
            pt.time_from_start = make_duration(t_sec)
            traj.points.append(pt)

        self.traj_pub.publish(traj)
        self.get_logger().info('Fired uninterrupted 4-waypoint right-leg POWER KICK!')

    def _build_running_pose(self, phase: float, stride_scale: float, head_pan: float = 0.0) -> Dict[str, float]:
        """Synchronized 12-DOF bipedal running gait with steady locked head tilt."""
        pose = standing_pose(head_pan=head_pan, head_tilt=LOCKED_HEAD_TILT)

        s = math.sin(phase)
        c = math.cos(phase)

        r_swing = stride_scale * s
        l_swing = -stride_scale * s

        pose['r_hip_pitch'] = -0.22 + 0.46 * r_swing
        pose['r_knee_pitch'] = 0.30 + 0.52 * max(0.0, -r_swing)
        pose['r_ankle_pitch'] = -0.12 - 0.35 * pose['r_knee_pitch'] - 0.20 * r_swing

        pose['l_hip_pitch'] = -0.22 + 0.46 * l_swing
        pose['l_knee_pitch'] = 0.30 + 0.52 * max(0.0, -l_swing)
        pose['l_ankle_pitch'] = -0.12 - 0.35 * pose['l_knee_pitch'] - 0.20 * l_swing

        pose['r_hip_roll'] = 0.05 * c * stride_scale
        pose['l_hip_roll'] = 0.05 * c * stride_scale

        return pose

    def _build_victory_pose(self, elapsed: float) -> Tuple[Dict[str, float], float]:
        """
        Celebratory 14-DOF SolidWorks RobotFoot Victory Movement:
          - Phase 1 (0.0 - 2.6s): Joyful 360-degree victory spin + knee-bounce + head cheers
          - Phase 2 (2.6 - 4.4s): Happy alternating heel-tap dance + side-to-side hip sway
          - Phase 3 (4.4 - 5.6s): Proud right-leg high-kick salute & cheer!
        """
        pose = standing_pose(head_pan=0.0, head_tilt=-0.25)

        if elapsed < 2.6:
            bounce = 0.5 * (1.0 + math.sin(elapsed * 7.5))
            pose['r_hip_pitch'] = -0.15 - 0.32 * bounce
            pose['r_knee_pitch'] = 0.30 + 0.64 * bounce
            pose['r_ankle_pitch'] = -0.15 - 0.32 * bounce

            pose['l_hip_pitch'] = -0.15 - 0.32 * bounce
            pose['l_knee_pitch'] = 0.30 + 0.64 * bounce
            pose['l_ankle_pitch'] = -0.15 - 0.32 * bounce

            pose['head_tilt'] = -0.35 + 0.20 * math.sin(elapsed * 7.5)
            pose['head_pan'] = 0.45 * math.sin(elapsed * 4.0)
            return pose, 2.45

        if elapsed < 4.4:
            t2 = elapsed - 2.6
            sway = math.sin(t2 * 5.5)
            pose['r_hip_roll'] = 0.20 * sway
            pose['l_hip_roll'] = 0.20 * sway
            pose['r_ankle_roll'] = -0.20 * sway
            pose['l_ankle_roll'] = -0.20 * sway

            pose['r_hip_pitch'] = -0.20 - 0.40 * max(0.0, sway)
            pose['r_knee_pitch'] = 0.30 + 0.70 * max(0.0, sway)
            pose['l_hip_pitch'] = -0.20 - 0.40 * max(0.0, -sway)
            pose['l_knee_pitch'] = 0.30 + 0.70 * max(0.0, -sway)

            pose['head_pan'] = 0.55 * sway
            pose['head_tilt'] = -0.25
            return pose, 0.0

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
        ball_visible = (now - self.last_ball_seen_time) < 0.75 and self.ball_size > 0.018

        # Publish human-readable status (shown on the OpenCV HUD)
        state_msg = String()
        if self.camera_source == 'sim' and self.state in ('RUN_TO_BALL', 'ALIGN_KICK'):
            state_msg.data = f'{self.state} (dx={self.est_dx:.2f}m dy={self.est_dy:+.2f}m)'
        else:
            state_msg.data = self.state
        self.state_pub.publish(state_msg)

        # ==================== 1. SEARCH ====================
        if self.state == 'SEARCH':
            # Look straight ahead first for 2.0 s before sweeping head
            if elapsed < 2.0:
                pan = 0.0
                wz = 0.0
            else:
                pan = 0.55 * math.sin((elapsed - 2.0) * 1.2)
                wz = 0.30 if (self.camera_source == 'sim' and elapsed > 5.0) else 0.0

            self._publish_cmd_vel(0.0, 0.0, wz)
            self._publish_pose(standing_pose(head_pan=pan, head_tilt=LOCKED_HEAD_TILT), duration_sec=0.12)

            if ball_visible and elapsed >= 0.45:
                # Re-seed smoothed estimate once head_tilt has settled at LOCKED_HEAD_TILT
                if self.camera_source == 'sim':
                    self.est_dx, self.est_dy = self._estimate_ball_ground_xy(self.ball_x, self.ball_y)
                self._set_state('RUN_TO_BALL')

        # ==================== 2. RUN_TO_BALL ====================
        elif self.state == 'RUN_TO_BALL':
            if not ball_visible:
                self._publish_cmd_vel(0.0, 0.0, 0.0)
                self._set_state('SEARCH')
                return

            if self.camera_source == 'sim':
                # Head stays locked straight ahead (zero oscillation!)
                err_y = self.est_dy - TARGET_KICK_DY
                angular_z = clamp(1.4 * math.atan2(err_y, max(self.est_dx, 0.25)), -0.75, 0.75)
                turn_scale = max(0.35, 1.0 - 0.8 * abs(angular_z))
                linear_x = self.run_speed * turn_scale
                linear_y = clamp(0.6 * err_y, -0.10, 0.10)

                self._publish_cmd_vel(linear_x, linear_y, angular_z)

                self.gait_phase += dt * 11.0
                pose = self._build_running_pose(self.gait_phase, clamp(linear_x / self.run_speed, 0.4, 1.0), head_pan=0.0)
                self._publish_pose(pose, duration_sec=0.08)

                # Enter precision ALIGN_KICK once within 0.42 m of the ball
                if self.est_dx <= 0.42:
                    self._set_state('ALIGN_KICK')
            else:
                # USB webcam mode: steer left/right & run forward; enter ALIGN_KICK when ball is close
                angular_z = clamp(-1.15 * self.ball_x, -0.85, 0.85)
                linear_x = self.run_speed * max(0.35, 1.0 - 0.7 * abs(self.ball_x))
                self._publish_cmd_vel(linear_x, 0.0, angular_z)

                self.gait_phase += dt * 11.0
                pose = self._build_running_pose(
                    self.gait_phase, clamp(linear_x / self.run_speed, 0.4, 1.0),
                    head_pan=clamp(-0.45 * self.ball_x, -0.6, 0.6),
                )
                self._publish_pose(pose, duration_sec=0.08)

                if self.ball_size >= self.kick_size_usb and abs(self.ball_x) < 0.45:
                    self.aligned_frames += 1
                else:
                    self.aligned_frames = max(0, self.aligned_frames - 1)

                if self.aligned_frames >= 3:
                    self._publish_cmd_vel(0.0, 0.0, 0.0)
                    self._set_state('ALIGN_KICK')

        # ==================== 3. ALIGN_KICK (DEFINE EXACT STANDING SPOT) ====================
        elif self.state == 'ALIGN_KICK':
            if self.camera_source == 'sim':
                if not ball_visible:
                    # If ball just rolled right under toes while very close, still shoot!
                    if self.est_dx <= 0.26:
                        self._publish_cmd_vel(0.0, 0.0, 0.0)
                        self._set_state('SHOOT')
                    else:
                        self._publish_cmd_vel(0.0, 0.0, 0.0)
                        self._set_state('SEARCH')
                    return

                if self.est_dx > 0.55:
                    self._set_state('RUN_TO_BALL')
                    return

                err_x = self.est_dx - TARGET_KICK_DX      # >0 means ball is too far -> move forward
                err_y = self.est_dy - TARGET_KICK_DY      # >0 means ball is to our left -> sidestep left

                # Holonomic precision standing positioning (moves smoothly to exact kick spot!)
                vx = clamp(1.35 * err_x, -0.14, 0.22)
                vy = clamp(1.65 * err_y, -0.16, 0.16)
                wz = clamp(0.45 * err_y, -0.20, 0.20)

                in_spot = abs(err_x) < 0.035 and abs(err_y) < 0.035

                if in_spot:
                    # Dead stop at exact standing spot!
                    self._publish_cmd_vel(0.0, 0.0, 0.0)
                    self._publish_pose(standing_pose(head_pan=0.0, head_tilt=LOCKED_HEAD_TILT), duration_sec=0.10)
                    self.aligned_frames += 1
                else:
                    self._publish_cmd_vel(vx, vy, wz)
                    # Gentle shuffle steps while positioning
                    speed = math.hypot(vx, vy)
                    self.gait_phase += dt * 7.5
                    pose = self._build_running_pose(self.gait_phase, clamp(speed * 2.2, 0.15, 0.45), head_pan=0.0)
                    self._publish_pose(pose, duration_sec=0.09)
                    self.aligned_frames = 0

                # Fire SHOOT once settled in spot for 3 ticks (0.15s) or safe close timeout
                if self.aligned_frames >= 3 or (elapsed > 3.5 and self.est_dx < 0.27 and abs(err_y) < 0.06):
                    self._publish_cmd_vel(0.0, 0.0, 0.0)
                    self.get_logger().info(
                        f'Standing spot locked! dx={self.est_dx:.3f}m, dy={self.est_dy:+.3f}m -> SHOOTING!'
                    )
                    self._set_state('SHOOT')
            else:
                # USB webcam mode: plant both feet cleanly for 0.35 s, then shoot!
                self._publish_cmd_vel(0.0, 0.0, 0.0)
                self._publish_pose(standing_pose(head_pan=0.0, head_tilt=LOCKED_HEAD_TILT), duration_sec=0.15)
                if elapsed >= 0.35:
                    self._set_state('SHOOT')

        # ==================== 4. SHOOT (UNINTERRUPTED POWER KICK) ====================
        elif self.state == 'SHOOT':
            # Keep body completely planted while firing ONE multi-point kick trajectory
            self._publish_cmd_vel(0.0, 0.0, 0.0)
            if not self.kick_traj_sent:
                self._publish_power_kick_trajectory()
                self.kick_traj_sent = True

            if elapsed >= 1.85:
                self._set_state('VICTORY')

        # ==================== 5. VICTORY ====================
        elif self.state == 'VICTORY':
            pose, wz = self._build_victory_pose(elapsed)
            self._publish_cmd_vel(0.0, 0.0, wz)
            self._publish_pose(pose, duration_sec=0.09)

            if elapsed >= 5.6:
                self._publish_cmd_vel(0.0, 0.0, 0.0)
                self._set_state('COOLDOWN')

        # ==================== 6. COOLDOWN ====================
        elif self.state == 'COOLDOWN':
            self._publish_cmd_vel(0.0, 0.0, 0.0)
            self._publish_pose(standing_pose(head_pan=0.0, head_tilt=LOCKED_HEAD_TILT), duration_sec=0.25)

            if elapsed >= 3.0:
                if self.camera_source == 'usb' and self.ball_size >= self.kick_size_usb:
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
        node._publish_cmd_vel(0.0, 0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
