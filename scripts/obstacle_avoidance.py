#!/usr/bin/env python3
"""
Node: obstacle_avoidance.py
Project: Smart Autonomous Patrol Rover (50x50m Metropolis & Dynamic Speed Edition)
Author: Nguyen Tien Dat (ID: 24IT329 - Class: 24GIT1 - VKU Da Nang)

Key Features:
  1. FSM States: FORWARD -> BACKING -> TURNING (+ interactive PAUSED override).
  2. Wide Speed Range: Default 0.65 m/s, adjustable live from 0.10 to 2.00 m/s
     via GUI/CLI speed_controller.py (/patrol_speed_cmd) or ROS 2 Dynamic Parameters
     (patrol_speed / forward_speed / paused).
  3. Velocity-Adaptive Safe Distance: Automatically expands braking & resume
     distances as speed increases up to 2.0 m/s (paired with 8.0m laser range)
     so the rover never overshoots or penetrates obstacles at high speed.
  4. Strict inf / nan / <= min_range Sanitization: Clamps NaN, <= min_range, and
     close-contact penetration inf to 0.0 m while keeping > 8.0m open avenues valid.
  5. Publishes live JSON telemetry on /patrol_status (10 Hz) for speed_controller.py.
"""

import json
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry


class PatrolFSMController(Node):
    """Adaptive high-speed Finite State Machine controller for Patrol Rover."""

    STATE_FORWARD = 'FORWARD'
    STATE_BACKING = 'BACKING'
    STATE_TURNING = 'TURNING'

    MIN_SPEED = 0.10
    MAX_SPEED = 2.00

    def __init__(self):
        super().__init__('patrol_fsm_controller')

        # ROS 2 Dynamic Parameters
        self.declare_parameter('patrol_speed', 0.65)         # m/s (default 0.65, max 2.00)
        self.declare_parameter('forward_speed', 0.65)        # alias kept for compatibility
        self.declare_parameter('paused', False)              # Pause / Resume toggle
        self.declare_parameter('base_safe_distance', 0.85)   # m at <= 0.5 m/s
        self.declare_parameter('critical_distance', 0.38)    # m emergency close-contact
        self.declare_parameter('backup_speed', -0.38)        # m/s base reverse speed
        self.declare_parameter('turn_speed', 1.55)           # rad/s base rotation speed
        self.declare_parameter('backup_duration', 0.60)      # seconds
        self.declare_parameter('min_turn_duration', 0.42)    # seconds
        self.declare_parameter('max_turn_duration', 3.40)    # seconds

        self.patrol_speed = self.clamp_speed(
            float(self.get_parameter('patrol_speed').value)
        )
        self.paused = bool(self.get_parameter('paused').value)
        self.base_safe_distance = float(self.get_parameter('base_safe_distance').value)
        self.critical_distance = float(self.get_parameter('critical_distance').value)
        self.backup_speed = float(self.get_parameter('backup_speed').value)
        self.turn_speed = float(self.get_parameter('turn_speed').value)
        self.backup_duration = float(self.get_parameter('backup_duration').value)
        self.min_turn_duration = float(self.get_parameter('min_turn_duration').value)
        self.max_turn_duration = float(self.get_parameter('max_turn_duration').value)

        self.add_on_set_parameters_callback(self.on_parameter_change)

        # Publishers & Subscribers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/patrol_status', 10)

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data,
        )
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10,
        )
        self.ctrl_sub = self.create_subscription(
            String,
            '/patrol_speed_cmd',
            self.speed_cmd_callback,
            10,
        )

        # FSM internal state
        self.state = self.STATE_FORWARD
        self.state_enter_time = self.now_sec()
        self.turn_direction = 1.0  # +1.0 = Left (CCW), -1.0 = Right (CW)

        # Sanitized laser sector distances (8.0m max range)
        self.latest_scan_time = None
        self.min_front = 8.0
        self.min_left = 8.0
        self.min_right = 8.0
        self.avg_left = 8.0
        self.avg_right = 8.0
        self.prev_raw_min = 8.0

        # Actual commanded velocities for live telemetry display
        self.last_cmd_linear = 0.0
        self.last_cmd_angular = 0.0

        # Odometry anti-stuck watchdog
        self.odom_pose = None
        self.progress_anchor_pose = None
        self.progress_anchor_time = 0.0
        self.consecutive_escapes = 0

        # 25 Hz control loop (0.04s) for responsive high-speed braking + 10 Hz telemetry
        self.timer = self.create_timer(0.04, self.control_loop)
        self.status_timer = self.create_timer(0.10, self.publish_status)
        self.last_log_time = 0.0

        self.get_logger().info(
            '=== Metropolis Smart Patrol Rover FSM Ready ===\n'
            f'  Initial Speed: {self.patrol_speed:.2f} m/s (Range: {self.MIN_SPEED:.2f} - {self.MAX_SPEED:.2f} m/s)\n'
            f'  Adaptive Safe Distance Base: {self.base_safe_distance:.2f} m | Laser Max: 8.0 m'
        )

    def clamp_speed(self, val: float) -> float:
        return max(self.MIN_SPEED, min(self.MAX_SPEED, round(val, 2)))

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def adaptive_thresholds(self):
        """
        Compute speed-scaled braking & resume distances so high speeds (1.5 - 2.0 m/s)
        initiate deceleration early enough to never collide or penetrate obstacles.
        """
        extra = 0.58 * max(0.0, self.patrol_speed - 0.50)
        trigger = self.base_safe_distance + extra
        resume = trigger + 0.35 + 0.12 * max(0.0, self.patrol_speed - 0.50)
        return trigger, resume

    def on_parameter_change(self, params) -> SetParametersResult:
        for p in params:
            if p.name in ('patrol_speed', 'forward_speed'):
                self.patrol_speed = self.clamp_speed(float(p.value))
                self.get_logger().info(
                    f'[SPEED] Updated patrol_speed = {self.patrol_speed:.2f} m/s'
                )
            elif p.name == 'paused':
                self.paused = bool(p.value)
                state_txt = 'PAUSED (Emergency/User Stop)' if self.paused else f'RESUMED ({self.state})'
                self.get_logger().info(f'[CONTROL] Rover {state_txt}')
            elif hasattr(self, p.name):
                setattr(self, p.name, float(p.value))
        return SetParametersResult(successful=True)

    def speed_cmd_callback(self, msg: String) -> None:
        """Handle instant button/hotkey commands from speed_controller.py."""
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        action = data.get('action', '')
        if action == 'delta':
            self.patrol_speed = self.clamp_speed(
                self.patrol_speed + float(data.get('value', 0.0))
            )
            self.get_logger().info(
                f'[SPEED CTRL] Target speed -> {self.patrol_speed:.2f} m/s'
            )
        elif action == 'set':
            self.patrol_speed = self.clamp_speed(float(data.get('value', 0.65)))
            self.get_logger().info(
                f'[SPEED CTRL] Preset speed -> {self.patrol_speed:.2f} m/s'
            )
        elif action == 'toggle_pause':
            self.paused = not self.paused
            if self.paused:
                self.stop_rover()
            else:
                self.progress_anchor_time = self.now_sec()
                self.progress_anchor_pose = self.odom_pose
            self.get_logger().info(
                f'[SPEED CTRL] {"PAUSED" if self.paused else "RESUMED"} patrol!'
            )
        elif action == 'pause':
            self.paused = bool(data.get('value', True))
            if self.paused:
                self.stop_rover()

    def odom_callback(self, msg: Odometry) -> None:
        pos = msg.pose.pose.position
        self.odom_pose = (pos.x, pos.y)
        if self.progress_anchor_pose is None:
            self.progress_anchor_pose = self.odom_pose
            self.progress_anchor_time = self.now_sec()

    def sanitize_scan(self, msg: LaserScan) -> list:
        """
        Strict edge-case sanitization for 8.0m laser in 50x50m Metropolis:
          - NaN or r <= range_min -> clamped strictly to 0.0 m (close-contact obstacle).
          - +inf / -inf:
            * Full-beam wall contact blackout OR neighbor ray (< 0.24m) penetration -> 0.0 m.
            * Genuine open boulevard beyond 8.0m -> range_max (8.0m).
        """
        r_min = max(msg.range_min, 0.05)
        r_max = msg.range_max if (math.isfinite(msg.range_max) and msg.range_max > 0.0) else 8.0
        raw = list(msg.ranges)
        n = len(raw)

        ultra_close = [
            (math.isnan(r) or (math.isfinite(r) and r < 0.24))
            for r in raw
        ]
        has_any_finite_valid = any(
            (math.isfinite(r) and r > r_min) for r in raw
        )
        full_wall_penetration = (not has_any_finite_valid) and (self.prev_raw_min < 0.55)

        cleaned = []
        for i, r in enumerate(raw):
            if math.isnan(r) or (math.isfinite(r) and r <= r_min):
                cleaned.append(0.0)
            elif math.isinf(r):
                lo = max(0, i - 4)
                hi = min(n, i + 5)
                if full_wall_penetration or any(ultra_close[lo:hi]):
                    cleaned.append(0.0)
                else:
                    cleaned.append(r_max)
            else:
                cleaned.append(min(r, r_max))

        self.prev_raw_min = min(cleaned) if cleaned else 0.0
        return cleaned

    def scan_callback(self, msg: LaserScan) -> None:
        if not msg.ranges:
            return

        cleaned = self.sanitize_scan(msg)
        n = len(cleaned)
        third = max(1, n // 3)

        right_sector = cleaned[:third]
        left_sector = cleaned[n - third:]

        self.min_right = min(right_sector)
        self.min_front = min(cleaned)
        self.min_left = min(left_sector)
        self.avg_right = sum(right_sector) / len(right_sector)
        self.avg_left = sum(left_sector) / len(left_sector)
        self.latest_scan_time = self.now_sec()

    def transition_to(self, new_state: str, reason: str) -> None:
        old_state = self.state
        self.state = new_state
        self.state_enter_time = self.now_sec()

        if new_state == self.STATE_FORWARD and self.odom_pose is not None:
            self.progress_anchor_pose = self.odom_pose
            self.progress_anchor_time = self.state_enter_time

        self.get_logger().info(
            f'[FSM] {old_state} -> {new_state} | {reason} | '
            f'v_set={self.patrol_speed:.2f}m/s | d_min={self.min_front:.2f}m '
            f'(L={self.min_left:.2f}m, R={self.min_right:.2f}m)'
        )

    def select_best_turn_direction(self) -> float:
        if self.consecutive_escapes >= 2:
            return self.turn_direction
        diff = self.avg_left - self.avg_right
        if abs(diff) < 0.10:
            return 1.0 if self.min_left >= self.min_right else -1.0
        return 1.0 if diff > 0.0 else -1.0

    def check_physical_stuck_watchdog(self, now: float) -> bool:
        if self.paused or self.odom_pose is None or self.progress_anchor_pose is None:
            return False
        if self.progress_anchor_time <= 0.0:
            self.progress_anchor_pose = self.odom_pose
            self.progress_anchor_time = now
            return False
        elapsed = now - self.progress_anchor_time
        if elapsed < 2.5:
            return False

        dx = self.odom_pose[0] - self.progress_anchor_pose[0]
        dy = self.odom_pose[1] - self.progress_anchor_pose[1]
        moved = math.hypot(dx, dy)
        self.progress_anchor_pose = self.odom_pose
        self.progress_anchor_time = now

        if moved < 0.08:
            return True
        if moved > 0.40:
            self.consecutive_escapes = 0
        return False

    def control_loop(self) -> None:
        now = self.now_sec()
        cmd = Twist()

        # 0. User Pause Override
        if self.paused:
            self.last_cmd_linear = 0.0
            self.last_cmd_angular = 0.0
            self.cmd_pub.publish(cmd)
            return

        # Fail-safe stop if /scan has not arrived yet
        if self.latest_scan_time is None or (now - self.latest_scan_time) > 1.5:
            if (now - self.last_log_time) > 2.5:
                self.get_logger().warn('Waiting for /scan LaserScan data... Holding stopped.')
                self.last_log_time = now
            self.last_cmd_linear = 0.0
            self.last_cmd_angular = 0.0
            self.cmd_pub.publish(cmd)
            return

        trigger_dist, resume_dist = self.adaptive_thresholds()
        elapsed_in_state = now - self.state_enter_time

        # =====================================================================
        # STATE 1: FORWARD (Adaptive High-Speed Cruise + Smooth Braking Curve)
        # =====================================================================
        if self.state == self.STATE_FORWARD:
            if self.min_front <= trigger_dist:
                self.consecutive_escapes += 1
                self.turn_direction = self.select_best_turn_direction()
                self.transition_to(
                    self.STATE_BACKING,
                    f'Obstacle at {self.min_front:.2f}m <= safe_dist {trigger_dist:.2f}m',
                )
            elif self.check_physical_stuck_watchdog(now):
                self.consecutive_escapes += 2
                self.turn_direction = self.select_best_turn_direction()
                self.transition_to(
                    self.STATE_BACKING,
                    'Odometry anti-stuck watchdog triggered',
                )
            else:
                # Progressive pre-braking zone when obstacle enters [trigger_dist, trigger_dist + 1.0m]
                caution_zone = trigger_dist + 1.00
                if self.min_front < caution_zone:
                    ratio = max(0.0, (self.min_front - trigger_dist) / 1.00)
                    speed_scale = 0.45 + 0.55 * ratio
                else:
                    speed_scale = 1.0

                cmd.linear.x = self.patrol_speed * speed_scale

                # Proportional gentle steering away from closer side curb/vehicle
                side_margin = trigger_dist + 0.40
                steer_rate = min(0.85, 0.35 + 0.22 * self.patrol_speed)
                if self.min_left < side_margin and self.min_left < self.min_right:
                    cmd.angular.z = -steer_rate
                elif self.min_right < side_margin and self.min_right < self.min_left:
                    cmd.angular.z = steer_rate

                if (now - self.last_log_time) > 2.0:
                    self.get_logger().info(
                        f'[PATROL] State=FORWARD | v={cmd.linear.x:.2f}/{self.patrol_speed:.2f}m/s | '
                        f'safe={trigger_dist:.2f}m | d_min={self.min_front:.2f}m '
                        f'(L={self.min_left:.2f}m, R={self.min_right:.2f}m)'
                    )
                    self.last_log_time = now

        # =====================================================================
        # STATE 2: BACKING
        # =====================================================================
        elif self.state == self.STATE_BACKING:
            rev_speed = -min(0.60, max(abs(self.backup_speed), 0.35 * self.patrol_speed))
            cmd.linear.x = rev_speed
            cmd.angular.z = 0.0

            done_backing = (
                elapsed_in_state >= self.backup_duration
                and (self.min_front > self.critical_distance or elapsed_in_state >= 2.0)
            )
            if done_backing:
                self.turn_direction = self.select_best_turn_direction()
                dir_label = 'LEFT (+CCW)' if self.turn_direction > 0 else 'RIGHT (-CW)'
                self.transition_to(
                    self.STATE_TURNING,
                    f'Backed up ({elapsed_in_state:.2f}s) -> turning {dir_label}',
                )

        # =====================================================================
        # STATE 3: TURNING
        # =====================================================================
        elif self.state == self.STATE_TURNING:
            eff_turn = min(2.20, max(self.turn_speed, 1.10 + 0.45 * self.patrol_speed))
            cmd.linear.x = 0.0
            cmd.angular.z = self.turn_direction * eff_turn

            if elapsed_in_state >= self.min_turn_duration and self.min_front >= resume_dist:
                self.transition_to(
                    self.STATE_FORWARD,
                    f'Corridor clear ({self.min_front:.2f}m >= {resume_dist:.2f}m)',
                )
            elif elapsed_in_state >= self.max_turn_duration:
                if self.min_front > (trigger_dist + 0.10):
                    self.consecutive_escapes = 0
                    self.transition_to(
                        self.STATE_FORWARD,
                        f'Turn timeout -> threading gap ({self.min_front:.2f}m)',
                    )
                else:
                    self.turn_direction *= -1.0
                    self.transition_to(
                        self.STATE_BACKING,
                        'Tight dead-end timeout -> reversing & flipping turn',
                    )

        self.last_cmd_linear = cmd.linear.x
        self.last_cmd_angular = cmd.angular.z
        self.cmd_pub.publish(cmd)

    def publish_status(self) -> None:
        trigger_dist, _ = self.adaptive_thresholds()
        payload = {
            'state': 'PAUSED' if self.paused else self.state,
            'fsm_raw_state': self.state,
            'paused': self.paused,
            'target_speed': round(self.patrol_speed, 2),
            'actual_speed': round(self.last_cmd_linear, 2),
            'angular_z': round(self.last_cmd_angular, 2),
            'min_dist': round(self.min_front, 2),
            'left_dist': round(self.min_left, 2),
            'right_dist': round(self.min_right, 2),
            'safe_dist': round(trigger_dist, 2),
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.status_pub.publish(msg)

    def stop_rover(self) -> None:
        self.last_cmd_linear = 0.0
        self.last_cmd_angular = 0.0
        self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = PatrolFSMController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down Patrol FSM Controller -> Stopping rover.')
    finally:
        node.stop_rover()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
