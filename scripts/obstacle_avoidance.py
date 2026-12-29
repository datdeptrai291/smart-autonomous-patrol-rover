#!/usr/bin/env python3
"""
Node: obstacle_avoidance.py
Project: Smart Autonomous Patrol Rover (360 LiDAR + Waypoint Route + Vision-Fused FSM)
Author: Nguyen Tien Dat (ID: 24IT329 - Class: 24GIT1 - VKU Da Nang)

Key Capabilities:
  1. 360-Degree Planar LiDAR Processing (/scan):
     - Angle-aware sector extraction supporting both 360-deg ([-pi, +pi], 180 rays)
       and planar front-fan scans, with strict per-ray inf / NaN / <= min_range sanitization.
     - Rear-sector collision guard (|angle| >= 2.45 rad) prevents backing into walls/cars.
  2. Scheduled 9-Waypoint Urban Patrol Route (with Live ROUTE <-> FREE Toggle):
     - Closed-loop /odom (x, y, yaw) heading pursuit across all 4 districts & roundabout,
       blended seamlessly with local obstacle repulsion & post-turn bypass window.
  3. Vision + LiDAR Context-Aware FSM (/vision_detection + /scan):
     - YIELD_PEDESTRIAN : Stops & waits politely when AI Camera + LiDAR detects a pedestrian.
     - BACKING -> TURNING: Reverses & steers around static obstacles, cones, cars, or dropped boxes.
     - PAUSED           : Instant emergency stop from GUI or Spacebar.
  4. Velocity-Adaptive Braking Envelope (0.10 - 2.00 m/s) + Anti-Stuck Odometry Watchdog.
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


def wrap_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class PatrolFSMController(Node):
    """Hybrid Waypoint Route + Vision-Fused Adaptive FSM Controller."""

    STATE_FORWARD = 'FORWARD'
    STATE_YIELD = 'YIELD_PED'
    STATE_BACKING = 'BACKING'
    STATE_TURNING = 'TURNING'

    MIN_SPEED = 0.10
    MAX_SPEED = 2.00

    # 9-Waypoint Grand Urban Patrol Circuit around 50m x 50m Metropolis
    WAYPOINTS = [
        (5.2, 0.5, 'WP1: Vach Qua Duong Tay'),
        (6.8, -4.2, 'WP2: Vong Xoay Tay-Nam'),
        (13.8, -4.2, 'WP3: Vong Xoay Dong-Nam'),
        (15.4, 1.0, 'WP4: Cong Truong & Cong Vien'),
        (13.2, 4.4, 'WP5: Vong Xoay Dong-Bac'),
        (9.2, 8.5, 'WP6: Dai Lo Phia Bac'),
        (9.2, 22.0, 'WP7: Khu Cao Tang Bac'),
        (-12.0, 22.0, 'WP8: Vanh Dai Phia Tay'),
        (-12.0, 0.0, 'WP9: Tram Xe Buyt Tay'),
    ]

    def __init__(self):
        super().__init__('patrol_fsm_controller')

        # ROS 2 Dynamic Parameters
        self.declare_parameter('patrol_speed', 0.65)
        self.declare_parameter('forward_speed', 0.65)
        self.declare_parameter('paused', False)
        self.declare_parameter('nav_mode', 'ROUTE')          # 'ROUTE' or 'FREE'
        self.declare_parameter('base_safe_distance', 0.85)
        self.declare_parameter('critical_distance', 0.38)
        self.declare_parameter('backup_speed', -0.38)
        self.declare_parameter('turn_speed', 1.55)
        self.declare_parameter('backup_duration', 0.60)
        self.declare_parameter('min_turn_duration', 0.42)
        self.declare_parameter('max_turn_duration', 3.40)

        self.patrol_speed = self.clamp_speed(float(self.get_parameter('patrol_speed').value))
        self.paused = bool(self.get_parameter('paused').value)
        self.nav_mode = str(self.get_parameter('nav_mode').value).upper()
        if self.nav_mode not in ('ROUTE', 'FREE'):
            self.nav_mode = 'ROUTE'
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
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )
        self.ctrl_sub = self.create_subscription(
            String, '/patrol_speed_cmd', self.speed_cmd_callback, 10
        )
        self.vision_sub = self.create_subscription(
            String, '/vision_detection', self.vision_callback, 10
        )

        # FSM internal state
        self.state = self.STATE_FORWARD
        self.state_enter_time = self.now_sec()
        self.turn_direction = 1.0
        self.bypass_until = 0.0

        # Waypoint navigation state
        self.wp_index = 0
        self.wp_enter_time = self.now_sec()
        self.odom_pose = None
        self.odom_yaw = 0.0
        self.wp_dist = 0.0
        self.wp_heading_err = 0.0

        # 360-degree sanitized laser sector distances (8.0m max)
        self.latest_scan_time = None
        self.min_front = 8.0
        self.min_left = 8.0
        self.min_right = 8.0
        self.min_rear = 8.0
        self.avg_left = 8.0
        self.avg_right = 8.0
        self.prev_front_min = 8.0

        # Vision fusion state
        self.vision_class = 'CLEAR'
        self.vision_dist = 8.0
        self.vision_snapshots = 0
        self.vision_stamp = 0.0

        # Commanded velocity & anti-stuck watchdog
        self.last_cmd_linear = 0.0
        self.last_cmd_angular = 0.0
        self.progress_anchor_pose = None
        self.progress_anchor_time = 0.0
        self.consecutive_escapes = 0

        self.timer = self.create_timer(0.04, self.control_loop)
        self.status_timer = self.create_timer(0.10, self.publish_status)
        self.last_log_time = 0.0

        self.get_logger().info(
            '=== Metropolis 360-LiDAR + Waypoint + Vision-Fused Patrol Controller Ready ===\n'
            f'  Speed: {self.patrol_speed:.2f} m/s | Mode: {self.nav_mode} ({len(self.WAYPOINTS)} Waypoints)'
        )

    def clamp_speed(self, val: float) -> float:
        return max(self.MIN_SPEED, min(self.MAX_SPEED, round(val, 2)))

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def adaptive_thresholds(self):
        extra = 0.58 * max(0.0, self.patrol_speed - 0.50)
        trigger = self.base_safe_distance + extra
        resume = trigger + 0.35 + 0.12 * max(0.0, self.patrol_speed - 0.50)
        return trigger, resume

    def on_parameter_change(self, params) -> SetParametersResult:
        for p in params:
            if p.name in ('patrol_speed', 'forward_speed'):
                self.patrol_speed = self.clamp_speed(float(p.value))
            elif p.name == 'paused':
                self.paused = bool(p.value)
            elif p.name == 'nav_mode':
                val = str(p.value).upper()
                if val in ('ROUTE', 'FREE'):
                    self.nav_mode = val
            elif hasattr(self, p.name):
                setattr(self, p.name, float(p.value))
        return SetParametersResult(successful=True)

    def vision_callback(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            self.vision_class = str(data.get('primary_class', 'CLEAR'))
            self.vision_dist = float(data.get('distance', 8.0))
            self.vision_snapshots = int(data.get('snapshots', self.vision_snapshots))
            self.vision_stamp = self.now_sec()
        except (json.JSONDecodeError, ValueError, TypeError):
            pass

    def speed_cmd_callback(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        action = data.get('action', '')
        if action == 'delta':
            self.patrol_speed = self.clamp_speed(self.patrol_speed + float(data.get('value', 0.0)))
            self.get_logger().info(f'[SPEED CTRL] Target speed -> {self.patrol_speed:.2f} m/s')
        elif action == 'set':
            self.patrol_speed = self.clamp_speed(float(data.get('value', 0.65)))
            self.get_logger().info(f'[SPEED CTRL] Preset speed -> {self.patrol_speed:.2f} m/s')
        elif action == 'toggle_pause':
            self.paused = not self.paused
            if self.paused:
                self.stop_rover()
            else:
                self.progress_anchor_time = self.now_sec()
                self.progress_anchor_pose = self.odom_pose
            self.get_logger().info(f'[SPEED CTRL] {"PAUSED" if self.paused else "RESUMED"} patrol!')
        elif action == 'toggle_mode':
            self.nav_mode = 'FREE' if self.nav_mode == 'ROUTE' else 'ROUTE'
            self.wp_enter_time = self.now_sec()
            self.get_logger().info(f'[NAV MODE] Switched navigation mode -> {self.nav_mode}')
        elif action == 'next_wp':
            self.wp_index = (self.wp_index + 1) % len(self.WAYPOINTS)
            self.wp_enter_time = self.now_sec()
            self.get_logger().info(f'[ROUTE] Manual advance -> {self.WAYPOINTS[self.wp_index][2]}')
        elif action == 'pause':
            self.paused = bool(data.get('value', True))
            if self.paused:
                self.stop_rover()

    def odom_callback(self, msg: Odometry) -> None:
        pos = msg.pose.pose.position
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.odom_yaw = math.atan2(siny_cosp, cosy_cosp)
        self.odom_pose = (pos.x, pos.y)

        if self.progress_anchor_pose is None:
            self.progress_anchor_pose = self.odom_pose
            self.progress_anchor_time = self.now_sec()
            self.wp_enter_time = self.now_sec()

        # Update Waypoint distance & heading error
        wp_x, wp_y, wp_name = self.WAYPOINTS[self.wp_index]
        dx = wp_x - pos.x
        dy = wp_y - pos.y
        self.wp_dist = math.hypot(dx, dy)
        self.wp_heading_err = wrap_pi(math.atan2(dy, dx) - self.odom_yaw)

        if self.nav_mode == 'ROUTE' and self.wp_dist <= 1.75:
            old_name = wp_name
            self.wp_index = (self.wp_index + 1) % len(self.WAYPOINTS)
            self.wp_enter_time = self.now_sec()
            new_name = self.WAYPOINTS[self.wp_index][2]
            self.get_logger().info(f'[ROUTE] Reached {old_name} -> Next: {new_name}')

    def sanitize_scan(self, msg: LaserScan) -> list:
        r_min = max(msg.range_min, 0.08)
        r_max = msg.range_max if (math.isfinite(msg.range_max) and msg.range_max > 0.0) else 8.0
        raw = list(msg.ranges)
        n = len(raw)

        ultra_close = [
            (math.isnan(r) or (math.isfinite(r) and r < 0.26))
            for r in raw
        ]
        cleaned = []
        for i, r in enumerate(raw):
            if math.isnan(r) or (math.isfinite(r) and r <= r_min):
                cleaned.append(0.0)
            elif math.isinf(r):
                lo = max(0, i - 3)
                hi = min(n, i + 4)
                neighbor_close = any(ultra_close[j % n] for j in range(i - 3, i + 4)) if n >= 90 else any(ultra_close[lo:hi])
                cleaned.append(0.0 if neighbor_close else r_max)
            else:
                cleaned.append(min(r, r_max))
        return cleaned

    def scan_callback(self, msg: LaserScan) -> None:
        if not msg.ranges:
            return

        cleaned = self.sanitize_scan(msg)
        r_max = msg.range_max if (math.isfinite(msg.range_max) and msg.range_max > 0.0) else 8.0

        front_vals = []
        left_vals = []
        right_vals = []
        rear_vals = []

        for i, d in enumerate(cleaned):
            ang = wrap_pi(msg.angle_min + i * msg.angle_increment)
            if -0.50 <= ang <= 0.50:
                front_vals.append(d)
            if 0.14 <= ang <= 1.05:
                left_vals.append(d)
            elif -1.05 <= ang <= -0.14:
                right_vals.append(d)
            if abs(ang) >= 2.45:
                rear_vals.append(d)

        self.min_front = min(front_vals) if front_vals else r_max
        self.min_left = min(left_vals) if left_vals else r_max
        self.min_right = min(right_vals) if right_vals else r_max
        self.min_rear = min(rear_vals) if rear_vals else r_max
        self.avg_left = (sum(left_vals) / len(left_vals)) if left_vals else r_max
        self.avg_right = (sum(right_vals) / len(right_vals)) if right_vals else r_max
        self.prev_front_min = self.min_front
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
            f'd_front={self.min_front:.2f}m (L={self.min_left:.2f}m, R={self.min_right:.2f}m, Rear={self.min_rear:.2f}m)'
        )

    def select_best_turn_direction(self) -> float:
        if self.consecutive_escapes >= 2:
            return self.turn_direction
        # Slightly bias toward active waypoint side when left/right clearance is comparable
        wp_bias = 0.22 * math.sin(self.wp_heading_err) if self.nav_mode == 'ROUTE' else 0.0
        diff = (self.avg_left - self.avg_right) + wp_bias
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

        if self.paused:
            self.last_cmd_linear = 0.0
            self.last_cmd_angular = 0.0
            self.cmd_pub.publish(cmd)
            return

        if self.latest_scan_time is None or (now - self.latest_scan_time) > 1.5:
            self.last_cmd_linear = 0.0
            self.last_cmd_angular = 0.0
            self.cmd_pub.publish(cmd)
            return

        # Auto-advance blocked waypoint if unreachable after 24s
        if self.nav_mode == 'ROUTE' and (now - self.wp_enter_time) > 24.0:
            old_wp = self.WAYPOINTS[self.wp_index][2]
            self.wp_index = (self.wp_index + 1) % len(self.WAYPOINTS)
            self.wp_enter_time = now
            self.get_logger().info(f'[ROUTE] Timeout on {old_wp} -> Advancing to {self.WAYPOINTS[self.wp_index][2]}')

        trigger_dist, resume_dist = self.adaptive_thresholds()
        elapsed_in_state = now - self.state_enter_time
        vision_fresh = (now - self.vision_stamp) < 0.85
        ped_ahead = (
            vision_fresh
            and self.vision_class == 'PEDESTRIAN'
            and self.vision_dist <= (trigger_dist + 0.55)
            and self.min_front <= (trigger_dist + 0.65)
        )

        # =====================================================================
        # STATE 1: FORWARD (Waypoint Pursuit + Vision Pedestrian Check + Braking)
        # =====================================================================
        if self.state == self.STATE_FORWARD:
            if ped_ahead and self.min_front > self.critical_distance:
                self.transition_to(
                    self.STATE_YIELD,
                    f'AI Camera detected PEDESTRIAN at {self.vision_dist:.2f}m -> Stopping to yield',
                )
            elif self.min_front <= trigger_dist:
                self.consecutive_escapes += 1
                self.turn_direction = self.select_best_turn_direction()
                self.transition_to(
                    self.STATE_BACKING,
                    f'Obstacle ({self.vision_class}) at {self.min_front:.2f}m <= safe_dist {trigger_dist:.2f}m',
                )
            elif self.check_physical_stuck_watchdog(now):
                self.consecutive_escapes += 2
                self.turn_direction = self.select_best_turn_direction()
                self.transition_to(self.STATE_BACKING, 'Odometry anti-stuck watchdog triggered')
            else:
                caution_zone = trigger_dist + 1.00
                if self.min_front < caution_zone:
                    ratio = max(0.0, (self.min_front - trigger_dist) / 1.00)
                    speed_scale = 0.45 + 0.55 * ratio
                else:
                    speed_scale = 1.0

                # Gentle slow-down during sharp waypoint turns
                if self.nav_mode == 'ROUTE' and now >= self.bypass_until and abs(self.wp_heading_err) > 0.75:
                    speed_scale = min(speed_scale, 0.68)

                cmd.linear.x = self.patrol_speed * speed_scale

                # Blend Waypoint Heading Pursuit with Proactive Side-Obstacle Repulsion
                ang_cmd = 0.0
                if self.nav_mode == 'ROUTE' and now >= self.bypass_until and self.odom_pose is not None:
                    ang_cmd = max(-1.05, min(1.05, 1.35 * self.wp_heading_err))

                side_margin = trigger_dist + 0.35
                steer_rate = min(0.95, 0.40 + 0.22 * self.patrol_speed)
                if self.min_left < side_margin and self.min_left < self.min_right:
                    ang_cmd = -steer_rate
                elif self.min_right < side_margin and self.min_right < self.min_left:
                    ang_cmd = steer_rate

                cmd.angular.z = ang_cmd

                if (now - self.last_log_time) > 2.2:
                    wp_short = f'WP{self.wp_index + 1}/{len(self.WAYPOINTS)}({self.wp_dist:.1f}m)'
                    self.get_logger().info(
                        f'[PATROL-{self.nav_mode}] {wp_short} | v={cmd.linear.x:.2f}m/s | '
                        f'Cam={self.vision_class} | d_front={self.min_front:.2f}m (Rear={self.min_rear:.2f}m)'
                    )
                    self.last_log_time = now

        # =====================================================================
        # STATE 1B: YIELD_PED (Smart Vision Policy: Stop & Wait for Pedestrian)
        # =====================================================================
        elif self.state == self.STATE_YIELD:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            self.progress_anchor_time = now
            self.progress_anchor_pose = self.odom_pose

            if self.min_front <= self.critical_distance:
                self.turn_direction = self.select_best_turn_direction()
                self.transition_to(self.STATE_BACKING, 'Pedestrian too close -> safe step-back')
            elif elapsed_in_state >= 0.75 and self.min_front >= (trigger_dist + 0.28) and not ped_ahead:
                self.transition_to(self.STATE_FORWARD, 'Crosswalk clear -> Resuming route patrol')
            elif elapsed_in_state >= 3.8:
                self.turn_direction = self.select_best_turn_direction()
                self.transition_to(self.STATE_BACKING, 'Yield timeout (3.8s) -> Bypassing obstacle')

        # =====================================================================
        # STATE 2: BACKING (Protected by 360-LiDAR Rear Collision Guard!)
        # =====================================================================
        elif self.state == self.STATE_BACKING:
            if self.min_rear <= 0.48:
                cmd.linear.x = 0.0
                self.turn_direction = self.select_best_turn_direction()
                self.transition_to(
                    self.STATE_TURNING,
                    f'360-LiDAR rear guard triggered (d_rear={self.min_rear:.2f}m) -> In-place turn',
                )
            else:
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
                self.bypass_until = now + 1.35
                self.transition_to(
                    self.STATE_FORWARD,
                    f'Corridor clear ({self.min_front:.2f}m >= {resume_dist:.2f}m) -> Bypass & resume WP',
                )
            elif elapsed_in_state >= self.max_turn_duration:
                if self.min_front > (trigger_dist + 0.10):
                    self.consecutive_escapes = 0
                    self.bypass_until = now + 1.35
                    self.transition_to(self.STATE_FORWARD, f'Turn timeout -> threading gap ({self.min_front:.2f}m)')
                else:
                    self.turn_direction *= -1.0
                    self.transition_to(self.STATE_BACKING, 'Tight dead-end timeout -> reversing & flipping turn')

        self.last_cmd_linear = cmd.linear.x
        self.last_cmd_angular = cmd.angular.z
        self.cmd_pub.publish(cmd)

    def publish_status(self) -> None:
        trigger_dist, _ = self.adaptive_thresholds()
        wp_name = self.WAYPOINTS[self.wp_index][2]
        payload = {
            'state': 'PAUSED' if self.paused else self.state,
            'fsm_raw_state': self.state,
            'paused': self.paused,
            'nav_mode': self.nav_mode,
            'wp_index': self.wp_index + 1,
            'wp_total': len(self.WAYPOINTS),
            'wp_label': wp_name,
            'wp_dist': round(self.wp_dist, 2),
            'wp_heading_err': round(self.wp_heading_err, 3),
            'vision_class': self.vision_class,
            'vision_dist': round(self.vision_dist, 2),
            'snapshots': self.vision_snapshots,
            'target_speed': round(self.patrol_speed, 2),
            'actual_speed': round(self.last_cmd_linear, 2),
            'angular_z': round(self.last_cmd_angular, 2),
            'min_dist': round(self.min_front, 2),
            'left_dist': round(self.min_left, 2),
            'right_dist': round(self.min_right, 2),
            'rear_dist': round(self.min_rear, 2),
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
