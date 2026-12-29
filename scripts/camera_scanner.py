#!/usr/bin/env python3
"""
Node: camera_scanner.py
Project: Smart Autonomous Patrol Rover (AI Vision + 360 LiDAR Sensor Fusion + Incident Logger)
Author: Nguyen Tien Dat (ID: 24IT329 - Class: 24GIT1 - VKU Da Nang)

Capabilities:
  1. Subscribes to /camera/image_raw (640x480 RGB @ 15 Hz), /scan (360-deg 180-ray LiDAR),
     /odom (pose logging), and /patrol_status (FSM & Waypoint HUD state).
  2. Performs real-time Camera + LiDAR Sensor Fusion:
     - Extracts physical obstacle clusters from 360-deg /scan inside the 80-deg camera FOV.
     - Projects 3D LiDAR clusters onto 2D image bounding boxes via pinhole camera model.
     - Classifies each ROI using OpenCV HSV + geometric + world-velocity cues into:
         * PEDESTRIAN   (human actor -> triggers YIELD_PEDESTRIAN stop-and-wait policy)
         * CONE/BARRIER (roadwork safety orange cone/drum)
         * VEHICLE      (bus, taxi, sedan, van, SUV, truck)
         * OBSTACLE/BOX (dropped Gazebo box, fountain, curb, or wall)
  3. Draws a tactical FPV HUD with bounding boxes, fused LiDAR distances (m),
     a live 360-deg top-down LiDAR mini-radar + waypoint compass, and publishes:
     - /camera/image_annotated (sensor_msgs/Image for rqt_image_view)
     - /vision_detection       (std_msgs/String JSON @ 10 Hz for obstacle_avoidance.py)
  4. Automated Incident Snapshot Logger:
     - Saves annotated PNG snapshots tagged with /odom (x, y, yaw) into
       /tmp/patrol_snapshots/ whenever an obstacle or pedestrian enters critical range.
  5. Optional built-in Always-on-Top Floating FPV Window (--gui, default when DISPLAY set)
     pinned neatly at bottom-right underneath speed_controller.py for 3-Window Live Demo.
"""

import json
import math
import os
import sys
import threading
import time
from datetime import datetime

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String


class CameraLidarFusionScanner(Node):
    """Real-time OpenCV + 360 LiDAR fusion scanner and incident snapshot logger."""

    CAM_WIDTH = 640
    CAM_HEIGHT = 480
    CAM_HFOV = 1.3962634  # 80 degrees in rover.urdf.xacro

    def __init__(self):
        super().__init__('patrol_camera_scanner')

        self.fx = (self.CAM_WIDTH / 2.0) / math.tan(self.CAM_HFOV / 2.0)
        self.snapshot_dir = '/tmp/patrol_snapshots'
        os.makedirs(self.snapshot_dir, exist_ok=True)

        # Publishers
        self.annot_pub = self.create_publisher(Image, '/camera/image_annotated', 10)
        self.det_pub = self.create_publisher(String, '/vision_detection', 10)

        # Subscribers
        self.img_sub = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, qos_profile_sensor_data
        )
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )
        self.status_sub = self.create_subscription(
            String, '/patrol_status', self.status_callback, 10
        )

        # Shared state protected by lock
        self.lock = threading.Lock()
        self.latest_scan = None
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.status_info = {
            'state': 'FORWARD',
            'nav_mode': 'ROUTE',
            'wp_label': 'WP1/9',
            'wp_dist': 0.0,
            'wp_heading_err': 0.0,
            'safe_dist': 0.95,
            'target_speed': 0.65,
        }

        # Previous cluster centroids in world frame for motion estimation
        self.prev_world_pts = []
        self.prev_scan_ts = 0.0

        # Snapshot state
        self.snapshot_count = 0
        self.last_snapshot_ts = 0.0
        self.last_snapshot_banner_until = 0.0
        self.last_snapshot_label = ''

        # Latest rendered RGB frame for optional floating Tkinter FPV HUD window
        self.latest_hud_rgb = None
        self.latest_summary = {
            'primary_class': 'CLEAR',
            'distance': 8.0,
            'angle': 0.0,
            'count': 0,
            'snapshots': 0,
        }

        self.get_logger().info(
            f'=== AI Camera + 360 LiDAR Fusion Scanner Ready (Snapshots -> {self.snapshot_dir}) ==='
        )

    def odom_callback(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        with self.lock:
            self.odom_x = p.x
            self.odom_y = p.y
            self.odom_yaw = yaw

    def status_callback(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.status_info.update(data)
        except json.JSONDecodeError:
            pass

    def scan_callback(self, msg: LaserScan) -> None:
        with self.lock:
            self.latest_scan = msg

    def extract_front_clusters(self, scan_msg: LaserScan, rx: float, ry: float, ryaw: float):
        """Extract contiguous obstacle clusters inside [-0.72, +0.72] rad front camera view."""
        if scan_msg is None or not scan_msg.ranges:
            return [], []

        r_min = max(scan_msg.range_min, 0.08)
        r_max = scan_msg.range_max if (math.isfinite(scan_msg.range_max) and scan_msg.range_max > 0) else 8.0

        all_rays = []
        front_pts = []
        for i, r in enumerate(scan_msg.ranges):
            ang = scan_msg.angle_min + i * scan_msg.angle_increment
            # Normalize angle to [-pi, pi]
            ang = math.atan2(math.sin(ang), math.cos(ang))
            if math.isnan(r) or (math.isfinite(r) and r <= r_min):
                d = r_max
            elif math.isinf(r):
                d = r_max
            else:
                d = min(r, r_max)
            all_rays.append((ang, d))
            if -0.72 <= ang <= 0.72 and d < 6.8:
                front_pts.append((ang, d))

        front_pts.sort(key=lambda x: x[0])
        clusters = []
        cur = []
        for pt in front_pts:
            if not cur:
                cur = [pt]
            else:
                prev_ang, prev_d = cur[-1]
                if abs(pt[0] - prev_ang) <= 0.085 and abs(pt[1] - prev_d) <= 0.55:
                    cur.append(pt)
                else:
                    clusters.append(cur)
                    cur = [pt]
        if cur:
            clusters.append(cur)

        now_ts = time.monotonic()
        dt = now_ts - self.prev_scan_ts if self.prev_scan_ts > 0.0 else 0.1
        new_world_pts = []
        parsed = []

        for cl in clusters:
            angs = [p[0] for p in cl]
            dists = [p[1] for p in cl]
            min_d = min(dists)
            mid_ang = 0.5 * (angs[0] + angs[-1])
            span_ang = max(0.035, abs(angs[-1] - angs[0]) + 0.035)
            width_m = 2.0 * min_d * math.tan(0.5 * span_ang)

            wx = rx + min_d * math.cos(ryaw + mid_ang)
            wy = ry + min_d * math.sin(ryaw + mid_ang)
            new_world_pts.append((wx, wy, width_m))

            # Estimate world-frame motion speed if compact cluster
            speed_est = 0.0
            if 0.03 < dt < 0.8 and self.prev_world_pts and width_m < 1.0:
                best_d = 999.0
                for pwx, pwy, pw in self.prev_world_pts:
                    if abs(pw - width_m) < 0.45:
                        dd = math.hypot(wx - pwx, wy - pwy)
                        if dd < best_d:
                            best_d = dd
                if 0.015 < best_d < 0.65:
                    speed_est = best_d / dt

            parsed.append({
                'ang_min': angs[0],
                'ang_max': angs[-1],
                'mid_ang': mid_ang,
                'dist': min_d,
                'width_m': width_m,
                'speed_est': speed_est,
                'n_rays': len(cl),
            })

        self.prev_world_pts = new_world_pts
        self.prev_scan_ts = now_ts
        parsed.sort(key=lambda c: c['dist'])
        return parsed[:5], all_rays

    def classify_roi(self, bgr_img: np.ndarray, cl: dict):
        """Fuse visual HSV cues inside projected 2D box with LiDAR geometry & motion."""
        d = max(0.30, cl['dist'])
        u_left = int(self.CAM_WIDTH / 2.0 - self.fx * math.tan(cl['ang_max']))
        u_right = int(self.CAM_WIDTH / 2.0 - self.fx * math.tan(cl['ang_min']))
        if u_left > u_right:
            u_left, u_right = u_right, u_left

        pad_x = max(14, int(24.0 / d))
        u1 = max(6, u_left - pad_x)
        u2 = min(self.CAM_WIDTH - 6, u_right + pad_x)
        if u2 - u1 < 24:
            mid_u = max(20, min(self.CAM_WIDTH - 20, (u1 + u2) // 2))
            u1, u2 = mid_u - 18, mid_u + 18

        # Initial generous vertical window for visual inspection
        v_bot = min(self.CAM_HEIGHT - 12, int(242 + self.fx * 0.16 / d + 16))
        v_top_probe = max(28, int(240 - self.fx * 1.45 / d))
        roi = bgr_img[v_top_probe:v_bot, u1:u2]

        orange_ratio = 0.0
        colorful_ratio = 0.0
        skin_or_cloth_ratio = 0.0
        if roi.size > 0:
            hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
            # Safety orange (cones / barriers)
            m_orange = cv2.inRange(hsv, np.array([4, 145, 110]), np.array([22, 255, 255]))
            orange_ratio = float(np.count_nonzero(m_orange)) / float(m_orange.size)

            # High-saturation vehicle paint (non-orange)
            m_color = cv2.inRange(hsv, np.array([24, 95, 70]), np.array([175, 255, 255]))
            m_red = cv2.inRange(hsv, np.array([0, 120, 70]), np.array([4, 255, 255]))
            colorful_ratio = float(np.count_nonzero(m_color) + np.count_nonzero(m_red)) / float(m_orange.size)

            # Pedestrian clothing (olive/green/navy/brown) & skin tones in upper-mid ROI
            m_ped = cv2.inRange(hsv, np.array([8, 45, 45]), np.array([140, 210, 235]))
            skin_or_cloth_ratio = float(np.count_nonzero(m_ped)) / float(m_ped.size)

        w_m = cl['width_m']
        spd = cl['speed_est']

        # Decision tree combining LiDAR physical size, motion, and OpenCV HSV appearance
        if orange_ratio > 0.065 and w_m < 1.45:
            cls_name = 'CONE'
            color_bgr = (0, 145, 255)  # Orange
            h_est = 0.55
        elif (0.10 <= w_m <= 0.72) and orange_ratio < 0.04 and (
            spd > 0.20 or (cl['n_rays'] <= 10 and 0.06 < skin_or_cloth_ratio < 0.85 and colorful_ratio < 0.42)
        ):
            cls_name = 'PEDESTRIAN'
            color_bgr = (85, 45, 255)  # Red-Magenta Alert
            h_est = 1.62
        elif colorful_ratio > 0.14 and 0.70 <= w_m <= 5.40:
            cls_name = 'VEHICLE'
            color_bgr = (255, 215, 0)  # Cyan-Gold
            h_est = 1.35
        elif w_m > 2.35:
            cls_name = 'WALL/CURB'
            color_bgr = (180, 200, 110)
            h_est = 0.95
        else:
            cls_name = 'OBSTACLE'
            color_bgr = (80, 240, 120)  # Bright Lime (e.g. Dropped Gazebo Box / Fountain)
            h_est = 1.05

        v_top = max(36, int(240 - self.fx * (h_est - 0.14) / d))
        return cls_name, color_bgr, (u1, v_top, u2, v_bot)

    def draw_mini_radar(self, bgr: np.ndarray, all_rays: list, wp_heading_err: float) -> None:
        """Draw a translucent 360-deg top-down LiDAR radar + Waypoint arrow in bottom-right."""
        rad = 48
        cx = self.CAM_WIDTH - rad - 14
        cy = self.CAM_HEIGHT - rad - 14

        overlay = bgr.copy()
        cv2.circle(overlay, (cx, cy), rad + 4, (18, 24, 34), -1)
        cv2.addWeighted(overlay, 0.78, bgr, 0.22, 0, bgr)
        cv2.circle(bgr, (cx, cy), rad, (90, 115, 135), 1)
        cv2.circle(bgr, (cx, cy), rad // 2, (55, 70, 85), 1)

        # Plot 360 LiDAR rays (up on radar = forward +X of rover)
        scale = rad / 8.0
        for ang, d in all_rays[::2]:
            px = int(cx - d * scale * math.sin(ang))
            py = int(cy - d * scale * math.cos(ang))
            pt_col = (70, 80, 255) if d < 1.3 else ((0, 220, 255) if d < 3.0 else (90, 230, 120))
            if d < 7.85:
                cv2.circle(bgr, (px, py), 1, pt_col, -1)

        # Draw Waypoint heading vector in cyan
        wp_px = int(cx - (rad - 8) * math.sin(wp_heading_err))
        wp_py = int(cy - (rad - 8) * math.cos(wp_heading_err))
        cv2.arrowedLine(bgr, (cx, cy), (wp_px, wp_py), (255, 230, 50), 2, tipLength=0.3)

        # Rover center dot
        cv2.circle(bgr, (cx, cy), 3, (255, 255, 255), -1)
        cv2.putText(
            bgr, '360 LIDAR', (cx - 32, cy - rad - 8),
            cv2.FONT_HERSHEY_SIMPLEX, 0.38, (180, 230, 255), 1, cv2.LINE_AA
        )

    def image_callback(self, msg: Image) -> None:
        if msg.width == 0 or msg.height == 0:
            return
        try:
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        except ValueError:
            return

        if msg.encoding.lower() in ('rgb8', 'rgb'):
            bgr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        else:
            bgr = arr.copy()

        with self.lock:
            scan_msg = self.latest_scan
            rx, ry, ryaw = self.odom_x, self.odom_y, self.odom_yaw
            st_info = dict(self.status_info)

        clusters, all_rays = self.extract_front_clusters(scan_msg, rx, ry, ryaw)

        detections = []
        for cl in clusters:
            cls_name, col_bgr, box = self.classify_roi(bgr, cl)
            detections.append((cls_name, cl['dist'], cl['mid_ang'], col_bgr, box))

        # Prioritize PEDESTRIAN if within alert zone, else nearest obstacle
        primary_cls = 'CLEAR'
        primary_dist = 8.0
        primary_ang = 0.0
        if detections:
            ped_near = [d for d in detections if d[0] == 'PEDESTRIAN' and d[1] < 3.2]
            chosen = ped_near[0] if ped_near else detections[0]
            primary_cls, primary_dist, primary_ang = chosen[0], chosen[1], chosen[2]

        # Draw bounding boxes & fused distances
        for cls_name, dist_m, _ang, col_bgr, (u1, v1, u2, v2) in reversed(detections):
            cv2.rectangle(bgr, (u1, v1), (u2, v2), col_bgr, 2)
            tag = f'{cls_name} {dist_m:.2f}m'
            if cls_name == 'PEDESTRIAN':
                tag += ' [YIELD]'
            (tw, th), _ = cv2.getTextSize(tag, cv2.FONT_HERSHEY_SIMPLEX, 0.46, 1)
            ty = max(v1 - 6, th + 34)
            cv2.rectangle(bgr, (u1, ty - th - 6), (u1 + tw + 8, ty + 2), col_bgr, -1)
            cv2.putText(
                bgr, tag, (u1 + 4, ty - 3),
                cv2.FONT_HERSHEY_SIMPLEX, 0.46, (15, 18, 22), 1, cv2.LINE_AA
            )

        # Top Tactical Banner
        cv2.rectangle(bgr, (0, 0), (self.CAM_WIDTH, 30), (18, 24, 34), -1)
        hud_top = (
            f"AI CAM + 360 LIDAR | FSM: {st_info.get('state', 'FWD')} | "
            f"{st_info.get('wp_label', 'WP1')} ({st_info.get('wp_dist', 0.0):.1f}m) | "
            f"Pose:({rx:.1f},{ry:.1f})"
        )
        cv2.putText(
            bgr, hud_top, (10, 20),
            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (120, 235, 255), 1, cv2.LINE_AA
        )

        # Center reticle
        cv2.drawMarker(
            bgr, (self.CAM_WIDTH // 2, self.CAM_HEIGHT // 2),
            (120, 255, 160), cv2.MARKER_CROSS, 16, 1
        )

        # Draw 360 LiDAR mini-radar with waypoint compass
        if all_rays:
            self.draw_mini_radar(bgr, all_rays, float(st_info.get('wp_heading_err', 0.0)))

        # Automated Incident Snapshot Logger when close obstacle / pedestrian detected
        now_t = time.monotonic()
        safe_d = float(st_info.get('safe_dist', 0.95))
        if (
            primary_cls in ('PEDESTRIAN', 'CONE', 'VEHICLE', 'OBSTACLE')
            and primary_dist <= (safe_d + 0.25)
            and (now_t - self.last_snapshot_ts) >= 4.0
        ):
            self.snapshot_count += 1
            self.last_snapshot_ts = now_t
            self.last_snapshot_banner_until = now_t + 2.2
            stamp = datetime.now().strftime('%H%M%S')
            fname = (
                f'snap_{self.snapshot_count:03d}_{stamp}_{primary_cls.replace("/", "-")}'
                f'_x{rx:.1f}_y{ry:.1f}.png'
            )
            fpath = os.path.join(self.snapshot_dir, fname)
            cv2.imwrite(fpath, bgr)
            self.last_snapshot_label = f'SNAP #{self.snapshot_count} SAVED @ ({rx:.1f}, {ry:.1f})'
            self.get_logger().info(f'[SNAPSHOT] Saved {fpath} ({primary_cls} at {primary_dist:.2f}m)')

        if now_t < self.last_snapshot_banner_until:
            cv2.rectangle(bgr, (10, self.CAM_HEIGHT - 38), (335, self.CAM_HEIGHT - 10), (35, 35, 210), -1)
            cv2.putText(
                bgr, f'[REC] {self.last_snapshot_label}', (18, self.CAM_HEIGHT - 19),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA
            )

        # Publish /vision_detection JSON
        summary = {
            'primary_class': primary_cls,
            'distance': round(float(primary_dist), 2),
            'angle': round(float(primary_ang), 3),
            'count': len(detections),
            'snapshots': self.snapshot_count,
        }
        det_msg = String()
        det_msg.data = json.dumps(summary)
        self.det_pub.publish(det_msg)

        # Publish /camera/image_annotated (RGB8)
        rgb_out = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        out_msg = Image()
        out_msg.header = msg.header
        out_msg.height = self.CAM_HEIGHT
        out_msg.width = self.CAM_WIDTH
        out_msg.encoding = 'rgb8'
        out_msg.is_bigendian = 0
        out_msg.step = self.CAM_WIDTH * 3
        out_msg.data = rgb_out.tobytes()
        self.annot_pub.publish(out_msg)

        with self.lock:
            self.latest_hud_rgb = rgb_out
            self.latest_summary = summary


def run_floating_camera_hud(node: CameraLidarFusionScanner) -> bool:
    """Pin an Always-on-Top FPV AI Camera HUD window at bottom-right underneath Speed GUI."""
    if not os.environ.get('DISPLAY'):
        return False
    try:
        import tkinter as tk
    except ImportError:
        return False

    root = tk.Tk()
    root.title('AI Camera + 360 LiDAR Fusion HUD (/camera/image_annotated)')
    sw = root.winfo_screenwidth()
    sh = root.winfo_screenheight()
    win_w, win_h = 440, 355
    x_pos = max(40, sw - win_w - 15)
    y_pos = min(max(465, sh - win_h - 45), sh - win_h - 20)
    root.geometry(f'{win_w}x{win_h}+{x_pos}+{y_pos}')
    root.attributes('-topmost', True)
    root.configure(bg='#0f172a')
    root.resizable(False, False)

    img_label = tk.Label(root, bg='#0f172a', bd=0)
    img_label.pack(padx=6, pady=(6, 2))

    foot_var = tk.StringVar(value='Waiting for /camera/image_raw stream...')
    tk.Label(
        root,
        textvariable=foot_var,
        font=('DejaVu Sans Mono', 8, 'bold'),
        fg='#38bdf8',
        bg='#0f172a',
    ).pack(pady=(0, 4))

    def update_frame():
        with node.lock:
            frame = None if node.latest_hud_rgb is None else node.latest_hud_rgb.copy()
            summ = dict(node.latest_summary)

        if frame is not None:
            resized = cv2.resize(frame, (426, 318), interpolation=cv2.INTER_AREA)
            ppm_header = f'P6\n426 318\n255\n'.encode('ascii')
            ppm_data = ppm_header + resized.tobytes()
            photo = tk.PhotoImage(width=426, height=318, data=ppm_data, format='PPM')
            img_label.configure(image=photo)
            img_label.image = photo
            foot_var.set(
                f"Target: {summ['primary_class']} ({summ['distance']:.2f}m) | "
                f"Objects: {summ['count']} | Snapshots: {summ['snapshots']}"
            )
        root.after(95, update_frame)

    update_frame()
    root.mainloop()
    return True


def main(args=None):
    rclpy.init(args=args)
    node = CameraLidarFusionScanner()

    headless = '--headless' in sys.argv or not os.environ.get('DISPLAY')
    if headless:
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.shutdown()
    else:
        spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
        spin_thread.start()
        try:
            if not run_floating_camera_hud(node):
                spin_thread.join()
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
