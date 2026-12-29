#!/usr/bin/env python3
"""
Node: speed_controller.py
Project: Smart Autonomous Patrol Rover (Speed, Waypoint Route & AI Vision Dashboard)
Author: Nguyen Tien Dat (ID: 24IT329 - Class: 24GIT1 - VKU Da Nang)

Supports TWO modes seamlessly in Docker + Ubuntu:
  1. GUI Dashboard Mode (default when X11 + tkinter available):
     Always-on-Top top-right control panel displaying live FSM state, 360-LiDAR
     distances (Front/Left/Right/Rear), active Waypoint route progress, AI Camera
     classification + snapshot counter, speed controls, and Route/Free mode toggle.
  2. Terminal Hotkey Mode (--cli flag, or automatic fallback if no tkinter/X11):
     [w]/[+]: +0.15 m/s | [s]/[-]: -0.15 m/s | [SPACE]: Pause/Resume
     [1..4] : Presets   | [m]    : Route/Free | [n]    : Next Waypoint | [q]: Quit
"""

import json
import os
import select
import sys
import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class SpeedControllerNode(Node):
    """ROS 2 bridge publishing speed/route commands and receiving fused rover telemetry."""

    def __init__(self):
        super().__init__('patrol_speed_controller')
        self.cmd_pub = self.create_publisher(String, '/patrol_speed_cmd', 10)
        self.status_sub = self.create_subscription(
            String, '/patrol_status', self.status_callback, 10
        )
        self.telemetry = {
            'state': 'WAITING...',
            'paused': False,
            'nav_mode': 'ROUTE',
            'wp_index': 1,
            'wp_total': 9,
            'wp_label': 'WP1: Vach Qua Duong Tay',
            'wp_dist': 0.0,
            'vision_class': 'CLEAR',
            'vision_dist': 8.0,
            'snapshots': 0,
            'target_speed': 0.65,
            'actual_speed': 0.00,
            'angular_z': 0.00,
            'min_dist': 8.00,
            'left_dist': 8.00,
            'right_dist': 8.00,
            'rear_dist': 8.00,
            'safe_dist': 0.94,
        }

    def status_callback(self, msg: String) -> None:
        try:
            self.telemetry.update(json.loads(msg.data))
        except json.JSONDecodeError:
            pass

    def send_delta(self, delta: float) -> None:
        self._publish({'action': 'delta', 'value': delta})

    def send_preset(self, speed: float) -> None:
        self._publish({'action': 'set', 'value': speed})

    def toggle_pause(self) -> None:
        self._publish({'action': 'toggle_pause'})

    def toggle_mode(self) -> None:
        self._publish({'action': 'toggle_mode'})

    def next_waypoint(self) -> None:
        self._publish({'action': 'next_wp'})

    def _publish(self, payload: dict) -> None:
        msg = String()
        msg.data = json.dumps(payload)
        self.cmd_pub.publish(msg)


def run_gui_mode(ros_node: SpeedControllerNode) -> bool:
    if not os.environ.get('DISPLAY'):
        return False
    try:
        import tkinter as tk
    except ImportError:
        return False

    root = tk.Tk()
    root.title('Patrol Rover Control, Waypoint & Vision - 24IT329')
    sw = root.winfo_screenwidth()
    x_pos = max(40, sw - 455)
    root.geometry(f'440x420+{x_pos}+38')
    root.attributes('-topmost', True)
    root.configure(bg='#141923')
    root.resizable(False, False)

    tk.Label(
        root,
        text='SMART AUTONOMOUS PATROL ROVER',
        font=('DejaVu Sans', 11, 'bold'),
        fg='#38bdf8',
        bg='#141923',
    ).pack(pady=(9, 1))
    tk.Label(
        root,
        text='360 LiDAR  •  Waypoint Route  •  AI Camera Fusion',
        font=('DejaVu Sans', 8),
        fg='#94a3b8',
        bg='#141923',
    ).pack(pady=(0, 6))

    card = tk.Frame(root, bg='#1e2636', bd=0, highlightthickness=1, highlightbackground='#334155')
    card.pack(padx=14, pady=2, fill='x')

    state_var = tk.StringVar(value='TRANG THAI FSM: WAITING...')
    speed_var = tk.StringVar(value='Toc do dat: 0.65 m/s | Thuc te: 0.00 m/s')
    dist_var = tk.StringVar(value='360 LiDAR: T:--m | L:--m | R:--m | Sau:--m')
    route_var = tk.StringVar(value='Lo trinh: WP1/9 (--m)')
    cam_var = tk.StringVar(value='Camera AI: CLEAR | Snapshots: 0')

    state_lbl = tk.Label(card, textvariable=state_var, font=('DejaVu Sans', 12, 'bold'), fg='#22c55e', bg='#1e2636')
    state_lbl.pack(pady=(7, 2))

    tk.Label(card, textvariable=speed_var, font=('DejaVu Sans Mono', 9, 'bold'), fg='#f8fafc', bg='#1e2636').pack(pady=1)
    dist_lbl = tk.Label(card, textvariable=dist_var, font=('DejaVu Sans Mono', 8), fg='#cbd5e1', bg='#1e2636')
    dist_lbl.pack(pady=1)
    tk.Label(card, textvariable=route_var, font=('DejaVu Sans Mono', 8, 'bold'), fg='#34d399', bg='#1e2636').pack(pady=1)
    cam_lbl = tk.Label(card, textvariable=cam_var, font=('DejaVu Sans Mono', 8, 'bold'), fg='#fbbf24', bg='#1e2636')
    cam_lbl.pack(pady=(1, 7))

    # Primary Speed & Pause Row
    btn_row = tk.Frame(root, bg='#141923')
    btn_row.pack(padx=14, pady=8, fill='x')

    tk.Button(
        btn_row, text='- GIAM TOC\n(-0.15 m/s)', font=('DejaVu Sans', 8, 'bold'),
        bg='#334155', fg='white', relief='flat', height=2, width=13,
        command=lambda: ros_node.send_delta(-0.15),
    ).pack(side='left', padx=(0, 5), expand=True, fill='x')

    tk.Button(
        btn_row, text='TAM DUNG /\nTIEP TUC (Space)', font=('DejaVu Sans', 8, 'bold'),
        bg='#eab308', fg='#0f172a', relief='flat', height=2, width=15,
        command=ros_node.toggle_pause,
    ).pack(side='left', padx=5, expand=True, fill='x')

    tk.Button(
        btn_row, text='+ TANG TOC\n(+0.15 m/s)', font=('DejaVu Sans', 8, 'bold'),
        bg='#0284c7', fg='white', relief='flat', height=2, width=13,
        command=lambda: ros_node.send_delta(0.15),
    ).pack(side='left', padx=(5, 0), expand=True, fill='x')

    # Presets Row
    preset_row = tk.Frame(root, bg='#141923')
    preset_row.pack(padx=14, pady=(0, 6), fill='x')
    for label, val, color in [
        ('Cham 0.4', 0.40, '#1e293b'),
        ('Chuan 0.65', 0.65, '#1d4ed8'),
        ('Nhanh 1.2', 1.20, '#7c3aed'),
        ('Turbo 1.8', 1.80, '#dc2626'),
    ]:
        tk.Button(
            preset_row, text=label, font=('DejaVu Sans', 8, 'bold'),
            bg=color, fg='white', relief='flat', pady=4,
            command=lambda v=val: ros_node.send_preset(v),
        ).pack(side='left', padx=2, expand=True, fill='x')

    # Waypoint Route Mode & Skip Row
    nav_row = tk.Frame(root, bg='#141923')
    nav_row.pack(padx=14, pady=(0, 4), fill='x')

    mode_btn = tk.Button(
        nav_row, text='CHE DO: DO DUONG WP (M)', font=('DejaVu Sans', 8, 'bold'),
        bg='#059669', fg='white', relief='flat', pady=5,
        command=ros_node.toggle_mode,
    )
    mode_btn.pack(side='left', padx=(0, 4), expand=True, fill='x')

    tk.Button(
        nav_row, text='CHUYEN WP TIEP >> (N)', font=('DejaVu Sans', 8, 'bold'),
        bg='#475569', fg='white', relief='flat', pady=5,
        command=ros_node.next_waypoint,
    ).pack(side='left', padx=(4, 0), expand=True, fill='x')

    tk.Label(
        root,
        text='Phim tat: [W/S] Toc do  [Space] Dung  [1-4] Preset  [M] Che do  [N] Next WP',
        font=('DejaVu Sans', 7),
        fg='#64748b',
        bg='#141923',
    ).pack(pady=(2, 4))

    root.bind('<w>', lambda _e: ros_node.send_delta(0.15))
    root.bind('<W>', lambda _e: ros_node.send_delta(0.15))
    root.bind('<plus>', lambda _e: ros_node.send_delta(0.15))
    root.bind('<equal>', lambda _e: ros_node.send_delta(0.15))
    root.bind('<s>', lambda _e: ros_node.send_delta(-0.15))
    root.bind('<S>', lambda _e: ros_node.send_delta(-0.15))
    root.bind('<minus>', lambda _e: ros_node.send_delta(-0.15))
    root.bind('<space>', lambda _e: ros_node.toggle_pause())
    root.bind('<m>', lambda _e: ros_node.toggle_mode())
    root.bind('<M>', lambda _e: ros_node.toggle_mode())
    root.bind('<n>', lambda _e: ros_node.next_waypoint())
    root.bind('<N>', lambda _e: ros_node.next_waypoint())
    root.bind('1', lambda _e: ros_node.send_preset(0.40))
    root.bind('2', lambda _e: ros_node.send_preset(0.65))
    root.bind('3', lambda _e: ros_node.send_preset(1.20))
    root.bind('4', lambda _e: ros_node.send_preset(1.80))

    state_colors = {
        'FORWARD': '#22c55e',
        'YIELD_PED': '#f43f5e',
        'BACKING': '#f97316',
        'TURNING': '#38bdf8',
        'PAUSED': '#ef4444',
    }

    def refresh_ui():
        t = ros_node.telemetry
        st = t.get('state', 'WAITING...')
        state_var.set(f'TRANG THAI FSM: {st}')
        state_lbl.configure(fg=state_colors.get(st, '#cbd5e1'))

        speed_var.set(
            f"Toc do dat: {t['target_speed']:.2f} m/s  |  Thuc te: {t['actual_speed']:.2f} m/s"
        )
        d_min = t['min_dist']
        safe_d = t['safe_dist']
        rear_d = t.get('rear_dist', 8.0)
        dist_var.set(
            f"360 LiDAR: T:{d_min:.2f}m (Safe:{safe_d:.2f}) | L:{t['left_dist']:.2f} | R:{t['right_dist']:.2f} | Sau:{rear_d:.2f}m"
        )
        dist_lbl.configure(fg='#f87171' if d_min <= safe_d else '#cbd5e1')

        nmode = t.get('nav_mode', 'ROUTE')
        if nmode == 'ROUTE':
            route_var.set(f"Lo trinh: {t.get('wp_label', 'WP1')} (Con {t.get('wp_dist', 0.0):.1f}m)")
            mode_btn.configure(text='CHE DO: DO DUONG WP (M)', bg='#059669')
        else:
            route_var.set('Lo trinh: TUAN TRA PHAN XA TU DO (FREE MODE)')
            mode_btn.configure(text='CHE DO: TU DO -> BAT WP (M)', bg='#6366f1')

        vcls = t.get('vision_class', 'CLEAR')
        vdist = t.get('vision_dist', 8.0)
        snaps = t.get('snapshots', 0)
        cam_var.set(f'Camera AI: {vcls} ({vdist:.2f}m)  |  Snapshots: {snaps}')
        cam_lbl.configure(fg='#f43f5e' if vcls == 'PEDESTRIAN' else '#fbbf24')

        root.after(100, refresh_ui)

    refresh_ui()
    root.mainloop()
    return True


def run_cli_mode(ros_node: SpeedControllerNode) -> None:
    import termios
    import tty

    banner = (
        '\n==========================================================================\n'
        '  SMART PATROL ROVER - CLI SPEED, WAYPOINT & VISION CONTROLLER (24IT329)\n'
        '==========================================================================\n'
        '  [w]/[+] : +0.15 m/s  | [s]/[-] : -0.15 m/s | [SPACE] : Pause / Resume\n'
        '  [1..4]  : Presets    | [m]     : Route/Free| [n]     : Next Waypoint\n'
        '  [q]     : Quit\n'
        '--------------------------------------------------------------------------'
    )
    print(banner, flush=True)

    if not sys.stdin.isatty():
        while rclpy.ok():
            t = ros_node.telemetry
            print(
                f"FSM={t['state']:<9} | Mode={t.get('nav_mode','ROUTE')} | "
                f"Cam={t.get('vision_class','CLEAR')} | d_front={t['min_dist']:.2f}m",
                flush=True,
            )
            threading.Event().wait(1.0)
        return

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            t = ros_node.telemetry
            status_line = (
                f"\r\033[K[{t['state']:<9}|{t.get('nav_mode','ROUTE')}] "
                f"v:{t['actual_speed']:+.2f}/{t['target_speed']:.2f}m/s | "
                f"WP{t.get('wp_index',1)}({t.get('wp_dist',0.0):.1f}m) | "
                f"Cam:{t.get('vision_class','CLEAR')}({t.get('vision_dist',8.0):.1f}m) | "
                f"F:{t['min_dist']:.2f} B:{t.get('rear_dist',8.0):.2f}m"
            )
            sys.stdout.write(status_line)
            sys.stdout.flush()

            rlist, _, _ = select.select([sys.stdin], [], [], 0.12)
            if rlist:
                ch = sys.stdin.read(1)
                if ch in ('w', 'W', '+', '='):
                    ros_node.send_delta(0.15)
                elif ch in ('s', 'S', '-', '_'):
                    ros_node.send_delta(-0.15)
                elif ch in (' ', 'p', 'P'):
                    ros_node.toggle_pause()
                elif ch in ('m', 'M'):
                    ros_node.toggle_mode()
                elif ch in ('n', 'N'):
                    ros_node.next_waypoint()
                elif ch == '1':
                    ros_node.send_preset(0.40)
                elif ch == '2':
                    ros_node.send_preset(0.65)
                elif ch == '3':
                    ros_node.send_preset(1.20)
                elif ch == '4':
                    ros_node.send_preset(1.80)
                elif ch in ('q', 'Q', '\x03'):
                    print('\nExiting Speed Controller.', flush=True)
                    break
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)


def main(args=None):
    rclpy.init(args=args)
    node = SpeedControllerNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    force_cli = '--cli' in sys.argv
    try:
        if force_cli or not run_gui_mode(node):
            run_cli_mode(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
