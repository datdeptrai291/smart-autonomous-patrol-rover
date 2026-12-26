#!/usr/bin/env python3
"""
Node: speed_controller.py
Project: Smart Autonomous Patrol Rover (Interactive Speed & FSM Dashboard)
Author: Nguyen Tien Dat (ID: 24IT329 - Class: 24GIT1 - VKU Da Nang)

Supports TWO modes seamlessly in Docker + Ubuntu:
  1. GUI Dashboard Mode (default when X11 + tkinter available):
     Floating control panel with [+] Speed Up, [-] Slow Down, [Pause/Resume],
     speed presets (0.4 / 0.65 / 1.2 / 1.8 m/s), and live FSM + obstacle readout.
  2. Terminal Hotkey Mode (--cli flag, or automatic fallback if no tkinter/X11):
     Live terminal dashboard controlled via instant single-key hotkeys:
       [w] / [+] : Speed Up (+0.15 m/s, up to 2.00 m/s)
       [s] / [-] : Slow Down (-0.15 m/s, down to 0.10 m/s)
       [SPACE]   : Pause / Resume immediately
       [1..4]    : Presets (0.40 / 0.65 / 1.20 / 1.80 m/s)
       [q]       : Quit controller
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
    """ROS 2 bridge publishing user speed/pause commands and receiving rover telemetry."""

    def __init__(self):
        super().__init__('patrol_speed_controller')
        self.cmd_pub = self.create_publisher(String, '/patrol_speed_cmd', 10)
        self.status_sub = self.create_subscription(
            String,
            '/patrol_status',
            self.status_callback,
            10,
        )
        self.telemetry = {
            'state': 'WAITING...',
            'paused': False,
            'target_speed': 0.65,
            'actual_speed': 0.00,
            'angular_z': 0.00,
            'min_dist': 8.00,
            'left_dist': 8.00,
            'right_dist': 8.00,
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

    def _publish(self, payload: dict) -> None:
        msg = String()
        msg.data = json.dumps(payload)
        self.cmd_pub.publish(msg)


def run_gui_mode(ros_node: SpeedControllerNode) -> bool:
    """Launch Tkinter graphical dashboard if python3-tk and DISPLAY are available."""
    if not os.environ.get('DISPLAY'):
        return False
    try:
        import tkinter as tk
    except ImportError:
        return False

    root = tk.Tk()
    root.title('Patrol Rover Speed & FSM Control - 24IT329')
    sw = root.winfo_screenwidth()
    x_pos = max(40, sw - 455)
    root.geometry(f'440x365+{x_pos}+55')
    root.attributes('-topmost', True)
    root.configure(bg='#141923')
    root.resizable(False, False)

    # Header
    tk.Label(
        root,
        text='SMART AUTONOMOUS PATROL ROVER',
        font=('DejaVu Sans', 12, 'bold'),
        fg='#38bdf8',
        bg='#141923',
    ).pack(pady=(12, 2))
    tk.Label(
        root,
        text='Nguyen Tien Dat (24IT329 - VKU) | Live ROS 2 Controller',
        font=('DejaVu Sans', 8),
        fg='#94a3b8',
        bg='#141923',
    ).pack(pady=(0, 10))

    # Telemetry Card
    card = tk.Frame(root, bg='#1e2636', bd=0, highlightthickness=1, highlightbackground='#334155')
    card.pack(padx=16, pady=4, fill='x')

    state_var = tk.StringVar(value='FSM: WAITING...')
    speed_var = tk.StringVar(value='Target: 0.65 m/s  |  Actual: 0.00 m/s')
    dist_var = tk.StringVar(value='Nearest Obstacle: -- m  (L: -- | R: --)')

    state_lbl = tk.Label(
        card,
        textvariable=state_var,
        font=('DejaVu Sans', 13, 'bold'),
        fg='#22c55e',
        bg='#1e2636',
    )
    state_lbl.pack(pady=(10, 4))

    tk.Label(
        card,
        textvariable=speed_var,
        font=('DejaVu Sans Mono', 10, 'bold'),
        fg='#f8fafc',
        bg='#1e2636',
    ).pack(pady=3)

    dist_lbl = tk.Label(
        card,
        textvariable=dist_var,
        font=('DejaVu Sans Mono', 9),
        fg='#cbd5e1',
        bg='#1e2636',
    )
    dist_lbl.pack(pady=(2, 10))

    # Primary Control Buttons (- / Pause / +)
    btn_row = tk.Frame(root, bg='#141923')
    btn_row.pack(padx=16, pady=12, fill='x')

    btn_minus = tk.Button(
        btn_row,
        text='- GIAM TOC\n(-0.15 m/s)',
        font=('DejaVu Sans', 9, 'bold'),
        bg='#334155',
        fg='white',
        activebackground='#475569',
        activeforeground='white',
        relief='flat',
        height=2,
        width=13,
        command=lambda: ros_node.send_delta(-0.15),
    )
    btn_minus.pack(side='left', padx=(0, 6), expand=True, fill='x')

    btn_pause = tk.Button(
        btn_row,
        text='TAM DUNG /\nTIEP TUC (Space)',
        font=('DejaVu Sans', 9, 'bold'),
        bg='#eab308',
        fg='#0f172a',
        activebackground='#facc15',
        relief='flat',
        height=2,
        width=15,
        command=ros_node.toggle_pause,
    )
    btn_pause.pack(side='left', padx=6, expand=True, fill='x')

    btn_plus = tk.Button(
        btn_row,
        text='+ TANG TOC\n(+0.15 m/s)',
        font=('DejaVu Sans', 9, 'bold'),
        bg='#0284c7',
        fg='white',
        activebackground='#0369a1',
        activeforeground='white',
        relief='flat',
        height=2,
        width=13,
        command=lambda: ros_node.send_delta(0.15),
    )
    btn_plus.pack(side='left', padx=(6, 0), expand=True, fill='x')

    # Quick Speed Presets Row
    preset_row = tk.Frame(root, bg='#141923')
    preset_row.pack(padx=16, pady=(0, 8), fill='x')

    presets = [
        ('Cham 0.4', 0.40, '#1e293b'),
        ('Chuan 0.65', 0.65, '#1d4ed8'),
        ('Nhanh 1.2', 1.20, '#7c3aed'),
        ('Turbo 1.8', 1.80, '#dc2626'),
    ]
    for label, val, color in presets:
        tk.Button(
            preset_row,
            text=label,
            font=('DejaVu Sans', 8, 'bold'),
            bg=color,
            fg='white',
            relief='flat',
            pady=5,
            command=lambda v=val: ros_node.send_preset(v),
        ).pack(side='left', padx=3, expand=True, fill='x')

    tk.Label(
        root,
        text='Phim tat: [W / +] Tang toc   [S / -] Giam toc   [Space] Dung/Chay   [1-4] Preset',
        font=('DejaVu Sans', 8),
        fg='#64748b',
        bg='#141923',
    ).pack(pady=(4, 6))

    # Keyboard bindings on GUI window
    root.bind('<w>', lambda _e: ros_node.send_delta(0.15))
    root.bind('<W>', lambda _e: ros_node.send_delta(0.15))
    root.bind('<plus>', lambda _e: ros_node.send_delta(0.15))
    root.bind('<equal>', lambda _e: ros_node.send_delta(0.15))
    root.bind('<Up>', lambda _e: ros_node.send_delta(0.15))
    root.bind('<s>', lambda _e: ros_node.send_delta(-0.15))
    root.bind('<S>', lambda _e: ros_node.send_delta(-0.15))
    root.bind('<minus>', lambda _e: ros_node.send_delta(-0.15))
    root.bind('<Down>', lambda _e: ros_node.send_delta(-0.15))
    root.bind('<space>', lambda _e: ros_node.toggle_pause())
    root.bind('1', lambda _e: ros_node.send_preset(0.40))
    root.bind('2', lambda _e: ros_node.send_preset(0.65))
    root.bind('3', lambda _e: ros_node.send_preset(1.20))
    root.bind('4', lambda _e: ros_node.send_preset(1.80))

    state_colors = {
        'FORWARD': '#22c55e',
        'BACKING': '#f97316',
        'TURNING': '#38bdf8',
        'PAUSED': '#ef4444',
    }

    def refresh_ui():
        t = ros_node.telemetry
        st = t['state']
        state_var.set(f'TRANG THAI FSM: {st}')
        state_lbl.configure(fg=state_colors.get(st, '#cbd5e1'))

        speed_var.set(
            f"Toc do dat: {t['target_speed']:.2f} m/s   |   Thuc te: {t['actual_speed']:.2f} m/s"
        )
        d_min = t['min_dist']
        safe_d = t['safe_dist']
        dist_var.set(
            f"Vat can gan nhat: {d_min:.2f} m (Safe: {safe_d:.2f}m | L: {t['left_dist']:.2f}m | R: {t['right_dist']:.2f}m)"
        )
        dist_lbl.configure(fg='#f87171' if d_min <= safe_d else '#cbd5e1')
        root.after(100, refresh_ui)

    refresh_ui()
    root.mainloop()
    return True


def run_cli_mode(ros_node: SpeedControllerNode) -> None:
    """Interactive terminal hotkey controller for Docker containers."""
    import termios
    import tty

    banner = (
        '\n======================================================================\n'
        '  SMART PATROL ROVER - TERMINAL SPEED & FSM CONTROLLER (24IT329 - VKU)\n'
        '======================================================================\n'
        '  [w] hoac [+] : Tang toc (+0.15 m/s, toi da 2.00 m/s)\n'
        '  [s] hoac [-] : Giam toc (-0.15 m/s, toi thieu 0.10 m/s)\n'
        '  [SPACE] / [p]: Tam dung khan cap / Tiep tuc chay (Pause / Resume)\n'
        '  [1][2][3][4] : Chon nhanh 0.40 / 0.65 / 1.20 / 1.80 m/s\n'
        '  [q]          : Thoat bang dieu khien\n'
        '----------------------------------------------------------------------'
    )
    print(banner, flush=True)

    if not sys.stdin.isatty():
        print('Non-interactive terminal detected; streaming telemetry only...', flush=True)
        while rclpy.ok():
            t = ros_node.telemetry
            print(
                f"FSM={t['state']:<8} | Set={t['target_speed']:.2f}m/s | "
                f"Act={t['actual_speed']:.2f}m/s | d_min={t['min_dist']:.2f}m",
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
                f"\r\033[K[FSM: {t['state']:<7}] "
                f"Set: {t['target_speed']:.2f} m/s | Act: {t['actual_speed']:+.2f} m/s | "
                f"Nearest: {t['min_dist']:.2f}m (Safe:{t['safe_dist']:.2f}m L:{t['left_dist']:.2f} R:{t['right_dist']:.2f})"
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
