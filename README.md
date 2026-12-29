# Smart Autonomous Patrol Rover (ROS 2 Humble & Gazebo Classic 11)

![Live 3-Window 360-LiDAR, Waypoint Route & AI Camera Fusion HUD](docs/images/ai_360_waypoint_3windows.png)

An open-source **Autonomous Urban Patrol Rover** simulation package (`patrol_rover_description`) built on **ROS 2 Humble Hawksbill**, **Gazebo Classic 11**, and **Docker** on Ubuntu Linux.

- **Institution:** Vietnam – Korea University of Information & Communication Technology (VKU) — Faculty of Computer Science  
- **Class:** `24GIT1` | **Course:** Final Project – Linux OSS 2026  
- **Instructor:** **Dr. Nguyễn Nhật Ân**  
- **Authors:** **Nguyễn Tiến Đạt**, **Châu Anh Vũ**, **Trần Viết Lộc**, **Vũ Hải Đăng**

---

## Key Features

1. **50m × 50m Offline SDF Urban Metropolis (`worlds/patrol_world.world`):**
   - Instant `< 2.0 s` 100% offline startup inside Docker (zero hangs on legacy online model servers, optimized `~13.5 FPS` even on VirtualBox software OpenGL).
   - Central fountain roundabout, 4 radial boulevards, outer ring avenues, high-rise apartments, colorful shophouses, covered bus shelter + transit bus, botanical mini park, active tower-crane construction site, roadwork traffic cones (`0.46 m`), 7 parked vehicles, and **5 dynamic walking pedestrians** (`walk.dae` paired with synchronized ODE collision hitboxes for real-time `/scan` detection).
2. **Physically Balanced High-Speed Rover with 360° Planar LiDAR (`urdf/rover.urdf.xacro`):**
   - Analytical inertia macros, high-traction rear drive wheels (`μ = 1.5`, `35 Nm` torque, `8.0` wheel acceleration) + near-zero-friction front spherical caster (`μ = 0.001`).
   - **Omnidirectional 360° planar LiDAR** (`[-π, +π]` rad, `180` rays, `0.08 – 8.0 m` @ `20 Hz`, roof-mounted at `19.5 cm` elevation to clear the chassis for unobstructed 360° scanning including rear `BACKING` protection, while catching `0.24 m` curbs, `0.46 m` cones, vehicles, and pedestrian legs) + front RGB dashcam (`/camera/image_raw`).
3. **Hybrid 9-Waypoint Route Navigator & Vision-Fused Adaptive FSM (`scripts/obstacle_avoidance.py`):**
   - Scheduled **9-Waypoint Grand Urban Patrol Circuit** (`WP1`–`WP9`, marked with glowing cyan asphalt rings) using closed-loop `/odom (x, y, yaw)` heading pursuit blended with local obstacle repulsion (`ROUTE` ↔ `FREE` live toggle).
   - **Context-Aware Vision + LiDAR Policy:** `YIELD_PED` (*stops & waits politely* when AI Camera + LiDAR detects a crossing pedestrian) vs `BACKING → TURNING` (*reverses with 360° rear-collision guard & bypasses* static walls, cones, vehicles, or dropped boxes) across **`0.10 – 2.00 m/s`**.
   - **Per-ray local-neighborhood `inf`/`NaN` sanitization** + **velocity-adaptive braking envelope** $d_{\text{safe}}(v) = 0.85 + 0.58 \cdot \max(0, v - 0.50)$ + odometry anti-stuck watchdog.
4. **AI Camera + 360° LiDAR Sensor Fusion & Snapshot Logger (`scripts/camera_scanner.py`):**
   - Projects 3D LiDAR obstacle clusters onto 2D `/camera/image_raw` bounding boxes and classifies **`PEDESTRIAN`**, **`CONE`**, **`VEHICLE`**, **`WALL/CURB`**, and **`OBSTACLE`** with exact fused distances in meters + a live **360° Mini-Radar & Waypoint Compass HUD** (`/camera/image_annotated`, `/vision_detection`).
   - Automatically saves annotated incident PNG snapshots tagged with `/odom (x, y)` coordinates to `/tmp/patrol_snapshots/`.
5. **Dual-Mode Live Speed, Waypoint & Vision Dashboard (`scripts/speed_controller.py`):**
   - **Always-on-Top Tkinter GUI Dashboard** (`+0.15 m/s`, `-0.15 m/s`, `Pause/Resume`, presets `0.4 / 0.65 / 1.2 / 1.8 m/s`, `Route/Free` mode toggle `[M]`, `Next Waypoint` `[N]`, live 360° LiDAR & Camera AI readout).
   - **Interactive Terminal Hotkey TUI (`--cli`)** (`W/+`, `S/-`, `Space`, `1-4`, `M`, `N`).

---

## System Architecture & FSM Pipeline

![System Architecture](docs/images/system_architecture.png)

![FSM & Sanitization Pipeline](docs/images/fsm_pipeline.png)

---

## Repository Structure

```text
smart-autonomous-patrol-rover/          # ROS 2 package: patrol_rover_description
├── CMakeLists.txt                      # ament_cmake build & executable install rules
├── package.xml                         # ROS 2 Format-3 package manifest
├── run_simulation.sh                   # 1-command Docker build & launch script (Ubuntu)
├── docker/
│   └── Dockerfile                      # Reproducible ROS 2 Humble + Gazebo 11 + Tkinter image
├── launch/
│   └── display.launch.py               # Offline GAZEBO_MODEL_PATH setup, Xacro & entity spawn
├── urdf/
│   └── rover.urdf.xacro                # Differential-drive rover, 8m 91-ray laser & RGB camera
├── worlds/
│   └── patrol_world.world              # 50m x 50m pure-SDF Metropolis & 5 dynamic pedestrians
├── scripts/
│   ├── obstacle_avoidance.py           # 25 Hz Velocity-Adaptive FSM & inf/NaN sanitizer
│   └── speed_controller.py             # Floating Tkinter GUI & --cli hotkey speed controller
└── docs/images/                        # Simulation screenshots & architecture diagrams
```

---

## Quick Start Option A — 1-Command Docker Run (Recommended for Any Ubuntu / VirtualBox)

Works on **any Ubuntu version (20.04 / 22.04 / 24.04 / 26.04)** with Docker installed:

```bash
git clone https://github.com/datdeptrai291/smart-autonomous-patrol-rover.git
cd smart-autonomous-patrol-rover
chmod +x run_simulation.sh
./run_simulation.sh
```

Within seconds, **all 3 synchronized live demo windows** will pop up on your Ubuntu desktop:
1. **3D Gazebo 50m × 50m Metropolis** (third-person world view + 91-ray laser fan)
2. **Floating Speed & FSM Control Panel** (real-time `d_min`, `safe_dist`, speed & `FORWARD → BACKING → TURNING` state)
3. **Live FPV Camera Feed (`rqt_image_view /camera/image_raw`)** (first-person onboard view of pedestrians & obstacles)

> **Interactive Defense Tip:** Drop a **Box** from the Gazebo top toolbar directly in front of the rover (or wait at a pedestrian crosswalk) to watch all 3 windows react simultaneously in real time!

---

## Project Documentation & Presentation Slides

- **Presentation Slides (`.pptx` & `.pdf`):** [`docs/slides/`](docs/slides/)
- **Final Technical Report (`.pdf` & `.docx`):** [`docs/report/`](docs/report/)
- **Team Roles, 3-Window Live Demo & Defense Q&A Guide (Vietnamese):** [`docs/DEFENSE_STUDY_GUIDE_VI.md`](docs/DEFENSE_STUDY_GUIDE_VI.md)

---

## Quick Start Option B — Standard ROS 2 Humble `colcon` Workspace (3 Terminals)

If you already have an Ubuntu 22.04 environment or a running `osrf/ros:humble-desktop` container:

### 1. Install Dependencies & Build Workspace
```bash
sudo apt-get update && sudo apt-get install -y \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-xacro \
    ros-humble-robot-state-publisher \
    ros-humble-rqt-image-view \
    python3-tk \
    python3-colcon-common-extensions

mkdir -p ~/patrol_ws/src
cd ~/patrol_ws/src
git clone https://github.com/datdeptrai291/smart-autonomous-patrol-rover.git patrol_rover_description

chmod +x ~/patrol_ws/src/patrol_rover_description/scripts/*.py
cd ~/patrol_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source ~/patrol_ws/install/setup.bash
```

### 2. Run in 3 Terminals
- **Terminal 1 — Launch Gazebo 50m × 50m Metropolis & Spawn Rover:**
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/patrol_ws/install/setup.bash
  export LIBGL_ALWAYS_SOFTWARE=1   # Recommended inside VirtualBox / VMs without discrete GPU
  ros2 launch patrol_rover_description display.launch.py
  ```
- **Terminal 2 — Launch Adaptive FSM Autonomous Controller:**
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/patrol_ws/install/setup.bash
  ros2 run patrol_rover_description obstacle_avoidance.py --ros-args -p use_sim_time:=true
  ```
- **Terminal 3 — Open Live Speed Controller (GUI or CLI Hotkeys):**
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/patrol_ws/install/setup.bash

  # Mode 1: Floating Graphical Button Panel (Tkinter)
  ros2 run patrol_rover_description speed_controller.py

  # Mode 2: Terminal Hotkey Dashboard (W/+, S/-, Space, 1-4)
  ros2 run patrol_rover_description speed_controller.py --cli
  ```
- **Terminal 4 (Optional — Recommended for Live 3-Window Defense Demo) — Open FPV Camera Stream:**
  ```bash
  source /opt/ros/humble/setup.bash
  ros2 run rqt_image_view rqt_image_view /camera/image_raw
  ```

---

## Live Speed & Telemetry Controls

| Action | GUI Dashboard Button | Terminal Hotkey (`--cli`) | ROS 2 CLI Equivalent |
| :--- | :--- | :--- | :--- |
| **Speed Up (`+0.15 m/s`)** | `+ TANG TOC (+0.15 m/s)` | `w` / `+` | `ros2 param set /patrol_fsm_controller patrol_speed 1.2` |
| **Slow Down (`-0.15 m/s`)** | `- GIAM TOC (-0.15 m/s)` | `s` / `-` | `ros2 param set /patrol_fsm_controller patrol_speed 0.4` |
| **Pause / Resume** | `TAM DUNG / TIEP TUC` | `SPACE` or `p` | `ros2 param set /patrol_fsm_controller paused true` |
| **Speed Presets** | `0.4` / `0.65` / `1.2` / `1.8` | Keys `1`, `2`, `3`, `4` | Up to `2.00 m/s` max speed |

---

## Gallery

| Central Fountain Roundabout (`50m × 50m`) | Dynamic Pedestrian Yielding on Crosswalk |
| :---: | :---: |
| ![Roundabout](docs/images/metropolis_roundabout.png) | ![Pedestrian Yielding](docs/images/pedestrian_yielding.png) |
