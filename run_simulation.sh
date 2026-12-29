#!/usr/bin/env bash
# =============================================================================
# Turnkey 1-Command Launcher for Smart Autonomous Patrol Rover (ROS 2 Humble)
# Usage on Ubuntu Linux (Host or VirtualBox VM with Docker installed):
#   chmod +x run_simulation.sh
#   ./run_simulation.sh
# =============================================================================
set -e

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
IMAGE_NAME="patrol_rover_humble:latest"
CONTAINER_NAME="patrol_robot_sim"

echo "[1/4] Granting X11 display access to local Docker containers..."
xhost +local:docker >/dev/null 2>&1 || true

if ! docker image inspect "$IMAGE_NAME" >/dev/null 2>&1; then
    echo "[2/4] Building Docker image '$IMAGE_NAME' (first-time setup, ~2-4 mins)..."
    docker build -t "$IMAGE_NAME" -f "$REPO_DIR/docker/Dockerfile" "$REPO_DIR"
else
    echo "[2/4] Docker image '$IMAGE_NAME' already exists."
fi

if ! docker ps -a --format '{{.Names}}' | grep -qx "$CONTAINER_NAME"; then
    echo "[3/4] Creating container '$CONTAINER_NAME'..."
    docker run -d \
        --name "$CONTAINER_NAME" \
        --network host \
        -e DISPLAY="${DISPLAY:-:0}" \
        -e QT_X11_NO_MITSHM=1 \
        -e LIBGL_ALWAYS_SOFTWARE=1 \
        -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
        -v "$REPO_DIR":/root/patrol_ws/src/patrol_rover_description:rw \
        "$IMAGE_NAME" \
        tail -f /dev/null
else
    docker start "$CONTAINER_NAME" >/dev/null
fi

echo "[4/4] Building colcon workspace & launching 50x50m Metropolis + Speed Controller..."
docker exec "$CONTAINER_NAME" bash -c '
    pkill -9 gzserver 2>/dev/null || true
    pkill -9 gzclient 2>/dev/null || true
    pkill -9 -f "[o]bstacle_avoidance" 2>/dev/null || true
    pkill -9 -f "[s]peed_controller" 2>/dev/null || true
    pkill -9 -f "[r]qt_image_view" 2>/dev/null || true
    chmod +x /root/patrol_ws/src/patrol_rover_description/scripts/*.py
    source /opt/ros/humble/setup.bash
    cd /root/patrol_ws
    colcon build --symlink-install
'

docker exec -d \
    -e DISPLAY="${DISPLAY:-:0}" \
    -e QT_X11_NO_MITSHM=1 \
    -e LIBGL_ALWAYS_SOFTWARE=1 \
    "$CONTAINER_NAME" bash -c '
    source /opt/ros/humble/setup.bash
    source /root/patrol_ws/install/setup.bash
    ros2 launch patrol_rover_description display.launch.py enable_autopilot:=true >/tmp/gazebo_run.log 2>&1
'

sleep 3

docker exec -d \
    -e DISPLAY="${DISPLAY:-:0}" \
    "$CONTAINER_NAME" bash -c '
    source /opt/ros/humble/setup.bash
    source /root/patrol_ws/install/setup.bash
    ros2 run patrol_rover_description speed_controller.py >/tmp/speed_gui.log 2>&1
'

docker exec -d \
    -e DISPLAY="${DISPLAY:-:0}" \
    -e QT_X11_NO_MITSHM=1 \
    "$CONTAINER_NAME" bash -c '
    source /opt/ros/humble/setup.bash
    source /root/patrol_ws/install/setup.bash
    ros2 run rqt_image_view rqt_image_view /camera/image_raw >/tmp/camera_view.log 2>&1 || true
'

echo "========================================================================"
echo "  DONE! Synchronized 3-Window Demo Started:"
echo "    [Window 1] Gazebo 50x50m Urban Metropolis + Autonomous Rover"
echo "    [Window 2] Floating Speed & FSM Control Dashboard (Tkinter)"
echo "    [Window 3] Live FPV Camera Feed (rqt_image_view /camera/image_raw)"
echo "  ----------------------------------------------------------------------"
echo "  - View FSM logs : docker exec -it $CONTAINER_NAME tail -f /tmp/gazebo_run.log"
echo "  - Reopen Camera : docker exec -it $CONTAINER_NAME bash -c 'source /opt/ros/humble/setup.bash && ros2 run rqt_image_view rqt_image_view /camera/image_raw'"
echo "  - CLI Hotkeys   : docker exec -it $CONTAINER_NAME bash -c 'source /opt/ros/humble/setup.bash && source /root/patrol_ws/install/setup.bash && ros2 run patrol_rover_description speed_controller.py --cli'"
echo "========================================================================"
