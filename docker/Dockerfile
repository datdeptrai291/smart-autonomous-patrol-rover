FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive \
    QT_X11_NO_MITSHM=1 \
    GAZEBO_MODEL_DATABASE_URI=""

RUN apt-get update && apt-get install -y --no-install-recommends \
    gazebo \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-xacro \
    ros-humble-robot-state-publisher \
    ros-humble-joint-state-publisher \
    ros-humble-rqt-image-view \
    python3-tk \
    python3-colcon-common-extensions \
    psmisc \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /root/patrol_ws
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc && \
    echo "[ -f /root/patrol_ws/install/setup.bash ] && source /root/patrol_ws/install/setup.bash" >> /root/.bashrc
