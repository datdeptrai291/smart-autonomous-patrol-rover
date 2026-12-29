#!/usr/bin/env python3
"""
Launch file: display.launch.py
Project: Smart Autonomous Patrol Rover (Urban City Upgrade)
Author: Nguyen Tien Dat (ID: 24IT329 - Class: 24GIT1 - VKU Da Nang)

Starts:
  1. Environment paths (GAZEBO_MODEL_PATH & offline GAZEBO_MODEL_DATABASE_URI)
  2. Gazebo Classic (gzserver + gzclient) with Urban City worlds/patrol_world.world
  3. robot_state_publisher with compiled Xacro URDF (urdf/rover.urdf.xacro)
  4. gazebo_ros spawn_entity.py at safe spawn zone (0.0, 0.0, 0.10)
  5. (Optional) obstacle_avoidance.py FSM autopilot when enable_autopilot:=true
"""

import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_name = 'patrol_rover_description'
    pkg_share = get_package_share_directory(pkg_name)
    gazebo_ros_share = get_package_share_directory('gazebo_ros')

    xacro_file = os.path.join(pkg_share, 'urdf', 'rover.urdf.xacro')
    world_file = os.path.join(pkg_share, 'worlds', 'patrol_world.world')
    custom_models_dir = os.path.join(pkg_share, 'models')

    # Build clean GAZEBO_MODEL_PATH supporting optional models/ directory & system models
    model_paths = [os.path.dirname(pkg_share), '/usr/share/gazebo-11/models']
    if os.path.isdir(custom_models_dir):
        model_paths.insert(0, custom_models_dir)
    existing_gz_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    if existing_gz_path:
        model_paths.append(existing_gz_path)
    merged_model_path = ':'.join(model_paths)

    # Compile Xacro to URDF XML string
    robot_description_xml = xacro.process_file(xacro_file).toxml()

    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    enable_autopilot = LaunchConfiguration('enable_autopilot')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use Gazebo simulation clock (/clock)',
    )
    declare_gui = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='Launch Gazebo graphical client (gzclient)',
    )
    declare_autopilot = DeclareLaunchArgument(
        'enable_autopilot',
        default_value='false',
        description='Automatically launch FSM obstacle_avoidance.py node',
    )

    # Prevent Gazebo from hanging on online model queries & register local model paths
    disable_online_db = SetEnvironmentVariable(
        name='GAZEBO_MODEL_DATABASE_URI',
        value='',
    )
    set_gazebo_model_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=merged_model_path,
    )

    # 1. Gazebo Classic simulation
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': world_file,
            'gui': gui,
            'verbose': 'false',
        }.items(),
    )

    # 2. Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {
                'robot_description': robot_description_xml,
                'use_sim_time': use_sim_time,
            }
        ],
    )

    # 3. Spawn patrol_rover inside safe zone (0.0, 0.0, 0.10)
    spawn_rover_node = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_patrol_rover',
        output='screen',
        arguments=[
            '-entity', 'patrol_rover',
            '-topic', 'robot_description',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.10',
            '-Y', '0.0',
        ],
    )

    # 4. Optional FSM Autonomous Controller + Headless AI Camera Scanner
    enable_vision_headless = LaunchConfiguration('enable_vision_headless')
    declare_vision_headless = DeclareLaunchArgument(
        'enable_vision_headless',
        default_value='false',
        description='Launch headless camera_scanner.py inside display.launch.py (set false when launching floating GUI HUD)',
    )

    autopilot_node = Node(
        package=pkg_name,
        executable='obstacle_avoidance.py',
        name='patrol_fsm_controller',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(enable_autopilot),
    )

    vision_headless_node = Node(
        package=pkg_name,
        executable='camera_scanner.py',
        name='patrol_camera_scanner',
        output='screen',
        arguments=['--headless'],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(enable_vision_headless),
    )

    return LaunchDescription(
        [
            declare_use_sim_time,
            declare_gui,
            declare_autopilot,
            declare_vision_headless,
            disable_online_db,
            set_gazebo_model_path,
            gazebo,
            robot_state_publisher_node,
            spawn_rover_node,
            autopilot_node,
            vision_headless_node,
        ]
    )
