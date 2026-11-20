#!/usr/bin/env python3
"""Gazebo Fortress warehouse + N bcr_bots (robot1, robot2, ...) from config/robots.yaml.

  ros2 launch robomaitri_onem2m multi_robot_sim.launch.py
  ros2 launch robomaitri_onem2m multi_robot_sim.launch.py camera:=false     (lighter)

Each robot gets its own namespace, Gazebo topics and TF tree:
  /robotN/cmd_vel  /robotN/odom  /robotN/scan  /robotN/depth_scan  /robotN/tf  /robotN/tf_static
Frames inside each tree are the usual odom, base_footprint, base_link, ... (Nav2 multi-robot style).

bcr_bot's robot description is reused unchanged: it is generated with xacro and only the
Gazebo topic names are rewritten per robot here, so nothing in bcr_bot needs editing.
"""
import os
import re

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TF_REMAP = [('/tf', 'tf'), ('/tf_static', 'tf_static')]


def make_urdf(bcr_path, name, camera, load_world_systems):
    doc = xacro.process_file(os.path.join(bcr_path, 'urdf', 'bcr_bot.xacro'), mappings={
        'camera_enabled': 'true' if camera else 'false',
        'stereo_camera_enabled': 'false',
        'two_d_lidar_enabled': 'true',
        'odometry_source': 'world',
        'wheel_odom_topic': 'odom',
        'sim_ign': 'true',
    })
    urdf = doc.toxml()
    rules = [
        (r'<topic>\s*/cmd_vel\s*</topic>', f'<topic>/{name}/cmd_vel</topic>'),
        (r'<odom_topic>\s*odom\s*</odom_topic>', f'<odom_topic>/{name}/odom</odom_topic>'),
        (r'<tf_topic>\s*/tf\s*</tf_topic>', f'<tf_topic>/{name}/tf</tf_topic>'),
        (r'<topic>\s*scan\s*</topic>', f'<topic>/{name}/scan</topic>'),
        (r'<topic>\s*imu\s*</topic>', f'<topic>/{name}/imu</topic>'),
    ]
    if camera:
        rules += [
            (r'<topic>\s*kinect_camera\s*</topic>', f'<topic>/{name}/kinect_camera</topic>'),
            (r'<camera_info_topic>\s*kinect_camera/camera_info\s*</camera_info_topic>',
             f'<camera_info_topic>/{name}/kinect_camera/camera_info</camera_info_topic>'),
        ]
    missing = []
    for pat, rep in rules:
        urdf, n = re.subn(pat, rep, urdf)
        if n == 0:
            missing.append(pat)
    if not load_world_systems:
        # Sensors and Imu are world-level Gazebo systems; load them once (with robot1) only.
        urdf = re.sub(r'<plugin[^>]*ignition-gazebo-(sensors|imu)-system.*?</plugin>', '', urdf, flags=re.S)
    return urdf, missing


def launch_setup(context):
    bcr_path = get_package_share_directory('bcr_bot')
    my_path = get_package_share_directory('robomaitri_onem2m')
    camera = LaunchConfiguration('camera').perform(context).lower() in ('true', '1', 'yes')
    world = LaunchConfiguration('world').perform(context)
    with open(LaunchConfiguration('robots_file').perform(context)) as f:
        robots = yaml.safe_load(f)['robots']

    actions = [
        LogInfo(msg=f'World: {world}'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': f'{world} -r'}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'], output='screen'),
    ]

    for i, (name, pose) in enumerate(robots.items()):
        urdf, missing = make_urdf(bcr_path, name, camera, load_world_systems=(i == 0))
        if missing:
            actions.append(LogInfo(msg=f'[{name}] WARNING: could not rewrite {missing} in bcr_bot URDF'))

        bridge_args = [
            f'/{name}/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            f'/{name}/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            f'/{name}/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
            f'/{name}/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            f'/{name}/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
            f'/world/default/model/{name}/joint_state@sensor_msgs/msg/JointState[ignition.msgs.Model',
        ]
        if camera:
            bridge_args.append(
                f'/{name}/kinect_camera/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked')

        robot_nodes = [
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 namespace=name, output='screen',
                 parameters=[{'robot_description': urdf, 'use_sim_time': True}],
                 remappings=TF_REMAP),
            Node(package='ros_gz_bridge', executable='parameter_bridge', name=f'{name}_bridge',
                 arguments=bridge_args, output='screen',
                 remappings=[(f'/world/default/model/{name}/joint_state', f'/{name}/joint_states')]),
            TimerAction(period=2.0 + 3.0 * i, actions=[
                Node(package='ros_gz_sim', executable='create', output='screen',
                     arguments=['-topic', f'/{name}/robot_description', '-name', name,
                                '-x', str(pose['x']), '-y', str(pose['y']), '-z', '0.28',
                                '-Y', str(pose.get('yaw', 0.0))])]),
        ]
        if camera:
            robot_nodes += [
                Node(package='tf2_ros', executable='static_transform_publisher', namespace=name,
                     arguments=['--frame-id', 'kinect_camera',
                                '--child-frame-id', f'{name}/base_footprint/kinect_camera'],
                     remappings=TF_REMAP),
                # Depth camera 3D points -> 2D scan (sees shelf faces, not just rack legs)
                Node(package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
                     name='depth_to_scan', namespace=name, output='screen',
                     remappings=[('cloud_in', f'/{name}/kinect_camera/points'),
                                 ('scan', f'/{name}/depth_scan')] + TF_REMAP,
                     parameters=[{'use_sim_time': True, 'target_frame': 'base_link',
                                  'transform_tolerance': 0.05, 'min_height': -0.12,
                                  'max_height': 1.80, 'angle_min': -0.955, 'angle_max': 0.9575,
                                  'angle_increment': 0.01, 'scan_time': 0.1, 'range_min': 0.2,
                                  'range_max': 10.0, 'use_inf': True}]),
            ]
        actions += [LogInfo(msg=f'Spawning {name} at ({pose["x"]}, {pose["y"]})')] + robot_nodes
    return actions


def generate_launch_description():
    bcr_path = get_package_share_directory('bcr_bot')
    my_path = get_package_share_directory('robomaitri_onem2m')
    my_world = os.path.join(my_path, 'worlds', 'small_warehouse.sdf')
    default_world = my_world if os.path.exists(my_world) else os.path.join(bcr_path, 'worlds', 'small_warehouse.sdf')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('robots_file', default_value=os.path.join(my_path, 'config', 'robots.yaml')),
        DeclareLaunchArgument('camera', default_value='true',
                              description='Depth camera + depth_scan on every robot'),
        AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', os.path.join(bcr_path, 'worlds')),
        AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', os.path.join(bcr_path, 'models')),
        OpaqueFunction(function=launch_setup),
    ])
