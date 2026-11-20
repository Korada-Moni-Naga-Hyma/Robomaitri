#!/usr/bin/env python3
"""One robot_agent per robot (task execution + robot-to-robot cooperation).

  ros2 launch robomaitri_onem2m cooperation.launch.py
  ros2 launch robomaitri_onem2m cooperation.launch.py cooperation:=false   (baseline, no helping)
  ros2 launch robomaitri_onem2m cooperation.launch.py transport:=onem2m    (messages via oneM2M CSE, HTTP)
  ros2 launch robomaitri_onem2m cooperation.launch.py transport:=onem2m binding:=mqtt   (CSE over MQTT)
  ros2 launch robomaitri_onem2m cooperation.launch.py transport:=onem2m binding:=mqtt coordination:=engine
        (Step 4: robots follow the Coordination Engine; start context_hub and coord_engine first)
  ros2 launch robomaitri_onem2m cooperation.launch.py transport:=onem2m zones:=true coordination:=engine
        (Step 5: robots register at their zone's MN-CSE and hand over when they cross zones)

Start after multi_robot_nav.launch.py is up. Then give tasks with:
  ros2 run robomaitri_onem2m send_task robot1 rack_A rack_D  robot2 rack_D rack_C
and watch the messages with:
  ros2 run robomaitri_onem2m fleet_monitor --ros-args -p transport:=onem2m
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    with open(LaunchConfiguration('robots_file').perform(context)) as f:
        robots = yaml.safe_load(f)['robots']
    coop = LaunchConfiguration('cooperation').perform(context).lower() in ('true', '1', 'yes')
    transport = LaunchConfiguration('transport').perform(context)
    cse_url = LaunchConfiguration('cse_url').perform(context)
    cse_name = LaunchConfiguration('cse_name').perform(context)
    binding = LaunchConfiguration('binding').perform(context)
    mqtt_url = LaunchConfiguration('mqtt_url').perform(context)
    coordination = LaunchConfiguration('coordination').perform(context)
    zones = LaunchConfiguration('zones').perform(context)
    names = list(robots)
    return [
        Node(package='robomaitri_onem2m', executable='robot_agent', name='robot_agent',
             namespace=name, output='screen', emulate_tty=True,
             parameters=[{'robot_name': name, 'peers': names, 'x0': float(p['x']),
                          'y0': float(p['y']), 'yaw0': float(p.get('yaw', 0.0)),
                          'cooperation': coop, 'use_sim_time': True,
                          'transport': transport, 'cse_url': cse_url, 'cse_name': cse_name,
                          'binding': binding, 'mqtt_url': mqtt_url, 'coordination': coordination,
                          'zones': zones,
                          'notify_port': 9101 + i}])
        for i, (name, p) in enumerate(robots.items())
    ]


def generate_launch_description():
    my_path = get_package_share_directory('robomaitri_onem2m')
    return LaunchDescription([
        DeclareLaunchArgument('robots_file', default_value=os.path.join(my_path, 'config', 'robots.yaml')),
        DeclareLaunchArgument('cooperation', default_value='true'),
        DeclareLaunchArgument('transport', default_value='ros', description="'ros' or 'onem2m'"),
        DeclareLaunchArgument('cse_url', default_value='http://127.0.0.1:8080'),
        DeclareLaunchArgument('cse_name', default_value='cse-in'),
        DeclareLaunchArgument('binding', default_value='http',
                              description="oneM2M binding for robots: 'http' or 'mqtt'"),
        DeclareLaunchArgument('mqtt_url', default_value='mqtt://127.0.0.1:1883'),
        DeclareLaunchArgument('coordination', default_value='peer',
                              description="'peer' (robots decide pairwise) or 'engine' (Coordination Engine recommends)"),
        DeclareLaunchArgument('zones', default_value='',
                              description="Step 5: 'true' = zone MN-CSEs from config/zones.yaml (or a path); '' = one CSE"),
        OpaqueFunction(function=launch_setup),
    ])