#!/usr/bin/env python3
"""One Nav2 stack (map_server + AMCL + planner/controller) per robot, each in its namespace,
plus ONE RViz window showing the whole fleet on the shared map.

  ros2 launch robomaitri_onem2m multi_robot_nav.launch.py
  ros2 launch robomaitri_onem2m multi_robot_nav.launch.py rviz:=false          (no RViz)
  ros2 launch robomaitri_onem2m multi_robot_nav.launch.py robot_rviz:=true     (extra RViz per robot, debugging)

Start this AFTER multi_robot_sim.launch.py shows both robots in Gazebo.
Per-robot params are generated from config/nav2_multirobot_params.yaml by replacing
ROBOT_NAME / INIT_X / INIT_Y / INIT_THETA with each robot's values from config/robots.yaml.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, Shutdown, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    nav2_dir = get_package_share_directory('nav2_bringup')
    my_path = get_package_share_directory('robomaitri_onem2m')
    map_yaml = LaunchConfiguration('map').perform(context)

    # Fail early and clearly if the map image is missing (the most common setup mistake)
    with open(map_yaml) as f:
        img = yaml.safe_load(f)['image']
    img_path = img if os.path.isabs(img) else os.path.join(os.path.dirname(map_yaml), img)
    if not os.path.exists(img_path):
        return [LogInfo(msg=f'MAP IMAGE NOT FOUND: {img_path}\n'
                            f'  Copy the .pgm next to {os.path.basename(map_yaml)} in robomaitri_onem2m/maps/ '
                            f'and run colcon build again.'),
                Shutdown(reason='map image missing')]

    with open(LaunchConfiguration('robots_file').perform(context)) as f:
        robots = yaml.safe_load(f)['robots']
    with open(os.path.join(my_path, 'config', 'nav2_multirobot_params.yaml')) as f:
        template = f.read()

    actions = [LogInfo(msg=f'Map: {map_yaml}')]
    for i, (name, pose) in enumerate(robots.items()):
        params = (template.replace('ROBOT_NAME', name)
                  .replace('INIT_X', str(float(pose['x'])))
                  .replace('INIT_Y', str(float(pose['y'])))
                  .replace('INIT_THETA', str(float(pose.get('yaw', 0.0)))))
        tmp = tempfile.NamedTemporaryFile('w', prefix=f'nav2_{name}_', suffix='.yaml', delete=False)
        tmp.write(params)
        tmp.close()

        group = GroupAction([
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(nav2_dir, 'launch', 'bringup_launch.py')),
                launch_arguments={'namespace': name, 'use_namespace': 'True', 'map': map_yaml,
                                  'params_file': tmp.name, 'use_sim_time': 'True',
                                  'autostart': 'True', 'use_composition': 'True'}.items()),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(nav2_dir, 'launch', 'rviz_launch.py')),
                condition=IfCondition(LaunchConfiguration('robot_rviz')),
                launch_arguments={'namespace': name, 'use_namespace': 'True',
                                  'rviz_config': os.path.join(nav2_dir, 'rviz', 'nav2_namespaced_view.rviz'),
                                  }.items()),
        ])
        actions += [LogInfo(msg=f'Nav2 for {name}: params {tmp.name}'),
                    TimerAction(period=5.0 * i, actions=[group])]

    # One RViz for the whole fleet
    actions += [
        Node(package='robomaitri_onem2m', executable='fleet_viz', name='fleet_viz', output='screen',
             parameters=[{'robots': list(robots), 'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
        Node(package='rviz2', executable='rviz2', name='fleet_rviz', output='screen',
             arguments=['-d', os.path.join(my_path, 'rviz', 'fleet.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]
    return actions


def generate_launch_description():
    my_path = get_package_share_directory('robomaitri_onem2m')
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(my_path, 'maps', 'bcr_map.yaml')),
        DeclareLaunchArgument('robots_file', default_value=os.path.join(my_path, 'config', 'robots.yaml')),
        DeclareLaunchArgument('rviz', default_value='true', description='One RViz for the whole fleet'),
        DeclareLaunchArgument('robot_rviz', default_value='false', description='Extra RViz per robot'),
        OpaqueFunction(function=launch_setup),
    ])
