#!/usr/bin/env python3
"""Send ONE robot to a named station (manual testing; no cooperation logic).

  ros2 run robomaitri_onem2m go_to rack_B             single robot (un-namespaced Nav2)
  ros2 run robomaitri_onem2m go_to robot2 rack_B      multi-robot: /robot2/navigate_to_pose
  ros2 run robomaitri_onem2m go_to list
  ros2 run robomaitri_onem2m go_to robot1 3.0 2.0 1.57   raw x y yaw
"""
import math
import os
import sys

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--ros-args')]
    path = os.path.join(get_package_share_directory('robomaitri_onem2m'), 'config', 'stations.yaml')
    with open(path) as f:
        stations = yaml.safe_load(f)

    if not args or args[0] == 'list':
        for name, s in stations.items():
            print(f"  {name:8s} x={s['x']:7.3f}  y={s['y']:7.3f}  yaw={s['yaw']:5.2f}")
        return

    robot = args.pop(0) if args[0].startswith('robot') else ''
    if len(args) == 3:
        name = 'custom'
        x, y, yaw = float(args[0]), float(args[1]), float(args[2])
    elif args and args[0] in stations:
        name = args[0]
        x, y, yaw = (float(stations[name][k]) for k in ('x', 'y', 'yaw'))
    else:
        print(f"Unknown station {args}. Run: ros2 run robomaitri_onem2m go_to list")
        return

    rclpy.init()
    node = Node('go_to')
    action = f'/{robot}/navigate_to_pose' if robot else '/navigate_to_pose'
    client = ActionClient(node, NavigateToPose, action)
    print(f'Waiting for {action} ...')
    if not client.wait_for_server(timeout_sec=20.0):
        print('Nav2 not available.')
        return

    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
    goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)

    def feedback(fb):
        feedback.n += 1
        if feedback.n % 20 == 0:
            print(f'  distance remaining: {fb.feedback.distance_remaining:.2f} m')
    feedback.n = 0

    print(f'{robot or "robot"} -> {name} (x={x:.2f}, y={y:.2f}, yaw={yaw:.2f})')
    fut = client.send_goal_async(goal, feedback_callback=feedback)
    rclpy.spin_until_future_complete(node, fut)
    handle = fut.result()
    if not handle.accepted:
        print('Goal rejected')
        return
    res = handle.get_result_async()
    rclpy.spin_until_future_complete(node, res)
    ok = res.result().status == GoalStatus.STATUS_SUCCEEDED
    print(f'Arrived at {name}' if ok else f'Failed to reach {name} (status {res.result().status})')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
