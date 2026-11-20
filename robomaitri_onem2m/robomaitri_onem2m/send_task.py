#!/usr/bin/env python3
"""Give pick tasks to one or more robots at once.

  ros2 run robomaitri_onem2m send_task robot1 rack_A rack_D
  ros2 run robomaitri_onem2m send_task robot1 rack_A rack_D  robot2 rack_D rack_C

Every word starting with 'robot' begins a new robot's list. Sending both in one
command makes the two tasks arrive at the same moment, like a warehouse order batch.
"""
import json
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def parse(args):
    tasks, cur = {}, None
    for a in args:
        if a.startswith('robot'):
            cur = a
            tasks.setdefault(cur, [])
        elif cur is None:
            raise SystemExit(f"Start with a robot name, e.g. 'send_task robot1 rack_A'. Got '{a}'.")
        else:
            tasks[cur].append(a)
    return {r: racks for r, racks in tasks.items() if racks}


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--ros-args')]
    tasks = parse(args)
    if not tasks:
        print(__doc__)
        return
    rclpy.init()
    node = Node('send_task')
    pubs = {r: node.create_publisher(String, f'/{r}/task', 10) for r in tasks}

    deadline = time.time() + 5.0
    while time.time() < deadline and not all(p.get_subscription_count() > 0 for p in pubs.values()):
        rclpy.spin_once(node, timeout_sec=0.1)
    task_id = f'T{int(time.time()) % 100000}'
    for r, racks in tasks.items():
        if pubs[r].get_subscription_count() == 0:
            print(f'WARNING: no robot_agent listening on /{r}/task (is cooperation.launch.py running?)')
        pubs[r].publish(String(data=json.dumps({'task_id': task_id, 'racks': racks})))
        print(f'{r}: task {task_id} -> {racks}')
    for _ in range(5):
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
