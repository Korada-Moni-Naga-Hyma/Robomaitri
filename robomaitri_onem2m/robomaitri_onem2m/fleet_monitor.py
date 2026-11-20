#!/usr/bin/env python3
"""Watch the fleet: every robot-to-robot message as it happens, plus a status table.

  ros2 run robomaitri_onem2m fleet_monitor
  ros2 run robomaitri_onem2m fleet_monitor --ros-args -p transport:=onem2m
  ros2 run robomaitri_onem2m fleet_monitor --ros-args -p transport:=onem2m -p zones:=true
  ros2 run robomaitri_onem2m fleet_monitor --ros-args -p robots:="['robot1','robot2']" -p csv:=/tmp/fleet.csv

Shows exactly what each robot can see of the others (STATUS) and the negotiation
(TASK_ANNOUNCE, HELP_REQUEST, HELP_ACCEPT/REJECT, PICKED, DELIVERED, SUMMARY),
with the one-way message latency. With csv set, every message is logged for analysis
(later: compare ROS 2 vs oneM2M/MEC latency).
"""
import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import String

QOS = QoSProfile(depth=50, reliability=QoSReliabilityPolicy.RELIABLE,
                 durability=QoSDurabilityPolicy.VOLATILE)


class FleetMonitor(Node):
    def __init__(self):
        super().__init__('fleet_monitor')
        robots = self.declare_parameter('robots', ['robot1', 'robot2']).value
        csv_path = self.declare_parameter('csv', '').value
        self.table_period = float(self.declare_parameter('table_period', 3.0).value)
        self.status = {}
        self.csv = open(csv_path, 'a') if csv_path else None
        if self.csv and self.csv.tell() == 0:
            self.csv.write('rx_time,type,from,to,latency_ms,json\n')
        transport = self.declare_parameter('transport', 'ros').value
        if transport == 'onem2m':
            from robomaitri_onem2m.onem2m import FleetMember, load_zones
            cse_url = self.declare_parameter('cse_url', 'http://127.0.0.1:8080').value
            cse_name = self.declare_parameter('cse_name', 'cse-in').value
            port = int(self.declare_parameter('notify_port', 19100).value)
            # Registers as AE 'fleetMonitor', discovers robots by label, subscribes to every
            # robot's status and inbox, and maintains the 'robots' group used for broadcasts.
            zones = load_zones(str(self.declare_parameter(       # Step 5: -p zones:=true
                'zones', '', ParameterDescriptor(dynamic_typing=True)).value))
            self.member = FleetMember('fleetMonitor', robots, cse_url, cse_name, port,
                                      role='monitor', log=print, zones=zones)
            self._seen = {}
            self.create_timer(0.05, self._drain_onem2m)
            where = f'oneM2M CSE {cse_url}/{cse_name}'
        else:
            self.create_subscription(String, '/fleet/status', self.on_msg, QOS)
            self.create_subscription(String, '/fleet/announce', self.on_msg, QOS)
            for r in robots:
                self.create_subscription(String, f'/{r}/inbox', self.on_msg, QOS)
            where = 'ROS 2 topics'
        self.create_timer(self.table_period, self.print_table)
        print(f'Monitoring {robots} via {where}\n')

    def _drain_onem2m(self):
        now = time.time()
        for _sur, m in self.member.poll():
            if not isinstance(m, dict) or not m.get('from'):
                continue
            if m.get('type') != 'STATUS':
                # a group broadcast lands in every robot's inbox: show it once
                key = (m.get('from'), m.get('type'), m.get('ts'), m.get('to'))
                if key in self._seen:
                    continue
                self._seen[key] = now
            self.on_msg(String(data=json.dumps(m)))
        if len(self._seen) > 500:
            self._seen = {k: t for k, t in self._seen.items() if now - t < 60}

    def on_msg(self, ros_msg):
        now = time.time()
        try:
            m = json.loads(ros_msg.data)
        except ValueError:
            return
        lat = (now - m.get('ts', now)) * 1000.0
        if self.csv:
            self.csv.write(f'{now:.3f},{m.get("type")},{m.get("from")},{m.get("to", "*")},{lat:.1f},'
                           f'"{ros_msg.data.replace(chr(34), chr(39))}"\n')
            self.csv.flush()
        if m.get('type') == 'STATUS':
            self.status[m['from']] = m
            return
        body = {k: v for k, v in m.items() if k not in ('type', 'from', 'to', 'ts')}
        print(f'{time.strftime("%H:%M:%S")}  {m.get("from"):>7} -> {m.get("to", "ALL"):<7} '
              f'{m.get("type"):<14} {json.dumps(body)}   ({lat:.0f} ms)')

    def print_table(self):
        if not self.status:
            return
        print(f'\n--- fleet status {time.strftime("%H:%M:%S")} ' + '-' * 60)
        for name, s in sorted(self.status.items()):
            p = s.get('pose', {})
            print(f'  {name:7} {s.get("state", "?"):10} pos ({p.get("x", 0):6.2f}, {p.get("y", 0):6.2f})  '
                  f'target {str(s.get("target")):8} route {s.get("route")}  '
                  f'load {s.get("load")}/{s.get("capacity")}  battery {s.get("battery")}%')
        print('-' * 96 + '\n')


def main():
    rclpy.init()
    node = FleetMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()