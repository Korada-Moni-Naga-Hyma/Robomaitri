#!/usr/bin/env python3
"""
MEC Twin Bridge (RoboMaitri, final phase).

Mirrors the Gazebo robots into the ETSI MEC sandbox and reports the MEC-decided zone.

  /<robot>/amcl_pose  (map frame = warehouse frame, same pose robot_agent uses)
        |  POST  <sandbox>/gis/v1/geodata/<robot>        (sandbox GIS engine)
        v
  sandbox MOBILITY automation picks the PoA (poa-zoneA / poa-zoneB)
        |  GET   <sandbox>/<mep>/location/v3/queries/users   (ETSI MEC 013 Location API)
        v
  /<robot>/mec_zone   std_msgs/String, JSON:
        {"robot", "zone" (A/B), "mec_zone", "poa", "x", "y", "stamp", "decision_ms"}

decision_ms = time from the first pose that put the robot beyond its zone's coverage
edge until MEC 013 reported the new zone (the MEC handover decision delay).

Two worker threads, each with "latest value" semantics, so a slow sandbox never builds
a backlog of stale requests:
  push thread: sends the newest pose of each robot that moved >= min_move
  poll thread: one MEC 013 query at a time, then sleeps until the next period
Every handover is appended to a CSV (param csv, default ~/.ros/mec_handovers.csv).
"""
import csv
import json
import math
import os
import ssl
import threading
import time
import urllib.request

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String


def m_per_deg(lat_deg):
    """Metres per degree of latitude / longitude on the WGS84 ellipsoid."""
    p = math.radians(lat_deg)
    m_lat = 111132.92 - 559.82 * math.cos(2 * p) + 1.175 * math.cos(4 * p)
    m_lon = 111412.84 * math.cos(p) - 93.5 * math.cos(3 * p)
    return m_lat, m_lon


class Stats:
    """Running min / mean / max of request round-trip times (ms)."""
    def __init__(self):
        self.n, self.total, self.lo, self.hi, self.fail = 0, 0.0, None, None, 0

    def add(self, ms):
        self.n += 1
        self.total += ms
        self.lo = ms if self.lo is None else min(self.lo, ms)
        self.hi = ms if self.hi is None else max(self.hi, ms)

    def text(self):
        if not self.n:
            return f'n=0 fail={self.fail}'
        return (f'n={self.n} min={self.lo:.0f} mean={self.total / self.n:.0f} '
                f'max={self.hi:.0f} ms fail={self.fail}')


class MecTwinBridge(Node):
    def __init__(self):
        super().__init__('mec_twin_bridge')
        p = self.declare_parameter
        self.robots = list(p('robots', ['robot1', 'robot2']).value)
        self.base = str(p('sandbox_url', 'https://10.97.0.248').value).rstrip('/')
        self.sbx = str(p('sandbox', 'sbx43v1mdf').value)
        self.mep = str(p('mep', 'mep1').value)
        self.lat0 = float(p('lat0', 17.5937).value)       # warehouse (0,0) on the map
        self.lon0 = float(p('lon0', 78.1236).value)
        self.rate = float(p('rate_hz', 5.0).value)        # pose push rate
        self.poll = float(p('poll_hz', 5.0).value)        # MEC 013 poll rate
        self.min_move = float(p('min_move', 0.05).value)  # m, skip tiny updates
        self.timeout = float(p('http_timeout', 2.0).value)
        self.csv_path = os.path.expanduser(str(p('csv', '~/.ros/mec_handovers.csv').value))
        # MEC zone -> RoboMaitri zone, and the coverage edges (zones.yaml boundary +- hysteresis)
        self.zone_map = {'zone1': 'A', 'zone2': 'B'}
        self.edge_a_to_b = float(p('edge_a_to_b', -4.2).value)  # leaving A below this y
        self.edge_b_to_a = float(p('edge_b_to_a', -3.4).value)  # leaving B above this y

        self.m_lat, self.m_lon = m_per_deg(self.lat0)
        self.ctx = ssl._create_unverified_context()       # sandbox uses a self-signed cert
        self.lock = threading.Lock()
        self.stop = threading.Event()

        self.pose = {r: None for r in self.robots}        # latest (x, y)
        self.sent = {r: None for r in self.robots}        # last (x, y) pushed
        self.zone = {r: None for r in self.robots}        # last MEC zone seen
        self.pending = {r: None for r in self.robots}     # time robot crossed its coverage edge
        self.st_push, self.st_poll = Stats(), Stats()
        self.pubs = {}

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        for r in self.robots:
            self.create_subscription(PoseWithCovarianceStamped, f'/{r}/amcl_pose',
                                     lambda m, r=r: self.on_pose(r, m), latched)
            self.pubs[r] = self.create_publisher(String, f'/{r}/mec_zone', latched)

        os.makedirs(os.path.dirname(self.csv_path), exist_ok=True)
        if not os.path.exists(self.csv_path):
            with open(self.csv_path, 'w', newline='') as f:
                csv.writer(f).writerow(['wall_time', 'robot', 'from', 'to', 'poa', 'x', 'y',
                                        'decision_ms', 'push_mean_ms', 'poll_mean_ms'])

        self.threads = [threading.Thread(target=self.push_loop, daemon=True),
                        threading.Thread(target=self.poll_loop, daemon=True)]
        for t in self.threads:
            t.start()
        self.create_timer(30.0, self.report)
        self.get_logger().info(
            f'MEC twin bridge: {self.robots} -> {self.base}/{self.sbx} (GIS + {self.mep} MEC 013), '
            f'origin=({self.lat0}, {self.lon0}), push {self.rate} Hz, poll {self.poll} Hz, '
            f'csv={self.csv_path}')

    # ---------- HTTP ----------
    def http(self, method, path, body=None):
        data = json.dumps(body).encode() if body is not None else None
        req = urllib.request.Request(f'{self.base}/{self.sbx}/{path}', data=data, method=method,
                                     headers={'Content-Type': 'application/json'})
        with urllib.request.urlopen(req, context=self.ctx, timeout=self.timeout) as r:
            txt = r.read().decode()
            return json.loads(txt) if txt.strip() else {}

    # ---------- Gazebo -> sandbox ----------
    def on_pose(self, robot, msg):
        q = msg.pose.pose.position
        with self.lock:
            self.pose[robot] = (q.x, q.y)

    def to_geo(self, x, y):
        return [round(self.lon0 + x / self.m_lon, 7), round(self.lat0 + y / self.m_lat, 7)]

    def push_loop(self):
        period = 1.0 / self.rate
        while not self.stop.is_set():
            t_start = time.time()
            for r in self.robots:
                with self.lock:
                    cur, last, zone = self.pose[r], self.sent[r], self.zone[r]
                if cur is None:
                    continue
                if last is not None and math.hypot(cur[0] - last[0], cur[1] - last[1]) < self.min_move:
                    continue
                with self.lock:
                    # start the decision timer when the robot first passes its zone's coverage edge
                    if self.pending[r] is None and (
                            (zone == 'A' and cur[1] < self.edge_a_to_b) or
                            (zone == 'B' and cur[1] > self.edge_b_to_a)):
                        self.pending[r] = time.time()
                body = {'assetName': r, 'assetType': 'UE', 'subType': 'UE',
                        'location': {'type': 'Point', 'coordinates': self.to_geo(*cur)}}
                t0 = time.time()
                try:
                    self.http('POST', f'gis/v1/geodata/{r}', body)
                    self.st_push.add((time.time() - t0) * 1000.0)
                    with self.lock:
                        self.sent[r] = cur
                except Exception as e:
                    self.st_push.fail += 1
                    self.get_logger().warn(f'{r}: GIS update failed: {e}', throttle_duration_sec=5.0)
            self.stop.wait(max(0.0, period - (time.time() - t_start)))

    # ---------- sandbox (MEC 013) -> ROS ----------
    def poll_loop(self):
        period = 1.0 / self.poll
        while not self.stop.is_set():
            t_start = time.time()
            try:
                users = self.http('GET', f'{self.mep}/location/v3/queries/users')['userList'].get('user', [])
                self.st_poll.add((time.time() - t_start) * 1000.0)
                self.handle_users(users, time.time())
            except Exception as e:
                self.st_poll.fail += 1
                self.get_logger().warn(f'MEC 013 query failed: {e}', throttle_duration_sec=5.0)
            self.stop.wait(max(0.0, period - (time.time() - t_start)))

    def handle_users(self, users, now):
        for u in users:
            r = u.get('address')
            if r not in self.pubs:
                continue
            mec_zone, poa = u.get('zoneId'), u.get('accessPointId')
            zone = self.zone_map.get(mec_zone, mec_zone)
            with self.lock:
                old, t0 = self.zone[r], self.pending[r]
                xy = self.pose[r]
                if zone == old:
                    continue
                self.zone[r], self.pending[r] = zone, None
            x, y = (round(xy[0], 2), round(xy[1], 2)) if xy else (None, None)
            decision_ms = round((now - t0) * 1000.0, 1) if (old and t0) else None
            out = {'robot': r, 'zone': zone, 'mec_zone': mec_zone, 'poa': poa,
                   'x': x, 'y': y, 'stamp': now, 'decision_ms': decision_ms}
            self.pubs[r].publish(String(data=json.dumps(out)))
            if old is None:
                self.get_logger().info(f'{r}: MEC zone {zone} ({mec_zone}/{poa}) at y={y}')
                continue
            push_mean = self.st_push.total / self.st_push.n if self.st_push.n else None
            poll_mean = self.st_poll.total / self.st_poll.n if self.st_poll.n else None
            self.get_logger().info(
                f'{r}: MEC HANDOVER {old} -> {zone} ({poa}) at y={y}  decision {decision_ms} ms')
            with open(self.csv_path, 'a', newline='') as f:
                csv.writer(f).writerow([f'{now:.3f}', r, old, zone, poa, x, y, decision_ms,
                                        None if push_mean is None else round(push_mean, 1),
                                        None if poll_mean is None else round(poll_mean, 1)])

    def report(self):
        self.get_logger().info(f'GIS push RTT: {self.st_push.text()} | '
                               f'MEC 013 poll RTT: {self.st_poll.text()}')


def main():
    rclpy.init()
    node = MecTwinBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop.set()
        node.report()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()