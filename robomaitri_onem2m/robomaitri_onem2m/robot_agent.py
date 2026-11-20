#!/usr/bin/env python3
"""RoboMaitri robot agent: one per robot.

What it does
  * Takes pick tasks on /<robot>/task  (e.g. {"task_id":"T1","racks":["rack_D","rack_B"]})
  * Plans its own route (nearest-rack-first), drives there with Nav2, "picks" (dwell),
    then delivers everything it carries to the counter.
  * Broadcasts STATUS (pose, route, battery, load) so every robot sees every other robot.
  * Cooperation: if another robot is also going to one of my racks and is NEARER to it,
    I send it a HELP_REQUEST for my item there. It checks feasibility (rack on its route
    or small detour, free capacity, battery) and replies HELP_ACCEPT / HELP_REJECT.
    While waiting I keep working on my other racks. The helper reports PICKED and
    DELIVERED. If it rejects, doesn't answer, or doesn't deliver in time, I do it myself.
  * coordination:=engine (Step 4): instead of deciding pairwise, follow the Coordination
    Engine's fleet-wide RECOMMENDs, after checking each one myself. If the engine does not
    answer within engine_timeout seconds, fall back to the pairwise negotiation above.
  * zones:=true (Step 5): my status/inbox live on my zone's MN-CSE; crossing the zone
    boundary triggers a handover to the other zone's MN-CSE.

SUMMARY distance_m = metres driven from task start to my last drop at the counter;
total_m also includes the drive back to the parking spot.

All decision logic is here; how messages travel is in transport.py.
"""
import math
import os
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import String
import json

from robomaitri_onem2m.route_planner import RoutePlanner
from robomaitri_onem2m.transport import RosTransport, make_transport  # noqa: F401


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RobotAgent(Node):
    def __init__(self):
        super().__init__('robot_agent')
        share = get_package_share_directory('robomaitri_onem2m')
        p = self.declare_parameter
        self.me = p('robot_name', 'robot1').value
        self.peer_names = [s for s in p('peers', ['robot2']).value if s and s != self.me]
        self.pose = (float(p('x0', 0.0).value), float(p('y0', 0.0).value), float(p('yaw0', 0.0).value))
        map_yaml = p('map_yaml', os.path.join(share, 'maps', 'bcr_map.yaml')).value
        stations_file = p('stations_file', os.path.join(share, 'config', 'stations.yaml')).value
        self.deliver_to = p('deliver_to', 'counter').value
        self.capacity = int(p('capacity', 3).value)
        self.pick_time = float(p('pick_time', 3.0).value)
        self.drop_time = float(p('drop_time', 3.0).value)   # seconds at the counter
        self.negotiation_window = float(p('negotiation_window', 2.0).value)
        self.min_saving = float(p('min_saving', 1.0).value)
        self.max_detour = float(p('max_detour', 3.0).value)
        self.battery = float(p('battery', 100.0).value)
        self.drain_per_m = float(p('drain_per_m', 0.5).value)
        self.battery_reserve = float(p('battery_reserve', 20.0).value)
        self.reply_timeout = float(p('help_reply_timeout', 5.0).value)
        self.deliver_timeout = float(p('deliver_timeout', 240.0).value)
        self.speed = float(p('nominal_speed', 0.25).value)
        self.cooperation = bool(p('cooperation', True).value)
        # 'peer'   = robots decide among themselves who helps whom (Steps 1-3)
        # 'engine' = follow the Coordination Engine's fleet-wide RECOMMENDs (Step 4), still
        #            checking each one; robot-to-robot negotiation is the fallback
        self.coordination = p('coordination', 'peer').value
        self.engine_timeout = float(p('engine_timeout', 4.0).value)
        # 'ros' = ROS 2 topics, 'onem2m' = through a oneM2M CSE (ACME)
        self.transport_kind = p('transport', 'ros').value
        self.cse_url = p('cse_url', 'http://127.0.0.1:8080').value
        self.cse_name = p('cse_name', 'cse-in').value
        self.notify_port = int(p('notify_port', 19101).value)
        self.binding = p('binding', 'http').value           # oneM2M protocol binding: http | mqtt
        self.mqtt_url = p('mqtt_url', 'mqtt://127.0.0.1:1883').value
        # Step 5: '' = one CSE; 'true' = package config/zones.yaml (zone MN-CSEs + IN-CSE); or a path
        self.zones = str(p('zones', '', ParameterDescriptor(dynamic_typing=True)).value)

        with open(stations_file) as f:
            self.stations = yaml.safe_load(f)
        if self.deliver_to not in self.stations:
            self.get_logger().error(f"'{self.deliver_to}' not in {stations_file}; using 'home'")
            self.deliver_to = 'home'
        # Parking spot = this robot's spawn pose. After dropping at the counter the robot
        # drives back here so the counter is free for the next robot.
        self.park = f'park_{self.me}'
        self.stations[self.park] = {'x': self.pose[0], 'y': self.pose[1], 'yaw': self.pose[2]}
        self.planner = RoutePlanner(map_yaml)

        # items: {id, rack, owner, status, req_id, helper, deadline, asked}
        #   own:    todo -> (pending_help -> handed_off ->) picked -> delivered
        #   helped: todo -> picked -> delivered   (owner = the robot I help)
        self.items = []
        self.requests = {}          # req_id -> {item_id, peer, reply_by}
        self.peers = {}             # name -> last STATUS dict
        self.state = 'IDLE'         # IDLE | WAITING | MOVING | PICKING | DELIVERING
        self.target = None          # station name currently driven to
        self.busy_until = 0.0
        self.start_after = 0.0
        self.eval_due = False
        self.last_eval = 0.0
        self.nav_retries = 0
        self.task_start = None
        self.dist_travelled = 0.0
        self.dist_at_start = 0.0    # odometer when the current task started
        self.dist_at_drop = None    # odometer at my last drop at the counter (task distance)
        self._last_odom = None
        self._req_counter = 0
        self.engine_deadline = 0.0  # engine mode: wait for a RECOMMEND until then
        self.engine_ok = False      # engine answered for the current task

        self.transport = make_transport(self, self.me, self.on_message, self.transport_kind,
                                        peers=self.peer_names, cse_url=self.cse_url,
                                        cse_name=self.cse_name, notify_port=self.notify_port,
                                        binding=self.binding, mqtt_url=self.mqtt_url, zones=self.zones)
        self.nav = ActionClient(self, NavigateToPose, f'/{self.me}/navigate_to_pose')

        latched = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseWithCovarianceStamped, f'/{self.me}/amcl_pose', self.on_pose, latched)
        self.create_subscription(Odometry, f'/{self.me}/odom', self.on_odom, 10)
        self.create_subscription(String, f'/{self.me}/task', self.on_task, 10)
        self.create_timer(0.5, self.tick)
        self.create_timer(0.5, self.publish_status)
        self.log(f'ready. peers={self.peer_names} capacity={self.capacity} cooperation={self.cooperation} '
                 f'coordination={self.coordination} transport={self.transport_kind}'
                 + (f' binding={self.binding}' if self.transport_kind == 'onem2m' else '')
                 + (f' zones={self.zones}' if self.zones else ''))

    # ------------------------------------------------------------------ helpers
    def log(self, text):
        self.get_logger().info(text)

    def xy(self, station):
        s = self.stations[station]
        return (float(s['x']), float(s['y']))

    def dist(self, a_xy, station):
        return self.planner.path_length(a_xy, self.xy(station))

    def order_racks(self, start_xy, racks):
        """Nearest-rack-first ordering (by path length)."""
        left, out, cur = list(dict.fromkeys(racks)), [], start_xy
        while left:
            nxt = min(left, key=lambda r: self.planner.path_length(cur, self.xy(r)))
            out.append(nxt)
            left.remove(nxt)
            cur = self.xy(nxt)
        return out

    def est_route(self, racks, start_xy=None):
        """Metres to visit racks (best order) and then deliver."""
        start_xy = start_xy or self.pose[:2]
        order = self.order_racks(start_xy, racks)
        return self.planner.route_length(start_xy, [self.xy(r) for r in order] + [self.xy(self.deliver_to)])

    def todo_racks(self):
        return [i['rack'] for i in self.items if i['status'] == 'todo']

    def planned_route(self):
        racks = self.todo_racks()
        if self.target in racks:
            racks = [self.target] + [r for r in racks if r != self.target]
            return [self.target] + self.order_racks(self.xy(self.target), racks[1:])
        return self.order_racks(self.pose[:2], racks)

    def load(self):
        return sum(1 for i in self.items if i['status'] in ('todo', 'picked'))

    def item(self, item_id):
        return next((i for i in self.items if i['id'] == item_id), None)

    # ------------------------------------------------------------------ inputs
    def on_pose(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quat(p.orientation))

    def on_odom(self, msg):
        p = msg.pose.pose.position
        if self._last_odom is not None:
            d = math.hypot(p.x - self._last_odom[0], p.y - self._last_odom[1])
            if d < 1.0:  # ignore jumps
                self.dist_travelled += d
                self.battery = max(0.0, self.battery - d * self.drain_per_m)
        self._last_odom = (p.x, p.y)

    def on_task(self, msg):
        try:
            task = json.loads(msg.data)
        except ValueError:
            task = {'racks': msg.data.split()}
        racks = [r for r in task.get('racks', []) if r in self.stations]
        bad = [r for r in task.get('racks', []) if r not in self.stations]
        if bad:
            self.get_logger().warn(f'unknown stations ignored: {bad}')
        if not racks:
            return
        task_id = task.get('task_id', f'T{int(time.time()) % 100000}')
        for r in racks:
            self.items.append({'id': f'{self.me}-{task_id}-{r}', 'rack': r, 'owner': self.me,
                               'status': 'todo', 'asked': []})
        if self.task_start is None:
            self.task_start = time.time()
            self.dist_at_start = self.dist_travelled
            self.dist_at_drop = None
        self.log(f'NEW TASK {task_id}: pick {racks} -> deliver to {self.deliver_to}')
        self.transport.broadcast({'type': 'TASK_ANNOUNCE', 'task_id': task_id, 'racks': racks,
                                  'deliver_to': self.deliver_to})
        # Give peers a moment to announce their tasks too, then decide.
        self.start_after = time.time() + self.negotiation_window
        self.eval_due = True
        if self.coordination == 'engine':
            self.engine_ok = False
            self.engine_deadline = self.start_after + self.engine_timeout
        if self.state == 'IDLE':
            self.state = 'WAITING'

    # ------------------------------------------------------------------ status
    def publish_status(self):
        carrying = [{'rack': i['rack'], 'owner': i['owner']} for i in self.items if i['status'] == 'picked']
        self.transport.broadcast({
            'type': 'STATUS',
            'pose': {'x': round(self.pose[0], 2), 'y': round(self.pose[1], 2), 'yaw': round(self.pose[2], 2)},
            'state': self.state,
            'target': self.target,
            'route': self.planned_route(),
            'carrying': carrying,
            'load': self.load(),
            'capacity': self.capacity,
            'battery': round(self.battery, 1),
        })

    # ------------------------------------------------------------------ messages
    def on_message(self, msg):
        t, frm = msg.get('type'), msg.get('from')
        if t == 'STATUS':
            old = self.peers.get(frm, {})
            self.peers[frm] = msg
            if old.get('route') != msg.get('route'):
                self.eval_due = True
        elif t == 'TASK_ANNOUNCE':
            self.log(f'<- {frm} announced task {msg.get("task_id")}: {msg.get("racks")}')
            self.eval_due = True
        elif msg.get('to') != self.me:
            return
        elif t == 'HELP_REQUEST':
            if msg.get('reply_by') and time.time() > float(msg['reply_by']):
                self.log(f'<- HELP_REQUEST {msg.get("req_id")} from {frm} arrived after its deadline; ignored')
                return
            self.handle_help_request(msg)
        elif t in ('HELP_ACCEPT', 'HELP_REJECT'):
            self.handle_help_reply(msg)
        elif t == 'RECOMMEND':
            self.handle_recommendation(msg)
        elif t == 'HELP_CANCEL':
            it = next((i for i in self.items if i.get('req_id') == msg['req_id'] and i['owner'] == frm), None)
            if it and it['status'] == 'todo':
                self.items.remove(it)
                self.log(f'<- {frm} cancelled request {msg["req_id"]}')
        elif t == 'PICKED':
            self.log(f'<- {frm}: PICKED my item at {msg["rack"]}')
        elif t == 'DELIVERED':
            it = next((i for i in self.items if i.get('req_id') == msg['req_id']), None)
            if it:
                it['status'] = 'delivered'
            self.log(f'<- {frm}: DELIVERED my item from {msg["rack"]} to {self.deliver_to}')
            self.check_done()

    # Requester side -------------------------------------------------------
    def evaluate_help(self):
        """For each of my racks, ask a nearer peer that is going there anyway."""
        if not self.cooperation:
            return
        my_racks = self.todo_racks()
        for it in [i for i in self.items if i['owner'] == self.me and i['status'] == 'todo']:
            rack = it['rack']
            if rack == self.target:
                continue  # already driving there
            d_me = self.dist(self.pose[:2], rack)
            best = None
            for name, st in self.peers.items():
                if name in it['asked'] or rack not in (st.get('route') or []):
                    continue
                d_peer = self.dist((st['pose']['x'], st['pose']['y']), rack)
                nearer = d_peer < d_me or (abs(d_peer - d_me) < 0.3 and name < self.me)
                if nearer and st.get('load', 0) >= st.get('capacity', self.capacity):
                    it['asked'].append(name)
                    self.log(f'{name} is nearer to {rack} ({d_peer:.1f} m vs {d_me:.1f} m) but full '
                             f'({st.get("load")}/{st.get("capacity")}); not asking')
                    continue
                if nearer and (best is None or d_peer < best[1]):
                    best = (name, d_peer)
            if not best:
                continue
            others = list(my_racks)
            others.remove(rack)
            saving = self.est_route(my_racks) - self.est_route(others)
            if saving < self.min_saving:
                continue
            peer, d_peer = best
            my_racks.remove(rack)
            self.request_help(it, peer, f'me {d_me:.1f} m away, {peer} {d_peer:.1f} m; saves me {saving:.1f} m')

    def request_help(self, it, peer, why):
        self._req_counter += 1
        req_id = f'{self.me}-req{self._req_counter}'
        it.update(status='pending_help', req_id=req_id, helper=peer)
        it['asked'].append(peer)
        self.requests[req_id] = {'item_id': it['id'], 'peer': peer, 'reply_by': time.time() + self.reply_timeout}
        self.log(f'-> HELP_REQUEST to {peer}: pick my item at {it["rack"]} ({why})')
        self.transport.send(peer, {'type': 'HELP_REQUEST', 'req_id': req_id, 'rack': it['rack'],
                                   'item': it['id'], 'deliver_to': self.deliver_to,
                                   'reply_by': round(time.time() + self.reply_timeout, 2)})

    def handle_recommendation(self, msg):
        """Coordination Engine says what the fleet should do; I still decide for myself."""
        if self.coordination != 'engine':
            return
        if msg.get('reply_by') and time.time() > float(msg['reply_by']):
            self.log('<- RECOMMEND arrived after its validity; ignored')
            return
        first = not self.engine_ok
        self.engine_ok = True
        acts = msg.get('actions') or []
        if not acts and first:
            self.log('<- RECOMMEND from coordEngine: no sharing needed for my route')
        for a in acts:
            if a.get('action') != 'ask_help':
                continue
            rack, helper = a.get('rack'), a.get('helper')
            self.log(f'<- RECOMMEND from coordEngine: ask {helper} to pick my {rack} ({a.get("reason", "")})')
            it = next((i for i in self.items if i['owner'] == self.me and i['status'] == 'todo'
                       and i['rack'] == rack), None)
            if not self.cooperation or it is None or rack == self.target or helper in it['asked']:
                self.log(f'   declined: {rack} is no longer open for help on my side')
                continue
            others = list(self.todo_racks())
            others.remove(rack)                 # only MY item; I may still go there for a peer's
            saving = self.est_route(self.todo_racks()) - self.est_route(others)
            if saving < self.min_saving:
                self.log(f'   declined: by my own estimate it saves only {saving:.1f} m')
                continue
            self.request_help(it, helper, f'recommended by coordEngine; my estimate: saves me {saving:.1f} m')

    def handle_help_reply(self, msg):
        req = self.requests.pop(msg['req_id'], None)
        it = self.item(req['item_id']) if req else None
        if not it or it['status'] != 'pending_help':
            return
        if msg['type'] == 'HELP_ACCEPT':
            it['status'] = 'handed_off'
            it['deadline'] = time.time() + self.deliver_timeout
            self.log(f'<- {msg["from"]} ACCEPTED: will pick {it["rack"]} for me (eta {msg.get("eta_s", "?")} s). '
                     f'Continuing with my other racks.')
        else:
            it['status'] = 'todo'
            self.log(f'<- {msg["from"]} REJECTED {it["rack"]} ({msg.get("reason")}). I will pick it myself.')

    # Helper side ----------------------------------------------------------
    def handle_help_request(self, msg):
        frm, rack, req_id = msg['from'], msg['rack'], msg['req_id']
        self.log(f'<- HELP_REQUEST from {frm}: pick its item at {rack}')
        route = self.planned_route()
        reason = None
        on_route = rack in route
        added = 0.0 if on_route else self.est_route(route + [rack]) - self.est_route(route)
        if self.state == 'DELIVERING' and not on_route:
            reason = 'already delivering'
        elif not on_route and added > self.max_detour:
            reason = f'detour {added:.1f} m > {self.max_detour} m'
        elif self.load() + 1 > self.capacity:
            reason = f'full ({self.load()}/{self.capacity})'
        elif self.battery - self.est_route(route + [rack]) * self.drain_per_m < self.battery_reserve:
            reason = f'battery {self.battery:.0f}%'
        else:
            mine = next((r for r in self.requests.values() if r['peer'] == frm and
                         self.item(r['item_id'])['rack'] == rack), None)
            if mine and self.me > frm:
                reason = 'conflict: I asked you for the same rack'
        if reason:
            self.log(f'-> HELP_REJECT to {frm}: {reason}')
            self.transport.send(frm, {'type': 'HELP_REJECT', 'req_id': req_id, 'reason': reason})
            return
        # If I had asked the requester for the same rack, withdraw that request.
        for rid, r in list(self.requests.items()):
            it = self.item(r['item_id'])
            if r['peer'] == frm and it['rack'] == rack:
                self.requests.pop(rid)
                it['status'] = 'todo'
                self.transport.send(frm, {'type': 'HELP_CANCEL', 'req_id': rid})
        self.items.append({'id': msg['item'], 'rack': rack, 'owner': frm, 'status': 'todo',
                           'req_id': req_id, 'asked': []})
        order = self.order_racks(self.pose[:2], route + [rack])
        upto = order[:order.index(rack) + 1]
        eta = self.planner.route_length(self.pose[:2], [self.xy(r) for r in upto]) / self.speed
        self.log(f'-> HELP_ACCEPT to {frm}: {rack} is {"on my route" if on_route else f"+{added:.1f} m detour"}, '
                 f'load {self.load()}/{self.capacity}, battery {self.battery:.0f}%')
        self.transport.send(frm, {'type': 'HELP_ACCEPT', 'req_id': req_id, 'rack': rack, 'eta_s': round(eta)})
        if self.state == 'IDLE':
            self.state = 'WAITING'

    # ------------------------------------------------------------------ execution
    def tick(self):
        now = time.time()
        # timeouts
        for rid, r in list(self.requests.items()):
            if now > r['reply_by']:
                self.requests.pop(rid)
                it = self.item(r['item_id'])
                if it and it['status'] == 'pending_help':
                    it['status'] = 'todo'
                    self.log(f'no reply from {r["peer"]} for {it["rack"]}; doing it myself')
        for it in self.items:
            if it['status'] == 'handed_off' and now > it.get('deadline', math.inf):
                it['status'] = 'todo'
                self.log(f'{it["helper"]} did not deliver {it["rack"]} in time; doing it myself')

        if self.eval_due and now >= self.start_after and now - self.last_eval > 1.0:
            if self.coordination == 'engine' and self.engine_ok:
                self.eval_due = False          # the engine plans for the fleet; I only check its advice
            elif self.coordination == 'engine' and now < self.engine_deadline:
                pass                           # give the engine a moment to answer
            else:
                if self.coordination == 'engine' and self.engine_deadline:
                    self.log('coordEngine did not answer; falling back to robot-to-robot negotiation')
                    self.engine_deadline = 0.0
                self.eval_due = False
                self.last_eval = now
                self.evaluate_help()

        if self.state in ('MOVING', 'DELIVERING', 'RETURNING'):
            return  # waiting for Nav2 result
        if self.state == 'PICKING':
            if now >= self.busy_until:
                self.finish_pick()
            return
        if self.state == 'DROPPING':
            if now >= self.busy_until:
                self.finish_drop()
            return
        if now < self.start_after:
            return
        self.next_step()

    def next_step(self):
        racks = self.todo_racks()
        if racks:
            nxt = self.order_racks(self.pose[:2], racks)[0]
            self.go(nxt, 'MOVING')
        elif any(i['status'] == 'picked' for i in self.items):
            self.go(self.deliver_to, 'DELIVERING')
        elif any(i['status'] in ('pending_help', 'handed_off') for i in self.items):
            if self.state != 'WAITING':
                self.log('my own work is done; waiting for helper to deliver the rest')
            self.state = 'WAITING'
        else:
            if self.state != 'IDLE':
                self.state = 'IDLE'
                self.target = None

    def go(self, station, state):
        if not self.nav.server_is_ready():
            if not getattr(self, '_nav_wait_logged', False):
                self.log(f'waiting for /{self.me}/navigate_to_pose (Nav2 not ready yet) ...')
                self._nav_wait_logged = True
            self.state = 'WAITING'
            return
        self._nav_wait_logged = False
        s = self.stations[station]
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(s['x'])
        goal.pose.pose.position.y = float(s['y'])
        goal.pose.pose.orientation.z = math.sin(float(s['yaw']) / 2.0)
        goal.pose.pose.orientation.w = math.cos(float(s['yaw']) / 2.0)
        self.state, self.target = state, station
        self.log(f'driving to {station} ({self.dist(self.pose[:2], station):.1f} m)')
        self.nav.send_goal_async(goal).add_done_callback(self.on_goal_accepted)

    def on_goal_accepted(self, fut):
        gh = fut.result()
        if not gh.accepted:
            self.log(f'Nav2 rejected goal {self.target}')
            self.nav_failed()
            return
        gh.get_result_async().add_done_callback(self.on_nav_result)

    def on_nav_result(self, fut):
        status = fut.result().status
        if status == 4:  # STATUS_SUCCEEDED
            self.nav_retries = 0
            if self.state == 'RETURNING':
                self.log(f'back at parking spot {self.target}; counter is free')
                self.state, self.target = 'WAITING', None
            elif self.state == 'DELIVERING':
                self.state, self.busy_until = 'DROPPING', time.time() + self.drop_time
                self.log(f'at {self.target}: dropping items')
            else:
                self.state, self.busy_until = 'PICKING', time.time() + self.pick_time
                self.log(f'at {self.target}: picking')
        else:
            self.log(f'navigation to {self.target} failed (status {status})')
            self.nav_failed()

    def nav_failed(self):
        if self.state == 'RETURNING':
            self.log('could not reach parking spot; staying here')
            self.state, self.target = 'WAITING', None
            return
        self.nav_retries += 1
        if self.nav_retries <= 2:
            self.state = 'WAITING'  # tick() will retry
            return
        self.nav_retries = 0
        for it in self.items:
            if it['rack'] == self.target and it['status'] == 'todo':
                it['status'] = 'failed'
        self.log(f'giving up on {self.target}')
        self.state, self.target = 'WAITING', None

    def finish_pick(self):
        rack = self.target
        for it in self.items:
            if it['rack'] == rack and it['status'] == 'todo':
                it['status'] = 'picked'
                if it['owner'] != self.me:
                    self.transport.send(it['owner'], {'type': 'PICKED', 'req_id': it['req_id'], 'rack': rack})
                    self.log(f'-> PICKED sent to {it["owner"]} (its item at {rack})')
        self.log(f'picked at {rack}; carrying {sum(1 for i in self.items if i["status"] == "picked")}')
        self.state, self.target = 'WAITING', None

    def finish_drop(self):
        self.dist_at_drop = self.dist_travelled   # the last drop wins: task distance ends here
        for it in self.items:
            if it['status'] == 'picked':
                it['status'] = 'delivered'
                if it['owner'] != self.me:
                    self.transport.send(it['owner'], {'type': 'DELIVERED', 'req_id': it['req_id'], 'rack': it['rack']})
                    self.log(f'-> DELIVERED sent to {it["owner"]} (its item from {it["rack"]})')
        self.state, self.target = 'WAITING', None
        self.check_done()
        if not self.todo_racks():
            # Leave the counter. (If racks are left, next_step drives to them anyway.)
            self.log(f'dropped; waited {self.drop_time:.0f} s, moving away from {self.deliver_to}')
            self.go(self.park, 'RETURNING')

    def check_done(self):
        open_items = [i for i in self.items if i['status'] not in ('delivered', 'failed')]
        if open_items or self.task_start is None:
            return
        own = [i for i in self.items if i['owner'] == self.me]
        helped_by_peer = [i for i in own if i.get('helper') and i['status'] == 'delivered']
        helped_peer = [i for i in self.items if i['owner'] != self.me]
        # distance_m = driven from task start to my last drop at the counter (the work);
        # total_m also includes driving back to the parking spot.
        work_end = self.dist_at_drop if self.dist_at_drop is not None else self.dist_travelled
        summary = {'type': 'SUMMARY', 'time_s': round(time.time() - self.task_start, 1),
                   'distance_m': round(work_end - self.dist_at_start, 1),
                   'total_m': round(self.dist_travelled - self.dist_at_start, 1), 'own_items': len(own),
                   'delivered_by_peer': len(helped_by_peer), 'items_done_for_peers': len(helped_peer),
                   'battery': round(self.battery, 1)}
        self.log(f'ALL DONE: {summary}')
        self.transport.broadcast(summary)
        self.items, self.task_start = [], None


def main():
    rclpy.init()
    node = RobotAgent()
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