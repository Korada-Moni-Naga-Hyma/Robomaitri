#!/usr/bin/env python3
"""Step 4: fleet services as oneM2M AEs (TR-0077 swarm pattern: observe -> share -> context
-> recommend -> decide).

  ros2 run robomaitri_onem2m context_hub       (AE 'contextHub')
  ros2 run robomaitri_onem2m coord_engine      (AE 'coordEngine')

Context Hub  (observe + share + context)
    Discovers every robot (label role:robot), subscribes to each robot's typed status
    flexContainer and keeps ONE fleet picture in the CSE:
        cse-in/contextHub/fleetContext   <CNT>  newest FLEET_CONTEXT contentInstance
    (who is where, each robot's remaining racks, load, battery, which racks are shared,
    who is heading to the counter). A new context is published whenever routes/states
    change, and at least every 2 s as a heartbeat.

Coordination Engine  (recommend)
    Subscribes to fleetContext. For every rack that several robots still have to visit,
    it picks ONE best picker for the whole fleet (nearest, enough free capacity, battery
    above reserve) and sends each other robot a RECOMMEND {action: ask_help, rack, helper}
    into its inbox. Every robot whose route changed also gets a RECOMMEND (possibly with
    no actions), so robots know the engine is alive.

Robots  (decide)
    A robot in coordination:=engine mode checks every recommendation itself (still my
    item? still worth it for me?) and then runs the normal HELP_REQUEST handshake with
    the recommended helper, who checks feasibility and accepts or rejects. If the engine
    does not answer within a few seconds, robots fall back to robot-to-robot negotiation.

Step 5 (--zones true): both services stay on the IN-CSE ("cloud") and reach the robots in
every zone through it; they follow robots that hand over between zones.
"""
import argparse
import json
import os
import threading
import time

from robomaitri_onem2m.onem2m import (ANY_ROBOT, MONITOR, NET_CREATE_CHILD, NET_UPDATE, OP_ALL,
                                      OP_CREATE, OP_DISCOVERY, OP_RETRIEVE, STATUS_TYPE, TY_ACP, TY_AE,
                                      TY_CNT, TY_SUB, NotificationServer, OneM2MClient,
                                      OneM2MError, flex_to_status, load_zones, to_onem2m_time, who)

HUB = 'contextHub'
ENGINE = 'coordEngine'
CONTEXT_PATH = f'{HUB}/fleetContext'


class ServiceAE:
    """Small base class: one infrastructure AE on the HTTP binding."""

    def __init__(self, name, cse_url, cse_name, port, log=print, zones=None):
        self.name, self.cse, self.log = name, cse_name, log
        self.zones = zones          # Step 5: services live on the IN-CSE and reach every zone
        self.loc = {}               # robot -> zone
        self.client = OneM2MClient(cse_url, cse_name, originator=f'C{name}')
        self.server = NotificationServer(port)
        self.poa = f'http://127.0.0.1:{port}'
        self.ready = False
        self._subscribed = set()
        self._stop = threading.Event()

    def register(self):
        try:
            self.client.create(self.cse, TY_AE, 'm2m:ae', {
                'rn': self.name, 'api': 'Nrobomaitri', 'rr': True, 'srv': ['3'], 'poa': [self.poa],
                'lbl': ['robomaitri', 'role:service', f'service:{self.name}']})
        except OneM2MError as e:
            if str(e.rsc) != '4117' and 'already registered' not in e.body:
                raise
            self.client.update(f'{self.cse}/{self.name}', 'm2m:ae', {'poa': [self.poa]})

    def acp(self, rn, rules):
        me = f'C{self.name}'
        pv = {'acr': [{'acor': [me], 'acop': OP_ALL}] + rules}
        if self.client.create(f'{self.cse}/{self.name}', TY_ACP, 'm2m:acp', {
                'rn': rn, 'pv': pv, 'pvs': {'acr': [{'acor': [me], 'acop': OP_ALL}]}}) is None:
            self.client.update(f'{self.cse}/{self.name}/{rn}', 'm2m:acp', {'pv': pv})
        return f'{self.cse}/{self.name}/{rn}'

    def subscribe(self, target, net):
        rn = f'sub-{self.name}'
        if target in self._subscribed and self.client.exists(f'{target}/{rn}'):
            return True
        if not self.client.exists(target):
            return False
        self.client.create(target, TY_SUB, 'm2m:sub', {'rn': rn, 'nu': [self.poa], 'nct': 1,
                                                       'enc': {'net': [net]}})
        if target not in self._subscribed:
            self.log(f'[{self.name}] subscribed to {target}')
        self._subscribed.add(target)
        return True

    def robots(self):
        if not self.zones:
            return sorted(p.rstrip('/').split('/')[-1]
                          for p in self.client.discover(self.cse, ty=TY_AE, lbl='role:robot'))
        names = set()
        for zone in self.zones['zones']:                    # home AEs on the IN-CSE carry zone:<Z>
            for p in self.client.discover(self.cse, ty=TY_AE, lbl=f'zone:{zone}'):
                n = p.rstrip('/').split('/')[-1]
                if self.loc.get(n) not in (None, zone):
                    self.log(f'[{self.name}] {n} moved to zone {zone}')
                self.loc[n] = zone
                names.add(n)
        return sorted(names)

    def addr(self, robot, sub=''):
        """Path to a robot resource: local name on one CSE, or forwarded by the IN-CSE."""
        if not self.zones:
            return f'{self.cse}/{robot}{sub}'
        z = self.zones['zones'].get(self.loc.get(robot))
        return None if z is None else f'~/{z["csi"]}/{z["cse"]}/{robot}{sub}'

    def setup(self):
        raise NotImplementedError

    def maintain(self):
        """Called every 3 s: (re)build own resources, (re)subscribe."""
        own = f'{self.cse}/{self.name}'
        if not self.ready or not self.client.exists(own):
            if self.ready:
                self.log(f'[{self.name}] my resources are gone (CSE restarted?); rebuilding')
                self._subscribed.clear()
            self.register()
            self.setup()
            if not self.ready:
                self.log(f'[{self.name}] registered at {self.client.base}/{self.cse}')
            self.ready = True

    def step(self, msgs):
        raise NotImplementedError

    def run(self, period=0.1):
        next_maint = 0.0
        while not self._stop.is_set():
            now = time.time()
            if now >= next_maint:
                next_maint = now + 3.0
                try:
                    self.maintain()
                except (OneM2MError, OSError) as e:
                    self.ready = False
                    self.log(f'[{self.name}] CSE not ready ({e}); retrying')
            msgs = []
            while not self.server.queue.empty():
                msgs.append(self.server.queue.get_nowait())
            try:
                if self.ready:
                    self.step(msgs)
            except (OneM2MError, OSError) as e:
                self.log(f'[{self.name}] {e}')
            self._stop.wait(period)

    def close(self):
        self._stop.set()
        self.server.close()


# ------------------------------------------------------------------------- Context Hub
class ContextHub(ServiceAE):
    def __init__(self, cse_url='http://127.0.0.1:8080', cse_name='cse-in', port=19110, log=print,
                 heartbeat=2.0, zones=None):
        super().__init__(HUB, cse_url, cse_name, port, log, zones)
        self.status = {}            # robot -> (STATUS dict, rx time)
        self.heartbeat = heartbeat
        self.seq = 0
        self._last_sig = None
        self._last_pub = 0.0

    def setup(self):
        readers = [ANY_ROBOT, f'/*/{ANY_ROBOT}'] + who(ENGINE) + who(MONITOR)
        acpi = self.acp('acpContext', [
            {'acor': readers, 'acop': OP_RETRIEVE | OP_DISCOVERY},
            {'acor': readers, 'acop': OP_CREATE, 'acod': [{'chty': [TY_SUB]}]}])
        self.client.create(f'{self.cse}/{self.name}', TY_CNT, 'm2m:cnt', {
            'rn': 'fleetContext', 'mni': 10, 'acpi': [acpi], 'lbl': ['robomaitri', 'context']})

    def maintain(self):
        super().maintain()
        for r in self.robots():
            target = self.addr(r, '/status')
            if target is None:
                continue
            new = target not in self._subscribed
            if self.subscribe(target, NET_UPDATE) and new:      # seed with the current value
                try:
                    self.status[r] = (flex_to_status(self.client.retrieve(target)[STATUS_TYPE]), time.time())
                except (OneM2MError, KeyError):
                    pass

    def step(self, msgs):
        now = time.time()
        for _sur, m in msgs:
            if m.get('type') == 'STATUS' and m.get('from'):
                self.status[m['from']] = (m, now)
        if not self.status:
            return
        robots = {}
        racks = {}
        for name, (st, rx) in sorted(self.status.items()):
            route = st.get('route') or []
            robots[name] = {'pose': st.get('pose'), 'state': st.get('state'), 'target': st.get('target'),
                            'route': route, 'load': st.get('load'), 'capacity': st.get('capacity'),
                            'battery': st.get('battery'), 'age_s': round(now - rx, 1)}
            for r in route:
                racks.setdefault(r, []).append(name)
        sig = json.dumps({n: [r['state'], r['target'], r['route'], r['load']] for n, r in robots.items()},
                         sort_keys=True)
        if sig == self._last_sig and now - self._last_pub < self.heartbeat:
            return
        self._last_sig, self._last_pub = sig, now
        self.seq += 1
        ctx = {'type': 'FLEET_CONTEXT', 'from': HUB, 'ts': round(now, 3), 'seq': self.seq,
               'robots': robots, 'racks': racks,
               'shared_racks': sorted(r for r, v in racks.items() if len(v) > 1),
               'counter_queue': [n for n, r in robots.items()
                                 if r['state'] in ('DELIVERING', 'DROPPING')]}
        self.client.add_cin(f'{self.cse}/{CONTEXT_PATH}', json.dumps(ctx))


# ----------------------------------------------------------------- Coordination Engine
class CoordinationEngine(ServiceAE):
    def __init__(self, map_yaml, stations_file, cse_url='http://127.0.0.1:8080', cse_name='cse-in',
                 port=19111, log=print, deliver_to='counter', min_saving=1.0, battery_reserve=25.0,
                 valid_s=5.0, settle_s=1.0, zones=None):
        import yaml
        from robomaitri_onem2m.route_planner import RoutePlanner
        super().__init__(ENGINE, cse_url, cse_name, port, log, zones)
        with open(stations_file) as f:
            self.stations = yaml.safe_load(f)
        self.planner = RoutePlanner(map_yaml)
        self.deliver_to = deliver_to
        self.min_saving = min_saving
        self.battery_reserve = battery_reserve
        self.valid_s = valid_s
        self.settle_s = settle_s
        self.pending_s = 8.0        # a recommendation counts against the helper's room this long
        self._ctx = None
        self._route_sig = {}        # robot -> last route seen
        self._changed = set()       # robots whose route changed since the last plan
        self._last_change = 0.0
        self._recommended = set()   # (requester, rack) already recommended
        self._pending = []          # (helper, rack, requester, time) not yet visible in loads
        self._designated = {}       # rack -> robot chosen to pick it for others
        self.n_sent = 0

    def setup(self):
        pass

    def maintain(self):
        super().maintain()
        self.subscribe(f'{self.cse}/{CONTEXT_PATH}', NET_CREATE_CHILD)

    # -- geometry helpers
    def xy(self, station):
        s = self.stations[station]
        return (float(s['x']), float(s['y']))

    def route_len(self, start, racks):
        left, cur, total = list(racks), start, 0.0
        while left:                                       # nearest-rack-first, like the robots
            nxt = min(left, key=lambda r: self.planner.path_length(cur, self.xy(r)))
            total += self.planner.path_length(cur, self.xy(nxt))
            cur = self.xy(nxt)
            left.remove(nxt)
        return total + self.planner.path_length(cur, self.xy(self.deliver_to))

    def plan(self, robots, now):
        """Fleet-wide plan. For every rack still on several robots' routes, each robot that
        would save distance by handing its item over is matched with a robot that goes
        there anyway and has room. Biggest savings are served first; promises made in
        earlier rounds (pending, designated picker per rack) are respected."""
        self._pending = [p for p in self._pending if now - p[3] < self.pending_s]
        for rack, h in list(self._designated.items()):        # picker done with that rack
            if rack not in (robots.get(h, {}).get('route') or []):
                del self._designated[rack]
        extra = {}
        for h, _rack, _x, _t in self._pending:
            extra[h] = extra.get(h, 0) + 1

        def free(n):
            r = robots[n]
            return (r.get('capacity') or 0) - (r.get('load') or 0) - extra.get(n, 0)

        def can_help(n):
            return free(n) > 0 and (robots[n].get('battery') or 0) >= self.battery_reserve

        visitors = {}
        for name, r in robots.items():
            for rack in r.get('route') or []:
                if rack in self.stations:
                    visitors.setdefault(rack, []).append(name)
        pos = {n: (r['pose']['x'], r['pose']['y']) for n, r in robots.items() if r.get('pose')}
        candidates = []                                        # (saving, requester, rack)
        for rack, vs in visitors.items():
            if len(vs) < 2:
                continue
            for x in vs:
                if (x, rack) in self._recommended or robots[x].get('target') == rack \
                        or self._designated.get(rack) == x or x not in pos:
                    continue
                route = robots[x]['route']
                saving = self.route_len(pos[x], route) - self.route_len(pos[x], [q for q in route if q != rack])
                if saving >= self.min_saving:
                    candidates.append((saving, x, rack))
        actions, handing = {}, set()
        for saving, x, rack in sorted(candidates, reverse=True):
            if self._designated.get(rack) == x:               # x was just chosen to pick this rack
                continue
            dist = {n: self.planner.path_length(pos[n], self.xy(rack)) for n in visitors[rack] if n in pos}
            helpers = [h for h in visitors[rack] if h != x and h in pos and (h, rack) not in handing
                       and can_help(h)]
            if not helpers:
                continue
            designated = self._designated.get(rack)
            helper = min(helpers, key=lambda h: (h != designated, dist[h], h))
            slots = free(helper)
            extra[helper] = extra.get(helper, 0) + 1
            handing.add((x, rack))
            self._designated[rack] = helper
            self._pending.append((helper, rack, x, now))
            actions.setdefault(x, []).append({
                'action': 'ask_help', 'rack': rack, 'helper': helper, 'saving_m': round(saving, 1),
                'reason': f'{helper} goes to {rack} anyway ({dist[helper]:.1f} m away, {slots} free slot(s)); '
                          f'saves you {saving:.1f} m'})
        return actions

    def send(self, robot, msg, now):
        path = self.addr(robot, '/inbox')
        for attempt in (1, 2):
            if path is not None:
                try:
                    self.client.add_cin(path, json.dumps(msg), et=to_onem2m_time(now + self.valid_s))
                    return
                except OneM2MError as e:
                    if attempt == 2 or e.status not in (403, 404):
                        raise
            self.robots()                                  # robot may have changed zone: look again
            path = self.addr(robot, '/inbox')

    def step(self, msgs):
        now = time.time()
        for _sur, m in msgs:
            if m.get('type') == 'FLEET_CONTEXT' and (self._ctx is None or m.get('seq', 0) > self._ctx.get('seq', 0)):
                self._ctx = m
                for name, r in m.get('robots', {}).items():
                    sig = tuple(r.get('route') or [])          # react to route changes only
                    if self._route_sig.get(name) != sig:
                        self._route_sig[name] = sig
                        if r.get('route'):
                            self._changed.add(name)
                        self._last_change = now
        # wait until the fleet picture has settled (robots that got tasks together report together)
        if not self._changed or now - self._last_change < self.settle_s:
            return
        robots = self._ctx.get('robots', {})
        actions = self.plan(robots, now)
        for name in sorted(self._changed | set(actions)):
            acts = actions.get(name, [])
            for a in acts:
                self._recommended.add((name, a['rack']))
                self.log(f'[{ENGINE}] -> {name}: ask {a["helper"]} to pick {a["rack"]} ({a["reason"]})')
            msg = {'type': 'RECOMMEND', 'from': ENGINE, 'to': name, 'ts': round(now, 3),
                   'context_seq': self._ctx.get('seq'), 'actions': acts,
                   'reply_by': round(now + self.valid_s, 2)}
            self.send(name, msg, now)
            self.n_sent += 1
        self._changed.clear()


# ------------------------------------------------------------------------- entry points
def _args(default_port):
    ap = argparse.ArgumentParser()
    ap.add_argument('--cse-url', default='http://127.0.0.1:8080')
    ap.add_argument('--cse-name', default='cse-in')
    ap.add_argument('--port', type=int, default=default_port, help='notification port')
    ap.add_argument('--zones', default='', help="Step 5: 'true' = package config/zones.yaml, or a path")
    return ap


def hub_main():
    a = _args(19110).parse_args()
    hub = ContextHub(a.cse_url, a.cse_name, a.port, zones=load_zones(a.zones))
    print(f'[{HUB}] observing robots, publishing {a.cse_name}/{CONTEXT_PATH}')
    try:
        hub.run()
    except KeyboardInterrupt:
        hub.close()


def engine_main():
    ap = _args(19111)
    ap.add_argument('--map', default=None, help='map yaml (default: package maps/bcr_map.yaml)')
    ap.add_argument('--stations', default=None, help='stations yaml (default: package config)')
    ap.add_argument('--min-saving', type=float, default=1.0)
    a = ap.parse_args()
    if not (a.map and a.stations):
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory('robomaitri_onem2m')
        a.map = a.map or os.path.join(share, 'maps', 'bcr_map.yaml')
        a.stations = a.stations or os.path.join(share, 'config', 'stations.yaml')
    eng = CoordinationEngine(a.map, a.stations, a.cse_url, a.cse_name, a.port, min_saving=a.min_saving,
                             zones=load_zones(a.zones))
    print(f'[{ENGINE}] waiting for {a.cse_name}/{CONTEXT_PATH}')
    try:
        eng.run()
    except KeyboardInterrupt:
        eng.close()         