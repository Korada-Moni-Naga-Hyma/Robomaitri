"""Minimal oneM2M client (HTTP + MQTT bindings) for the RoboMaitri fleet.

No ROS in here, so it can be tested on its own:
    python3 -m robomaitri_onem2m.onem2m          (self-test, robots on HTTP)
    python3 -m robomaitri_onem2m.onem2m mqtt     (self-test, robots on MQTT)

Resource tree (all under the CSEBase, e.g. /cse-in):

    robot1                 <AE>   originator "Crobot1", labels role:robot, robot:robot1
    ├── acpAe              <ACP>  any robot + monitor may RETRIEVE/DISCOVER the AE (find each other)
    ├── acpStatus          <ACP>  robots + monitor may read status and subscribe to it, nothing else
    ├── acpInbox           <ACP>  robots may only CREATE messages (contentInstances) in it;
    │                             only the monitor may read/subscribe; strangers get nothing
    ├── status             <flexContainer rbm:robSt>  typed live status (state, pose, route, load,
    │   └── sub-robot2     battery ...), validated by the CSE; peers subscribe to updates
    └── inbox              <CNT>  directed messages to robot1 (HELP_REQUEST carries an expiration
        └── sub-robot1     time, so the CSE deletes unanswered requests)
    contextHub, coordEngine <AE>  Step 4 fleet services (services.py): the hub may read and
                                  subscribe to status, the engine may post RECOMMENDs to inboxes
    fleetMonitor           <AE>   supervisor
    ├── acpFleet           <ACP>  robots may send through the group, only the monitor may change it
    └── robots             <GRP>  members = every robot's inbox, kept up to date via discovery;
                                  POST .../robots/fopt fans one message out to the whole fleet

Step 5 (zones): the same robot resources live on the robot's ZONE CSE (MN-CSE), the robot
keeps a small "home" AE on the IN-CSE labelled zone:<Z>, and the services sit on the IN-CSE.
See FleetMember below.
"""
import datetime
import json
import queue
import threading
import time
import urllib.error
import urllib.request
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

TY_ACP, TY_AE, TY_CNT, TY_CIN, TY_GRP, TY_SUB, TY_FCNT = 1, 2, 3, 4, 9, 23, 28
# Access control operations (bit flags)
OP_CREATE, OP_RETRIEVE, OP_UPDATE, OP_DELETE, OP_NOTIFY, OP_DISCOVERY = 1, 2, 4, 8, 16, 32
OP_ALL = 63
# Notification event types
NET_UPDATE, NET_CREATE_CHILD = 1, 3

STATUS_TYPE = 'rbm:robSt'                              # custom flexContainer (config/robomaitri.fcp)
STATUS_CND = 'org.robomaitri.warehouse.robotStatus'
ANY_ROBOT = 'Crobot*'                                  # wildcard originator in ACPs
MONITOR = 'fleetMonitor'
GROUP_PATH = f'{MONITOR}/robots'


class OneM2MError(Exception):
    def __init__(self, status, rsc, body):
        super().__init__(f'HTTP {status} rsc={rsc}: {body[:200]}')
        self.status, self.rsc, self.body = status, rsc, body


def to_onem2m_time(epoch):
    return datetime.datetime.fromtimestamp(epoch, datetime.timezone.utc).strftime('%Y%m%dT%H%M%S')


class OneM2MClient:
    """Tiny synchronous oneM2M HTTP client acting as one originator (AE)."""

    def __init__(self, cse_url='http://127.0.0.1:8080', cse_name='cse-in', originator='CAdmin',
                 rvi='3', timeout=5.0):
        self.base = cse_url.rstrip('/')
        self.cse = cse_name
        self.origin = originator
        self.rvi = rvi
        self.timeout = timeout

    def _req(self, method, path, body=None, ty=None):
        url = f'{self.base}/{path.lstrip("/")}'
        headers = {'X-M2M-Origin': self.origin, 'X-M2M-RI': uuid.uuid4().hex[:12],
                   'X-M2M-RVI': self.rvi, 'Accept': 'application/json'}
        data = None
        if body is not None:
            data = json.dumps(body).encode()
            headers['Content-Type'] = 'application/json' + (f';ty={ty}' if ty else '')
        req = urllib.request.Request(url, data=data, headers=headers, method=method)
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                txt = r.read().decode() or '{}'
                return json.loads(txt)
        except urllib.error.HTTPError as e:
            txt = e.read().decode(errors='replace')
            raise OneM2MError(e.code, e.headers.get('X-M2M-RSC'), txt) from None

    # --- CRUD helpers -------------------------------------------------------------
    def create(self, parent, ty, key, attrs, ok_if_exists=True):
        try:
            return self._req('POST', parent, {key: attrs}, ty)
        except OneM2MError as e:
            if ok_if_exists and e.status == 409:
                return None
            raise

    def retrieve(self, path):
        return self._req('GET', path)

    def update(self, path, key, attrs):
        return self._req('PUT', path, {key: attrs})

    def delete(self, path):
        return self._req('DELETE', path)

    def exists(self, path):
        try:
            self.retrieve(path)
            return True
        except OneM2MError as e:
            if e.status in (404, 403):
                return False
            raise

    def add_cin(self, container_path, content, et=None):
        cin = {'con': content, 'cnf': 'application/json:0'}
        if et:
            cin['et'] = et
        return self._req('POST', container_path, {'m2m:cin': cin}, TY_CIN)

    def discover(self, parent, **filters):
        """Discovery (fu=1): returns the list of matching resource paths."""
        q = '&'.join(f'{k}={v}' for k, v in filters.items())
        return self.retrieve(f'{parent}?fu=1&{q}').get('m2m:uril', [])


class MqttOneM2MClient(OneM2MClient):
    """Same API as OneM2MClient, but every request travels over the oneM2M MQTT binding
    (TS-0010) through a broker:

        request   -> publish  /oneM2M/req/<originator>/<cse-id>/json    (request primitive)
        response  <- subscribe /oneM2M/resp/<originator>/<cse-id>/json
        notify    <- subscribe /oneM2M/req/<cse-id>/<originator>/json    (CSE -> this AE)
                  -> publish  /oneM2M/resp/<cse-id>/<originator>/json   (our answer)
    """
    OPS = {'POST': 1, 'GET': 2, 'PUT': 3, 'DELETE': 4}
    HTTP_LIKE = {4000: 400, 4004: 404, 4103: 403, 4105: 409, 4117: 403, 5000: 500}

    QOS = 0   # every oneM2M request already gets a oneM2M response; QoS 1 only adds latency/state

    def __init__(self, broker_url='mqtt://127.0.0.1:1883', cse_name='cse-in', cse_id='id-in',
                 originator='CAdmin', rvi='3', timeout=5.0, on_notify=None, log=print):
        import urllib.parse
        import paho.mqtt.client as mqtt
        super().__init__(broker_url, cse_name, originator, rvi, timeout)
        u = urllib.parse.urlparse(broker_url)
        self.host, self.port = u.hostname or '127.0.0.1', u.port or 1883
        self.cse_id = cse_id.strip('/')
        self.on_notify = on_notify
        self.log = log
        self._pending = {}                      # rqi -> [Event, response]
        self._timeouts = 0                      # consecutive requests without a response
        self._work = queue.Queue()              # notifications, handled outside paho's thread
        self._connected = threading.Event()
        self.t_req = f'/oneM2M/req/{originator}/{self.cse_id}/json'
        self.t_resp = f'/oneM2M/resp/{originator}/{self.cse_id}/json'
        self.t_notify = f'/oneM2M/req/{self.cse_id}/{originator}/json'
        self.t_notify_resp = f'/oneM2M/resp/{self.cse_id}/{originator}/json'
        cid = f'{originator}-{uuid.uuid4().hex[:6]}'
        try:                                    # paho-mqtt 2.x
            self.mq = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=cid)
        except AttributeError:                  # paho-mqtt 1.x (Ubuntu 22.04 apt package)
            self.mq = mqtt.Client(client_id=cid)
        if hasattr(self.mq, 'suppress_exceptions'):
            self.mq.suppress_exceptions = True  # a bad message must never kill paho's thread
        self.mq.on_connect = self._on_connect
        self.mq.on_disconnect = self._on_disconnect
        self.mq.on_message = self._on_message
        self.mq.reconnect_delay_set(1, 5)
        threading.Thread(target=self._worker, daemon=True).start()
        self.mq.connect_async(self.host, self.port, keepalive=30)
        self.mq.loop_start()

    def _on_connect(self, client, *args):
        client.subscribe([(self.t_resp, self.QOS), (self.t_notify, self.QOS)])
        self._connected.set()

    def _on_disconnect(self, *args):
        self._connected.clear()

    def _on_message(self, client, userdata, m):
        # runs in paho's network thread: only hand things over, never block or publish here
        try:
            prim = json.loads(m.payload.decode())
            if m.topic == self.t_resp:
                slot = self._pending.get(prim.get('rqi'))
                if slot:
                    slot[1] = prim
                    slot[0].set()
            elif m.topic == self.t_notify:      # notification request from the CSE
                self._work.put(prim)
        except Exception as e:                  # noqa: BLE001
            self.log(f'[oneM2M] bad MQTT message on {m.topic}: {e}')

    def _worker(self):
        while True:
            prim = self._work.get()
            try:
                self.mq.publish(self.t_notify_resp, json.dumps({
                    'rsc': 2000, 'rqi': prim.get('rqi'), 'rvi': self.rvi,
                    'to': prim.get('fr'), 'fr': self.origin}), qos=self.QOS)
                sgn = (prim.get('pc') or {}).get('m2m:sgn')
                if sgn and self.on_notify:
                    self.on_notify(sgn)
            except Exception as e:              # noqa: BLE001
                self.log(f'[oneM2M] notification handling failed: {e}')

    def _req(self, method, path, body=None, ty=None):
        import urllib.parse
        if not self._connected.wait(self.timeout):
            raise OSError(f'MQTT broker {self.host}:{self.port} not reachable')
        target, _, query = path.lstrip('/').partition('?')
        q = urllib.parse.parse_qs(query)
        rqi = uuid.uuid4().hex[:12]
        prim = {'op': self.OPS[method], 'to': target, 'fr': self.origin, 'rqi': rqi, 'rvi': self.rvi}
        if ty:
            prim['ty'] = ty
        if body is not None:
            prim['pc'] = body
        if 'rcn' in q:
            prim['rcn'] = int(q['rcn'][0])
        if q.get('fu') == ['1']:
            fc = {'fu': 1}
            if 'ty' in q:
                fc['ty'] = [int(v) for v in q['ty']]
            if 'lbl' in q:
                fc['lbl'] = q['lbl']
            prim['fc'] = fc
        slot = [threading.Event(), None]
        self._pending[rqi] = slot
        try:
            self.mq.publish(self.t_req, json.dumps(prim), qos=self.QOS)
            if not slot[0].wait(self.timeout):
                self._timeouts += 1
                if self._timeouts >= 2:         # watchdog: link looks stuck, force a fresh connection
                    self.log(f'[oneM2M] {self.origin}: no MQTT responses from the CSE; reconnecting')
                    self._timeouts = 0
                    try:
                        self.mq.reconnect()
                    except Exception as e:      # noqa: BLE001
                        self.log(f'[oneM2M] reconnect failed: {e}')
                raise OSError(f'no MQTT response from CSE within {self.timeout} s ({method} {target})')
            self._timeouts = 0
        finally:
            self._pending.pop(rqi, None)
        rsp = slot[1]
        rsc = int(rsp.get('rsc', 5000))
        if rsc >= 4000:
            status = self.HTTP_LIKE.get(rsc, 400 if rsc < 5000 else 500)
            raise OneM2MError(status, str(rsc), json.dumps(rsp.get('pc', {})))
        return rsp.get('pc') or {}

    def close(self):
        self.mq.loop_stop()
        self.mq.disconnect()


# --- STATUS <-> flexContainer mapping -------------------------------------------------
def status_to_flex(msg):
    p = msg.get('pose', {})
    return {
        'rst': msg.get('state'), 'px': float(p.get('x', 0.0)), 'py': float(p.get('y', 0.0)),
        'yaw': float(p.get('yaw', 0.0)), 'tgt': msg.get('target'),   # None -> attribute removed
        'rte': list(msg.get('route') or []),
        'crr': [f'{c["rack"]}@{c["owner"]}' for c in msg.get('carrying') or []],
        'ld': int(msg.get('load', 0)), 'cap': int(msg.get('capacity', 0)),
        'bat': float(msg.get('battery', 0.0)), 'ts': float(msg.get('ts', time.time())),
    }


def flex_to_status(f):
    name = next((lb.split(':', 1)[1] for lb in f.get('lbl', []) if lb.startswith('robot:')), None)
    carrying = []
    for c in f.get('crr') or []:
        rack, _, owner = c.partition('@')
        carrying.append({'rack': rack, 'owner': owner})
    return {'type': 'STATUS', 'from': name, 'ts': f.get('ts', time.time()),
            'pose': {'x': f.get('px', 0.0), 'y': f.get('py', 0.0), 'yaw': f.get('yaw', 0.0)},
            'state': f.get('rst'), 'target': f.get('tgt'), 'route': f.get('rte') or [],
            'carrying': carrying, 'load': f.get('ld', 0), 'capacity': f.get('cap', 0),
            'battery': f.get('bat', 0.0)}


def sgn_to_msg(sgn):
    """Turn a oneM2M notification (m2m:sgn) into our message dict, or None."""
    if sgn.get('vrq'):                       # verification request when a SUB is created
        return None
    rep = (sgn.get('nev') or {}).get('rep') or {}
    if 'm2m:cin' in rep:                     # a message in an inbox
        con = rep['m2m:cin'].get('con')
        try:
            msg = json.loads(con) if isinstance(con, str) else con
        except ValueError:
            return None
        return msg if isinstance(msg, dict) else None
    if STATUS_TYPE in rep:                   # a robot's status was updated
        return flex_to_status(rep[STATUS_TYPE])
    return None


class NotificationServer:
    """HTTP server that receives oneM2M notifications and queues (subscription, message dict)."""

    def __init__(self, port, host='0.0.0.0'):
        self.queue = queue.Queue()
        outer = self

        class Handler(BaseHTTPRequestHandler):
            def do_POST(self):
                n = int(self.headers.get('Content-Length', 0))
                raw = self.rfile.read(n).decode(errors='replace') if n else ''
                try:
                    sgn = json.loads(raw).get('m2m:sgn', {})
                except ValueError:
                    sgn = {}
                msg = sgn_to_msg(sgn)
                if msg is not None:
                    outer.queue.put((sgn.get('sur', ''), msg))
                self.send_response(200)
                self.send_header('X-M2M-RSC', '2000')
                self.send_header('X-M2M-RI', self.headers.get('X-M2M-RI', ''))
                self.send_header('Content-Length', '0')
                self.end_headers()

            def log_message(self, *a):
                pass

        try:
            self.httpd = ThreadingHTTPServer((host, port), Handler)
        except OSError as e:
            if e.errno == 98:
                raise SystemExit(
                    f'[oneM2M] notification port {port} is already in use by another program.\n'
                    f'  See who has it:  ss -ltnp | grep :{port}\n'
                    f'  Or pick another: -p notify_port:=<port> (fleet_monitor) / '
                    f'--port <port> (context_hub, coord_engine)') from None
            raise
        self.thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self.thread.start()

    def close(self):
        self.httpd.shutdown()


def who(name):
    """ACP originator patterns for an AE: plain (direct request) and SP-relative (request
    forwarded by another CSE, e.g. '/id-in/Crobot1' in the zone set-up of Step 5)."""
    return [f'C{name}', f'/*/C{name}']


ANY_ROBOTS = [ANY_ROBOT, f'/*/{ANY_ROBOT}']


def load_zones(value):
    """'' -> None (single CSE, Steps 1-4); 'true' -> the package's config/zones.yaml;
    anything else -> that zones.yaml file (Step 5)."""
    if not value or str(value).lower() in ('false', '0', 'no', 'none'):
        return None
    path = str(value)
    if path.lower() in ('true', '1', 'yes', 'default'):
        import os
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('robomaitri_onem2m'), 'config', 'zones.yaml')
    import yaml
    with open(path) as f:
        return yaml.safe_load(f)


class FleetMember:
    """One robot (role='robot') or the supervisor (role='monitor') as a oneM2M AE.

    Single CSE (Steps 1-4, zones=None): everything lives on one CSE.
    robot:   registers, builds ACPs/status/inbox, discovers the other robots by label and
             subscribes to their status, sends directed messages to their inboxes and
             broadcasts through the monitor's group (or directly if the monitor is not running).
    monitor: registers, discovers all robots, subscribes to every status and inbox, and owns
             the 'robots' group whose members are all robot inboxes.

    Zones (Step 5, zones=dict from zones.yaml): one IN-CSE ('cloud') + one MN-CSE per zone
    ('edge'). A robot has
        - a HOME registration on the IN-CSE: AE labelled zone:<current zone>, used by everyone
          to find robots (like a home location register);
        - a SERVING registration on its zone's MN-CSE: AE + status + inbox (announced to the
          IN-CSE). Traffic inside a zone stays on the edge CSE; cross-zone requests are sent to
          the IN-CSE, which forwards them to the right MN-CSE.
    When the robot crosses a zone boundary it hands over make-before-break: build everything
    on the new MN-CSE, update the zone label at home, tell the peers, keep the old
    registration for `handover_grace` seconds (status is written to both), then delete it.
    """

    def __init__(self, name, peers, cse_url, cse_name, notify_port, notify_host='127.0.0.1',
                 role='robot', log=print, binding='http', mqtt_url='mqtt://127.0.0.1:1883',
                 cse_id='id-in', zones=None, start_xy=(0.0, 0.0), **_ignored):
        self.name = name
        self.role = role
        self.peers = set(p for p in peers if p != name)   # initial hint; discovery adds more
        self.log = log
        self.queue = queue.Queue()
        self.zones = zones
        self.loc = {}                       # zone mode: robot -> zone it is in
        if zones and binding != 'http':
            log('[oneM2M] zones (Step 5) use the HTTP binding; ignoring binding:=mqtt')
            binding = 'http'
        self.binding = binding
        if binding == 'mqtt':
            # requests, responses and notifications all go through the MQTT broker
            client = MqttOneM2MClient(mqtt_url, cse_name, cse_id, originator=f'C{name}',
                                      on_notify=self._on_sgn, log=log)
            self.server = None
            self.poa = mqtt_url
            self.nu = [f'C{name}']          # CSE looks up my poa (mqtt://...) from my AE
        else:
            self.server = NotificationServer(notify_port)
            self.server.queue = self.queue
            self.poa = f'http://{notify_host}:{notify_port}'
            self.nu = [self.poa]
        if zones:
            inz = zones['in']
            self.home = OneM2MClient(inz['url'], inz['cse'], originator=f'C{name}')
            self.home_cse = inz['cse']
            if role == 'robot':
                zone = self.zone_for(start_xy[1])
                z = zones['zones'][zone]
                self._serving = (OneM2MClient(z['url'], z['cse'], originator=f'C{name}'), z['cse'], zone)
                self.loc[name] = zone
            else:
                self._serving = (self.home, self.home_cse, None)
        else:
            if binding != 'mqtt':
                client = OneM2MClient(cse_url, cse_name, originator=f'C{name}')
            self.home, self.home_cse = client, cse_name
            self._serving = (client, cse_name, None)
        self.grace = float((zones or {}).get('handover_grace', 5.0))
        self._old = None                    # (client, cse, zone, delete_at) during a handover
        self._target_zone = None
        self.handovers = []                 # (from, to, ms) for the report
        self.ready = False
        self.group_ok = False
        self._group_members = None
        self._stop = threading.Event()
        self._wake = threading.Event()
        self._subscribed = set()
        threading.Thread(target=self._maintain, daemon=True).start()

    # --- addressing ------------------------------------------------------------------------
    @property
    def client(self):
        return self._serving[0]

    @property
    def cse(self):
        return self._serving[1]

    @property
    def zone(self):
        return self._serving[2]

    def zone_for(self, y, current=None):
        zs, h = self.zones['zones'], float(self.zones.get('hysteresis', 0.4))
        if current:                          # stay unless clearly outside (hysteresis)
            c = zs[current]
            if c['y_min'] - h <= y < c['y_max'] + h:
                return current
        for name, c in zs.items():
            if c['y_min'] <= y < c['y_max']:
                return name
        return current or next(iter(zs))

    def addr(self, robot, sub=''):
        """(client, path) to reach <robot><sub>, e.g. (..., 'cse-mn-b/robot2/inbox')."""
        if not self.zones:
            return self.client, f'{self.cse}/{robot}{sub}'
        zone = self.loc.get(robot)
        if zone is None:
            return None, None
        z = self.zones['zones'][zone]
        if self.role == 'robot' and zone == self.zone:
            return self.client, f'{z["cse"]}/{robot}{sub}'             # same zone: stay on the edge
        return self.home, f'~/{z["csi"]}/{z["cse"]}/{robot}{sub}'     # other zone: via the IN-CSE

    def set_position(self, x, y):
        """Robots call this with every status; triggers a handover when the zone changes."""
        if not self.zones or self.role != 'robot' or self._target_zone:
            return
        zone = self.zone_for(y, self.zone)
        if zone != self.zone:
            self._target_zone = zone
            self._wake.set()

    # --- setup / self-healing ---------------------------------------------------------
    def _register(self, c=None, cse=None, labels=None, announce=False):
        c, cse, me = c or self.client, cse or self.cse, self.name
        labels = labels or ['robomaitri', f'role:{self.role}', f'{self.role}:{me}']
        attrs = {'rn': me, 'api': 'Nrobomaitri', 'rr': True, 'srv': ['3'], 'poa': [self.poa], 'lbl': labels}
        if announce:
            attrs.update({'at': [f'/{self.zones["in"]["csi"]}'], 'aa': ['lbl']})
        try:
            c.create(cse, TY_AE, 'm2m:ae', attrs)
        except OneM2MError as e:
            # Restart: this originator is already registered (rsc 4117). Reuse the AE.
            if str(e.rsc) != '4117' and 'already registered' not in e.body:
                raise
            c.update(f'{cse}/{me}', 'm2m:ae', {'poa': [self.poa], 'lbl': labels})

    def _acp(self, rn, rules, c=None, cse=None):
        c, cse = c or self.client, cse or self.cse
        me = who(self.name)[:1]
        pv = {'acr': [{'acor': me, 'acop': OP_ALL}] + rules}
        created = c.create(f'{cse}/{self.name}', TY_ACP, 'm2m:acp', {
            'rn': rn, 'pv': pv, 'pvs': {'acr': [{'acor': me, 'acop': OP_ALL}]}})
        path = f'{cse}/{self.name}/{rn}'
        if created is None:
            c.update(path, 'm2m:acp', {'pv': pv})   # existed from an earlier run: refresh rules
        return path

    def _readers(self):
        return ANY_ROBOTS + who(MONITOR) + who('contextHub') + who('coordEngine')

    def _ensure_robot(self, c=None, cse=None):
        c, cse = c or self.client, cse or self.cse
        me, base = self.name, f'{cse}/{self.name}'
        mon, hub, engine = who(MONITOR), who('contextHub'), who('coordEngine')
        acp_ae = self._acp('acpAe', [
            {'acor': self._readers(), 'acop': OP_RETRIEVE | OP_DISCOVERY}], c, cse)
        acp_status = self._acp('acpStatus', [
            {'acor': ANY_ROBOTS + mon + hub, 'acop': OP_RETRIEVE | OP_DISCOVERY},
            {'acor': ANY_ROBOTS + mon + hub, 'acop': OP_CREATE, 'acod': [{'chty': [TY_SUB]}]}], c, cse)
        acp_inbox = self._acp('acpInbox', [
            {'acor': ANY_ROBOTS + engine, 'acop': OP_CREATE, 'acod': [{'chty': [TY_CIN]}]},
            {'acor': mon, 'acop': OP_RETRIEVE | OP_DISCOVERY},
            {'acor': mon, 'acop': OP_CREATE, 'acod': [{'chty': [TY_SUB]}]}], c, cse)
        c.update(base, 'm2m:ae', {'acpi': [acp_ae]})
        if c.create(base, TY_FCNT, STATUS_TYPE, {
                'rn': 'status', 'cnd': STATUS_CND, 'acpi': [acp_status],
                'lbl': ['robomaitri', 'status', f'robot:{me}'], 'rst': 'IDLE'}) is None:
            c.update(f'{base}/status', STATUS_TYPE, {'acpi': [acp_status]})   # left over: current rules
        if c.create(base, TY_CNT, 'm2m:cnt', {'rn': 'inbox', 'mni': 20, 'acpi': [acp_inbox],
                                              'lbl': ['robomaitri', 'inbox', f'robot:{me}']}) is None:
            c.update(f'{base}/inbox', 'm2m:cnt', {'acpi': [acp_inbox]})
        self._subscribe_path(c, f'{base}/inbox', NET_CREATE_CHILD)

    def _ensure_home(self, zone):
        """Zone mode: my home AE on the IN-CSE, labelled with the zone I am in now."""
        labels = ['robomaitri', 'role:robot', f'robot:{self.name}', f'zone:{zone}']
        self._register(self.home, self.home_cse, labels)
        acp = self._acp('acpAe', [{'acor': self._readers(), 'acop': OP_RETRIEVE | OP_DISCOVERY}],
                        self.home, self.home_cse)
        self.home.update(f'{self.home_cse}/{self.name}', 'm2m:ae', {'acpi': [acp]})

    def _build_robot(self):
        if self.zones:
            self._register(announce=True)
            self._ensure_robot()
            self._ensure_home(self.zone)
        else:
            self._register()
            self._ensure_robot()

    def _ensure_monitor(self):
        self._acp('acpFleet', [{'acor': ANY_ROBOTS, 'acop': OP_CREATE | OP_RETRIEVE}])

    def _discover_robots(self):
        found = set()
        if self.zones:
            for zone in self.zones['zones']:
                for path in self.home.discover(self.home_cse, ty=TY_AE, lbl=f'zone:{zone}'):
                    name = path.rstrip('/').split('/')[-1]
                    if name != self.name and self.loc.get(name) not in (None, zone):
                        self.log(f'[oneM2M] {self.name}: {name} is now in zone {zone}')
                    self.loc[name] = zone
                    found.add(name)
        else:
            for path in self.client.discover(self.cse, ty=TY_AE, lbl='role:robot'):
                found.add(path.rstrip('/').split('/')[-1])
        found.discard(self.name)
        new = found - self.peers
        if new:
            self.log(f'[oneM2M] {self.name} discovered robot(s) {sorted(new)} by label')
        self.peers |= found
        return found

    def _update_group(self, robots):
        members = sorted(f'{self.cse}/{r}/inbox' for r in robots
                         if self.client.exists(f'{self.cse}/{r}/inbox'))
        if members == self._group_members or not members:
            return
        path = f'{self.cse}/{GROUP_PATH}'
        if self.client.exists(path):
            self.client.update(path, 'm2m:grp', {'mid': members})
        else:
            self.client.create(f'{self.cse}/{MONITOR}', TY_GRP, 'm2m:grp', {
                'rn': 'robots', 'mt': TY_CNT, 'mnm': 100, 'mid': members,
                'acpi': [f'{self.cse}/{MONITOR}/acpFleet'], 'lbl': ['robomaitri', 'fleet']})
        self._group_members = members
        self.log(f'[oneM2M] group {GROUP_PATH} members: {[m.split("/")[-2] for m in members]}')

    def _subscribe_path(self, c, target, net):
        rn = f'sub-{self.name}'
        if target in self._subscribed and c.exists(f'{target}/{rn}'):
            return True
        if not c.exists(target):
            return False
        c.create(target, TY_SUB, 'm2m:sub', {'rn': rn, 'nu': self.nu, 'nct': 1, 'enc': {'net': [net]}})
        if target not in self._subscribed:
            self.log(f'[oneM2M] {self.name} subscribed to {target}')
        self._subscribed.add(target)
        return True

    def _subscribe(self, robot, sub, net):
        c, path = self.addr(robot, sub)
        return c is not None and self._subscribe_path(c, path, net)

    def _handover(self, new_zone):
        t0 = time.time()
        old_client, old_cse, old_zone = self._serving
        z = self.zones['zones'][new_zone]
        new_client = OneM2MClient(z['url'], z['cse'], originator=f'C{self.name}')
        self.log(f'[oneM2M] HANDOVER {self.name}: entering zone {new_zone}, registering at {z["cse"]} '
                 f'(still served by {old_cse})')
        self._register(new_client, z['cse'], announce=True)          # make ...
        self._ensure_robot(new_client, z['cse'])
        self._serving = (new_client, z['cse'], new_zone)             # switch
        self.loc[self.name] = new_zone
        self._old = (old_client, old_cse, old_zone, time.time() + self.grace)
        self._ensure_home(new_zone)                                   # location update at home
        ms = (time.time() - t0) * 1000.0
        self.handovers.append((old_zone, new_zone, round(ms)))
        self.log(f'[oneM2M] HANDOVER {self.name}: zone {old_zone} -> {new_zone} done in {ms:.0f} ms; '
                 f'old registration in {old_cse} kept {self.grace:.0f} s (make-before-break)')
        try:
            self.post('broadcast', {'type': 'HANDOVER', 'from': self.name, 'ts': round(time.time(), 3),
                                    'zone': new_zone, 'cse': z['cse'], 'from_zone': old_zone,
                                    'ms': round(ms)})
        except (OneM2MError, OSError):
            pass

    def _maintain(self):
        while not self._stop.is_set():
            self._wake.clear()
            try:
                if self.role == 'robot':
                    own = f'{self.cse}/{self.name}/status'
                    alive = self.ready and self.client.exists(own) and (
                        not self.zones or self.home.exists(f'{self.home_cse}/{self.name}'))
                else:
                    alive = self.ready and self.client.exists(f'{self.cse}/{self.name}/acpFleet')
                if not alive:
                    if self.ready:
                        self.log(f'[oneM2M] {self.name}: my resources are gone (CSE restarted?); rebuilding')
                        self.ready = False
                        self._subscribed.clear()
                        self._group_members = None
                    if self.role == 'robot':
                        self._build_robot()
                    else:
                        self._register()
                        self._ensure_monitor()
                elif self.role == 'robot':
                    self._subscribe_path(self.client, f'{self.cse}/{self.name}/inbox', NET_CREATE_CHILD)
                if self._target_zone and self._target_zone != self.zone:
                    self._handover(self._target_zone)
                self._target_zone = None
                if self._old and time.time() >= self._old[3]:
                    oc, ocse, ozone, _ = self._old
                    self._old = None
                    try:
                        oc.delete(f'{ocse}/{self.name}')
                        self.log(f'[oneM2M] {self.name}: old registration in zone {ozone} ({ocse}) removed')
                    except (OneM2MError, OSError) as e:
                        self.log(f'[oneM2M] {self.name}: could not remove old registration ({e})')
                robots = self._discover_robots() | set(self.peers)
                for r in robots:
                    self._subscribe(r, '/status', NET_UPDATE)
                    if self.role == 'monitor':
                        self._subscribe(r, '/inbox', NET_CREATE_CHILD)
                if self.zones:
                    self.group_ok = False           # group fan-out does not cross CSEs in ACME
                elif self.role == 'monitor':
                    self._update_group(robots)
                else:
                    self.group_ok = self.client.exists(f'{self.cse}/{GROUP_PATH}')
                if not self.ready:
                    self.ready = True
                    if self.zones:
                        where = f'zone {self.zone} ({self.cse}) + home on {self.home_cse}' if self.zone \
                            else f'{self.home_cse} (sees all zones)'
                        self.log(f'[oneM2M] {self.name} registered: {where}')
                    else:
                        via = f'MQTT broker {self.poa}' if self.binding == 'mqtt' else self.client.base
                        self.log(f'[oneM2M] {self.name} registered at {self.cse} via {via}')
            except (OneM2MError, OSError) as e:
                self.ready = False
                self.log(f'[oneM2M] {self.name}: CSE not ready ({e}); retrying')
            delay = 3.0                                  # woken early by a zone change / peer HANDOVER
            if self._old:
                delay = min(delay, max(0.1, self._old[3] - time.time()))
            self._wake.wait(delay)

    # --- messaging -----------------------------------------------------------------------
    def _send_to(self, peer, content, et=None):
        c, path = self.addr(peer, '/inbox')
        if c is None:
            self._discover_robots()
            c, path = self.addr(peer, '/inbox')
            if c is None:
                raise OSError(f'{peer} is not registered in any zone yet')
        try:
            c.add_cin(path, content, et=et)
        except OneM2MError as e:
            if not self.zones or e.status not in (403, 404):
                raise
            self._discover_robots()                     # peer may have moved: look again, retry once
            c, path = self.addr(peer, '/inbox')
            if c is None:
                raise OSError(f'{peer} is not registered in any zone yet') from None
            c.add_cin(path, content, et=et)
   

    def post(self, container, msg):
        """container: 'status' (update my flexContainer), 'broadcast' (every robot's inbox),
        or ('inbox', peer). A message with 'reply_by' gets that as its oneM2M expiration time."""
        if container == 'status':
            client, cse, _ = self._serving
            client.update(f'{cse}/{self.name}/status', STATUS_TYPE, status_to_flex(msg))
            old = self._old
            if old:                                     # during a handover keep the old copy fresh
                try:
                    old[0].update(f'{old[1]}/{self.name}/status', STATUS_TYPE, status_to_flex(msg))
                except (OneM2MError, OSError):
                    pass
            return
        content = json.dumps(msg)
        if container == 'broadcast':
            if self.group_ok:
                try:   # one request, the CSE fans it out to every member inbox
                    self.client._req('POST', f'{self.cse}/{GROUP_PATH}/fopt',
                                     {'m2m:cin': {'con': content, 'cnf': 'application/json:0'}}, TY_CIN)
                    return
                except OneM2MError as e:
                    self.log(f'[oneM2M] group fanout failed ({e.rsc}); sending to each robot')
            for p in sorted(self.peers):
                try:
                    self._send_to(p, content)
                except (OneM2MError, OSError) as e:
                    self.log(f'[oneM2M] broadcast to {p} failed ({e})')
            return
        _, peer = container
        et = None
        if msg.get('reply_by'):
            et = to_onem2m_time(max(float(msg['reply_by']), time.time() + 2))
        self._send_to(peer, content, et=et)

    def _on_sgn(self, sgn):
        msg = sgn_to_msg(sgn)
        if msg is not None:
            self.queue.put((sgn.get('sur', ''), msg))

    def poll(self):
        """Yield (subscription_path, message_dict) for every notification received."""
        while True:
            try:
                item = self.queue.get_nowait()
            except queue.Empty:
                return
            m = item[1]
            if m.get('type') == 'HANDOVER' and m.get('from') and m.get('zone') and self.zones:
                self.loc[m['from']] = m['zone']         # peer moved: re-subscribe right away
                self._wake.set()
            yield item

    def close(self):
        self._stop.set()
        self._wake.set()
        (self.server or self.client).close()


if __name__ == '__main__':
    # Self-test: monitor + two robots; status, broadcast via group, directed message with expiry.
    import sys
    url = 'http://127.0.0.1:8080'
    binding = sys.argv[1] if len(sys.argv) > 1 else 'http'      # 'mqtt' to test the MQTT binding
    m = FleetMember(MONITOR, [], url, 'cse-in', 19200, role='monitor')   # monitor always HTTP
    a = FleetMember('robot1', [], url, 'cse-in', 19201, binding=binding)
    b = FleetMember('robot2', [], url, 'cse-in', 19202, binding=binding)
    for _ in range(100):
        if (a.ready and b.ready and a.group_ok and len(m._group_members or []) == 2
                and 'cse-in/robot1/status' in b._subscribed):
            break
        time.sleep(0.2)
    t0 = time.time()
    a.post('status', {'type': 'STATUS', 'from': 'robot1', 'ts': t0, 'state': 'MOVING',
                      'pose': {'x': 1.0, 'y': 2.0, 'yaw': 0.0}, 'route': ['rack_A'], 'load': 1, 'capacity': 3,
                      'battery': 99.5, 'target': 'rack_A', 'carrying': []})
    a.post('broadcast', {'type': 'TASK_ANNOUNCE', 'from': 'robot1', 'ts': t0, 'racks': ['rack_A']})
    a.post(('inbox', 'robot2'), {'type': 'HELP_REQUEST', 'from': 'robot1', 'to': 'robot2', 'ts': t0,
                                 'reply_by': t0 + 5})
    got = []
    for _ in range(400):
        for sur, msg in b.poll():
            if msg.get('from') == 'robot1':
                got.append((sur, msg))
                print(f'robot2 got {msg["type"]:<14} ({(time.time() - msg["ts"]) * 1000:.0f} ms)')
        if len(got) >= 3:
            break
        time.sleep(0.005)
    for x in (a, b, m):
        x.close()
    print('OK' if {g[1]['type'] for g in got} == {'STATUS', 'TASK_ANNOUNCE', 'HELP_REQUEST'} else 'FAILED')