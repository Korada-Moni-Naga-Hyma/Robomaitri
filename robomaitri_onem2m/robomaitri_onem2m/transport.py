"""Message transport between robot agents.

The agents only ever call:
    transport.broadcast(msg)      -> every robot sees it (STATUS, TASK_ANNOUNCE)
    transport.send(to, msg)       -> one robot's inbox (HELP_REQUEST, HELP_ACCEPT, ...)
and receive everything through the on_message(msg) callback.

Messages are plain dicts serialised as JSON. They travel either over ROS 2 topics
(RosTransport) or through oneM2M CSEs (OneM2MTransport: HTTP or MQTT binding, one CSE or
zone MN-CSEs + IN-CSE), without touching the decision logic in robot_agent.py.

ROS 2 topics used by RosTransport:
    /fleet/status        broadcast, ~2 Hz per robot
    /fleet/announce      broadcast, on new tasks
    /<robot>/inbox       directed messages for that robot
"""
import json
import time

from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String

_QOS = QoSProfile(depth=20,
                  reliability=QoSReliabilityPolicy.RELIABLE,
                  durability=QoSDurabilityPolicy.VOLATILE)


class RosTransport:
    def __init__(self, node, robot_name, on_message):
        self.node = node
        self.me = robot_name
        self.on_message = on_message
        self._status_pub = node.create_publisher(String, '/fleet/status', _QOS)
        self._announce_pub = node.create_publisher(String, '/fleet/announce', _QOS)
        self._inbox_pubs = {}
        node.create_subscription(String, '/fleet/status', self._rx, _QOS)
        node.create_subscription(String, '/fleet/announce', self._rx, _QOS)
        node.create_subscription(String, f'/{robot_name}/inbox', self._rx, _QOS)

    def _stamp(self, msg):
        msg = dict(msg)
        msg.setdefault('from', self.me)
        msg['ts'] = round(time.time(), 3)
        return msg

    def broadcast(self, msg):
        msg = self._stamp(msg)
        pub = self._status_pub if msg['type'] == 'STATUS' else self._announce_pub
        pub.publish(String(data=json.dumps(msg)))

    def send(self, to, msg):
        msg = self._stamp(msg)
        msg['to'] = to
        if to not in self._inbox_pubs:
            self._inbox_pubs[to] = self.node.create_publisher(String, f'/{to}/inbox', _QOS)
        self._inbox_pubs[to].publish(String(data=json.dumps(msg)))

    def _rx(self, ros_msg):
        try:
            msg = json.loads(ros_msg.data)
        except ValueError:
            self.node.get_logger().warn(f'Bad JSON: {ros_msg.data[:80]}')
            return
        if msg.get('from') == self.me:
            return  # ignore our own broadcasts
        self.on_message(msg)


class OneM2MTransport:
    """Same interface as RosTransport, but every message goes through a oneM2M CSE.

    broadcast(STATUS)        -> update of my typed flexContainer <cse>/<me>/status
    broadcast(other types)   -> one POST to the fleet group's fanOutPoint; the CSE copies it
                                into every robot's inbox (direct posts if no group exists)
    send(to, msg)            -> new contentInstance in <cse>/<to>/inbox (HELP_REQUEST expires)
    receiving                -> CSE notifications (peers' status updates, new messages in my
                                inbox) -> on_message(msg) in the ROS thread
    zones (Step 5)           -> my status/inbox live on my zone's MN-CSE; every STATUS also
                                reports my position, which triggers a handover between zones
    oneM2M calls run in a background thread so the ROS executor never blocks.
    """

    def __init__(self, node, robot_name, on_message, peers, cse_url, cse_name, notify_port,
                 binding='http', mqtt_url='mqtt://127.0.0.1:1883', zones=''):
        import queue as _queue
        import threading as _threading
        from robomaitri_onem2m.onem2m import FleetMember, OneM2MError, load_zones
        self.node = node
        self.me = robot_name
        self.on_message = on_message
        self._err = OneM2MError
        # background threads never call the ROS logger directly: lines are queued and
        # printed from the ROS timer below
        self._logq = _queue.Queue()
        self.member = FleetMember(robot_name, peers, cse_url, cse_name, notify_port,
                                  binding=binding, mqtt_url=mqtt_url, log=self._logq.put,
                                  zones=load_zones(zones), start_xy=tuple(node.pose[:2]))
        self._out = _queue.Queue(maxsize=200)
        self._status_pending = False
        _threading.Thread(target=self._sender, daemon=True).start()
        node.create_timer(0.05, self._drain)

    def _stamp(self, msg):
        msg = dict(msg)
        msg.setdefault('from', self.me)
        msg['ts'] = round(time.time(), 3)
        return msg

    def broadcast(self, msg):
        msg = self._stamp(msg)
        if msg['type'] == 'STATUS' and msg.get('pose'):
            self.member.set_position(msg['pose']['x'], msg['pose']['y'])   # zone change -> handover
        self._enqueue('status' if msg['type'] == 'STATUS' else 'broadcast', msg)

    def send(self, to, msg):
        msg = self._stamp(msg)
        msg['to'] = to
        self._enqueue(('inbox', to), msg)

    def _enqueue(self, where, msg):
        if msg['type'] == 'STATUS':
            if not self.member.ready:
                return  # not registered yet; status is periodic anyway
            if self._status_pending:
                return  # previous status still being sent; skip rather than queue stale poses
            self._status_pending = True
        try:
            self._out.put_nowait((where, msg))
        except Exception:
            pass

    def _sender(self):
        while True:
            where, msg = self._out.get()
            if where == 'status':
                self._status_pending = False
            for attempt in range(3):
                try:
                    self.member.post(where, msg)
                    break
                except Exception as e:  
                    if attempt == 2:
                        self._logq.put(f'oneM2M send failed ({msg["type"]} -> {where}): {e}')
                    time.sleep(0.3)

    def _drain(self):
        while not self._logq.empty():
            self.node.get_logger().info(self._logq.get_nowait())
        for _sur, msg in self.member.poll():
            if isinstance(msg, dict) and msg.get('from') not in (None, self.me):
                self.on_message(msg)


def make_transport(node, robot_name, on_message, kind='ros', peers=(), cse_url='http://127.0.0.1:8080',
                   cse_name='cse-in', notify_port=19101, binding='http', mqtt_url='mqtt://127.0.0.1:1883',
                   zones=''):
    if kind == 'onem2m':
        return OneM2MTransport(node, robot_name, on_message, list(peers), cse_url, cse_name, notify_port,
                               binding, mqtt_url, zones)
    return RosTransport(node, robot_name, on_message)