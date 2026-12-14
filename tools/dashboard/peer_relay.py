#!/usr/bin/env python3
"""Relay map-frame peer telemetry between drone1 and drone2."""
import argparse
import asyncio
from collections import deque
from contextlib import AsyncExitStack
import json
import math
from pathlib import Path
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src'))
from localization.state_checks import fresh, finite, uncertainty
from flight.settings import load_coordination_settings


# Pose and odometry are the drones' 10 Hz copies (fusion_node SLOW_TOPICS): rosbridge decodes every
# message it receives before throttling, and the full-rate topics cost it about half a core.
TOPICS = {
    'pose': ('/pidrone/localization/fused_10hz', 'geometry_msgs/PoseWithCovarianceStamped'),
    'odom': ('/pidrone/localization/odometry_10hz', 'nav_msgs/Odometry'),
    'ready': ('/pidrone/localization/ready', 'std_msgs/Bool'),
    'anchors': ('/pidrone/localization/anchors', 'pidrone_pkg/AnchorLayout'),
    'generation': ('/pidrone/localization/generation', 'std_msgs/UInt32'),
}
# A drone's tag table exists only while it runs a routine; without it the peer gets an empty one.
TAGS_TOPIC = ('/pidrone/coordination/tags', 'pidrone_pkg/TagTable')
EMPTY_TAGS = {'tag_ids': [], 'tag_x': [], 'tag_y': [], 'tag_observed': [], 'payload_attached': False}
PEER_TOPIC = '/pidrone/coordination/peer'
# The leader needs the follower's original measurement times for pickup verification.
PICKUP_TOPICS = {
    '/pidrone/payload/estimate': ('/pidrone/payload/peer_estimate', 'std_msgs/String'),
    '/pidrone/apriltag/relative': ('/pidrone/apriltag/peer_relative', 'std_msgs/String'),
}
# Handshake messages pass both ways unchanged. Pickup reports go only to the leader.
FORWARD = {
    **PICKUP_TOPICS,
    '/pidrone/coordination/plan': ('/pidrone/coordination/peer_plan', 'pidrone_pkg/Plan'),
    '/pidrone/coordination/plan_status': ('/pidrone/coordination/peer_plan_status', 'pidrone_pkg/PlanStatus'),
}
# Each drone stamps its 10 Hz plan status with its own clock. The smallest receipt delay over a
# few seconds is about the fastest delivery plus the clock difference, so comparing the two
# drones' smallest delays gives their clock offset; the laptop's own clock error cancels.
STATUS_TOPIC = '/pidrone/coordination/plan_status'
CLOCK_TOPIC = '/pidrone/coordination/clock_offset'
CLOCK_WINDOW_S = 5.0
CLOCK_MIN_SAMPLES = 10
# Called with (wall time, status) on each relay status change; the server saves them with --log runs.
status_listeners = []
last_status = None
STATE_TIMEOUT = load_coordination_settings()['state_timeout_s']
SEND_TIMEOUT_S = .1      # a relay send slower than this is dropped; the next comes 0.1 s later
MAX_BACKLOG_BYTES = 65536  # skip sends while this much is still queued for a drone (no stale bursts)


def stamp(header):
    return float(header['stamp']['secs']) + float(header['stamp']['nsecs']) * 1e-9


class Client:
    def __init__(self, socket):
        self.socket, self.latest, self.error = socket, {}, None
        self.peer = None
        self.skipped = 0  # periodic sends dropped because this drone was not keeping up
        self.delays = deque(maxlen=100)  # (laptop receipt time, receipt time - drone stamp)

    async def start(self, leader):
        for key, (topic, kind) in TOPICS.items():
            # The 10 Hz copies are already rate-limited onboard; a 100 ms throttle would drop
            # every copy that arrives a little early.
            await self.send({'op': 'subscribe', 'id': key, 'topic': topic, 'type': kind,
                             'queue_length': 1, 'throttle_rate': 0 if topic.endswith('_10hz') else 100})
        await self.send({'op': 'subscribe', 'id': 'tags', 'topic': TAGS_TOPIC[0], 'type': TAGS_TOPIC[1],
                         'queue_length': 1})
        await self.send({'op': 'advertise', 'topic': PEER_TOPIC, 'type': 'pidrone_pkg/PeerState'})
        await self.send({'op': 'advertise', 'topic': CLOCK_TOPIC, 'type': 'std_msgs/Float64'})
        for topic, (peer_topic, kind) in FORWARD.items():
            if topic not in PICKUP_TOPICS or not leader:
                await self.send({'op': 'subscribe', 'topic': topic, 'type': kind, 'queue_length': 1})
            if topic not in PICKUP_TOPICS or leader:
                await self.send({'op': 'advertise', 'topic': peer_topic, 'type': kind})
        self.receiver = asyncio.create_task(self.receive())

    async def send(self, message):
        await self.socket.send(json.dumps(message, allow_nan=False))

    async def send_or_skip(self, message):
        """Send one periodic message, or drop it if this drone is not keeping up: a slow
        or backed-up connection costs that one message, not both drones' connections.
        A connection that is really gone is closed by the ping timeout and reconnected."""
        transport = getattr(self.socket, 'transport', None)
        if transport is not None and transport.get_write_buffer_size() > MAX_BACKLOG_BYTES:
            self.skipped += 1
            return False
        try:
            await asyncio.wait_for(self.send(message), timeout=SEND_TIMEOUT_S)
        except asyncio.TimeoutError:
            self.skipped += 1
            return False
        return True

    async def receive(self):
        keys = {value[0]: key for key, value in TOPICS.items()}
        keys[TAGS_TOPIC[0]] = 'tags'
        try:
            async for packet in self.socket:
                received = time.time()
                message = json.loads(packet)
                if message.get('op') != 'publish':
                    continue
                if message.get('topic') == STATUS_TOPIC:
                    try:
                        self.delays.append((received, received - stamp(message['msg']['header'])))
                    except (KeyError, TypeError, ValueError):
                        pass
                if message.get('topic') in keys:
                    self.update(keys[message['topic']], message['msg'])
                elif message.get('topic') in FORWARD and self.peer is not None:
                    # Drop a stalled delivery so new reports can get through.
                    try:
                        await asyncio.wait_for(self.peer.send({
                            'op': 'publish', 'topic': FORWARD[message['topic']][0],
                            'msg': message['msg']}), timeout=.1)
                    except asyncio.TimeoutError:
                        pass
        except Exception as error:
            self.error = str(error)
        finally:
            self.error = self.error or 'rosbridge disconnected'

    def update(self, key, message):
        if key == 'anchors' and key in self.latest:
            previous = self.latest[key][0]
            try:
                ids, positions = message['anchor_ids'], message['positions']
                known = dict(zip(previous['anchor_ids'], previous['positions']))
                if (len(previous['anchor_ids']) == len(previous['positions']) == len(known) == 4
                        and len(ids) == len(positions) == len(set(ids)) < 4
                        and message['header']['frame_id'] == previous['header']['frame_id']
                        and fresh(stamp(message['header']), time.time(), STATE_TIMEOUT)
                        and all(name in known and all(float(p[axis]) == float(known[name][axis])
                                                     for axis in ('x', 'y', 'z'))
                                for name, p in zip(ids, positions))):
                    # Keep the complete observation's sensor AND receipt timestamps.
                    # Partial reports cannot extend its lifetime.
                    return
            except (KeyError, TypeError, ValueError, IndexError, OverflowError):
                pass
        # Changed/invalid reports replace the old layout, requiring a new complete one.
        self.latest[key] = (message, time.monotonic())

    def snapshot(self):
        if self.error:
            raise RuntimeError(self.error)
        return dict(self.latest)


def read_state(snapshot, now, received_now):
    # Generation is latched metadata; live measurements must still arrive promptly.
    for key in TOPICS:
        if key not in snapshot or (key != 'generation' and
                                   not 0 <= received_now - snapshot[key][1] <= STATE_TIMEOUT):
            raise ValueError('missing/stale ' + key)
    data = {key: snapshot[key][0] for key in TOPICS}
    pose, odom, anchors = (data[key] for key in ('pose', 'odom', 'anchors'))
    if not data['ready']['data']:
        raise ValueError('both drones need fresh localization')
    for message in (pose, odom, anchors):
        if not fresh(stamp(message['header']), now, STATE_TIMEOUT):
            raise ValueError('old/future sensor timestamp; check clock synchronization')
    frame = pose['header']['frame_id']
    if not frame or anchors['header']['frame_id'] != frame or odom['child_frame_id'] != 'pidrone_body':
        raise ValueError('inconsistent map/body frames')
    if abs(stamp(pose['header']) - stamp(odom['header'])) > .15:
        raise ValueError('pose/velocity timestamp skew')
    uncertainty(pose['pose']['covariance'])
    q = pose['pose']['pose']['orientation']
    qx, qy, qz, qw = (float(q[k]) for k in ('x', 'y', 'z', 'w'))
    norm = math.hypot(math.hypot(qx, qy), math.hypot(qz, qw))
    if not finite((norm,)) or norm < 1e-6:
        raise ValueError('invalid attitude')
    qx, qy, qz, qw = (v / norm for v in (qx, qy, qz, qw))
    yaw = math.atan2(2*(qw*qz+qx*qy), 1-2*(qy*qy+qz*qz))
    velocity = odom['twist']['twist']['linear']
    vx, vy = float(velocity['x']), float(velocity['y'])
    world = {'x': math.cos(yaw)*vx-math.sin(yaw)*vy,
             'y': math.sin(yaw)*vx+math.cos(yaw)*vy, 'z': 0.0}
    p = pose['pose']['pose']['position']
    if not finite(tuple(float(p[k]) for k in ('x', 'y', 'z')) + (world['x'], world['y'])):
        raise ValueError('invalid position/velocity')
    if len(set(anchors['anchor_ids'])) != 4 or len(anchors['anchor_ids']) != 4 or len(anchors['positions']) != 4:
        raise ValueError('four distinct surveyed anchors required')
    layout = sorted((key, tuple(float(p[k]) for k in ('x', 'y', 'z')))
                    for key, p in zip(anchors['anchor_ids'], anchors['positions']))
    if not finite(tuple(v for _, p in layout for v in p)):
        raise ValueError('invalid anchor geometry')
    oldest = min((pose['header'], odom['header']), key=stamp)
    return {'header': dict(oldest, frame_id=frame), 'pose': pose['pose'], 'velocity': world,
            'generation': data['generation']['data'], 'layout': layout}


def clock_offsets(delays, now):
    """Each drone's peer clock minus its own clock (s), or None without enough recent statuses."""
    fastest = []
    for samples in delays:
        recent = [delay for received, delay in samples if 0 <= now - received <= CLOCK_WINDOW_S]
        if len(recent) < CLOCK_MIN_SAMPLES:
            return None
        fastest.append(min(recent))
    return [fastest[0] - fastest[1], fastest[1] - fastest[0]]


def peer_messages(snapshots, now, received_now):
    states = [read_state(snapshot, now, received_now) for snapshot in snapshots]
    if (states[0]['layout'] != states[1]['layout'] or
            states[0]['header']['frame_id'] != states[1]['header']['frame_id']):
        raise ValueError('drones must share the same surveyed anchor map')
    messages = []
    for recipient in (0, 1):
        peer = states[1-recipient]
        tags = snapshots[1-recipient].get('tags')
        tags = tags[0] if tags and 0 <= received_now - tags[1] <= STATE_TIMEOUT else EMPTY_TAGS
        messages.append({'header': peer['header'], 'pose': peer['pose'], 'velocity': peer['velocity'],
                         'tags': tags,
                         'drone_id': 'drone%d' % (2-recipient), 'recipient_id': 'drone%d' % (recipient+1),
                         'recipient_generation': states[recipient]['generation']})
    return messages


async def relay(stop, endpoints=('ws://drone1.local:9090', 'ws://drone2.local:9090')):
    """Wait for both ROS connections and reconnect until the laptop server stops."""
    from websockets.asyncio.client import connect
    from websockets.exceptions import WebSocketException
    previous = None

    def report(status):
        global last_status
        nonlocal previous
        if status != previous:
            print(status, flush=True)
            previous = last_status = status
            for listener in list(status_listeners):
                listener(time.time(), status)

    while not stop.is_set():
        try:
            async with AsyncExitStack() as stack:
                clients = []
                for url in endpoints:
                    if stop.is_set():
                        return
                    # Connect directly to the drones; telemetry still expires after 0.5 s.
                    clients.append(Client(await stack.enter_async_context(connect(
                        url, proxy=None, open_timeout=3, close_timeout=.3, ping_interval=1, ping_timeout=5))))
                    await asyncio.wait_for(clients[-1].start(leader=len(clients) == 1), timeout=1)
                    stack.callback(clients[-1].receiver.cancel)
                clients[0].peer, clients[1].peer = clients[1], clients[0]
                deadline = time.monotonic()
                while not stop.is_set():
                    # Independent of localization: the handshake needs it on the ground too.
                    offsets = clock_offsets([c.delays for c in clients], time.time())
                    if offsets is not None:
                        await asyncio.gather(*(
                            client.send_or_skip({'op': 'publish', 'topic': CLOCK_TOPIC, 'msg': {'data': offset}})
                            for client, offset in zip(clients, offsets)))
                    try:
                        messages = peer_messages([c.snapshot() for c in clients], time.time(), time.monotonic())
                        # Both sends start together; a drone that is not keeping up misses this one.
                        sent = await asyncio.gather(*(
                            client.send_or_skip({'op': 'publish', 'topic': PEER_TOPIC, 'msg': message})
                            for client, message in zip(clients, messages)))
                        slow = [url for url, ok in zip(endpoints, sent) if not ok]
                        status = ('Relaying peer telemetry.' if not slow else
                                  'Relaying peer telemetry; skipped a send to ' + ', '.join(slow))
                    except (ValueError, KeyError, TypeError, IndexError, OverflowError) as error:
                        status = 'Peer relay paused: ' + str(error)
                    report(status)
                    deadline = max(deadline + .1, time.monotonic())
                    await asyncio.sleep(max(0., deadline - time.monotonic()))
        except (OSError, RuntimeError, asyncio.TimeoutError, WebSocketException) as error:
            report('Peer relay waiting for both drones: ' + (str(error) or 'send timed out'))
            await asyncio.sleep(2)


def run(stop, endpoints=('ws://drone1.local:9090', 'ws://drone2.local:9090')):
    asyncio.run(relay(stop, endpoints))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--drone1', default='ws://drone1.local:9090')
    parser.add_argument('--drone2', default='ws://drone2.local:9090')
    args = parser.parse_args()
    if args.drone1 == args.drone2:
        parser.error('Use distinct rosbridge endpoints')
    stop = threading.Event()
    try:
        run(stop, (args.drone1, args.drone2))
    except KeyboardInterrupt:
        print('\nRelay stopped; paired flights will request XY braking on stale peer data.')
    finally:
        stop.set()
    return 0


if __name__ == '__main__':
    sys.exit(main())
