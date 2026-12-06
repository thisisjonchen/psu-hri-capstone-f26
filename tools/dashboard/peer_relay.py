#!/usr/bin/env python3
"""Relay preflight localization and routine progress between the drones."""
import argparse
import asyncio
from contextlib import AsyncExitStack
import json
import math
from pathlib import Path
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src'))
from flight.settings import load_coordination_settings
from localization import stamp_fresh


TOPICS = {
    'pose': ('/pidrone/localization/fused', 'geometry_msgs/PoseWithCovarianceStamped'),
    'odom': ('/pidrone/localization/odometry', 'nav_msgs/Odometry'),
    'ready': ('/pidrone/localization/ready', 'std_msgs/Bool'),
    'anchors': ('/pidrone/localization/anchors', 'pidrone_pkg/AnchorLayout'),
    'generation': ('/pidrone/localization/generation', 'std_msgs/UInt32'),
    'mode': ('/pidrone/mode', 'pidrone_pkg/Mode'),
}
STAGE_TOPIC = '/pidrone/routine/stage'
PEER_STAGE_TOPIC = '/pidrone/routine/peer_stage'
SUBSCRIPTIONS = dict(TOPICS, stage=(STAGE_TOPIC, 'std_msgs/String'))
PREVIEW_TOPIC = '/pidrone/coordination/peer_preview'
PREVIEW_KEYS = tuple(key for key in TOPICS if key != 'mode')
TIMING = load_coordination_settings()
STATE_TIMEOUT = TIMING['state_timeout_s']
PREFLIGHT_PEER_TIMEOUT = TIMING['preflight_peer_timeout_s']
SENSOR_KEYS = ('pose', 'odom', 'anchors')


def stamp(header):
    return float(header['stamp']['secs']) + float(header['stamp']['nsecs']) * 1e-9


class SensorTimeError(ValueError):
    def __init__(self, drone, topic, sensor_stamp, age, receipt_age, timeout):
        if not all(map(math.isfinite, (sensor_stamp, age))) or sensor_stamp <= 0:
            kind, detail = 'invalid', 'is invalid'
        elif age < 0:
            kind, detail = 'future', f'is {-age:.3f} s ahead of the laptop clock'
        else:
            kind, detail = 'old', f'is {age:.3f} s old (limit {timeout:.3f} s)'
        self.status_key = (drone, topic, kind)
        super().__init__(f'{drone} {topic} timestamp {detail}; message received {receipt_age:.3f} s ago')


class Client:
    def __init__(self, socket):
        self.socket, self.latest, self.error = socket, {}, None
        self.preview_active = False

    async def start(self):
        for key in ('mode', 'stage'):
            await self.subscribe(key)
        await self.send({'op': 'advertise', 'topic': PREVIEW_TOPIC, 'type': 'pidrone_pkg/PeerState'})
        await self.send({'op': 'advertise', 'topic': PEER_STAGE_TOPIC, 'type': 'std_msgs/String'})
        self.receiver = asyncio.create_task(self.receive())

    async def subscribe(self, key):
        topic, kind = SUBSCRIPTIONS[key]
        await self.send({'op': 'subscribe', 'id': key, 'topic': topic, 'type': kind,
                         'queue_length': 1, 'throttle_rate': 100})

    async def set_preview(self, active):
        if self.preview_active == active:
            return
        self.preview_active = active
        for key in PREVIEW_KEYS:
            self.latest.pop(key, None)
            if active:
                await self.subscribe(key)
            else:
                await self.send({'op': 'unsubscribe', 'id': key, 'topic': TOPICS[key][0]})

    async def send(self, message):
        await self.socket.send(json.dumps(message, allow_nan=False))

    async def receive(self):
        keys = {value[0]: key for key, value in SUBSCRIPTIONS.items()}
        try:
            async for packet in self.socket:
                message = json.loads(packet)
                key = keys.get(message.get('topic'))
                if message.get('op') == 'publish' and key and (self.preview_active or key not in PREVIEW_KEYS):
                    self.update(key, message['msg'])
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
                        and stamp_fresh(stamp(message['header']), time.time(), STATE_TIMEOUT)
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


def read_state(drone, snapshot, now, received_now, sensor_timeout):
    # Generation is latched metadata; live measurements must still arrive promptly.
    for key in TOPICS:
        timeout = sensor_timeout if key in SENSOR_KEYS else STATE_TIMEOUT
        if key not in snapshot or (key != 'generation' and
                                   not 0 <= received_now - snapshot[key][1] <= timeout):
            raise ValueError(f'{drone} missing/stale {key}')
    data = {key: snapshot[key][0] for key in TOPICS}
    pose, odom, anchors = (data[key] for key in ('pose', 'odom', 'anchors'))
    if not data['ready']['data']:
        raise ValueError('both drones need fresh localization')
    for key in SENSOR_KEYS:
        sensor_stamp = stamp(data[key]['header'])
        if not stamp_fresh(sensor_stamp, now, sensor_timeout):
            raise SensorTimeError(drone, key, sensor_stamp, now - sensor_stamp,
                                  received_now - snapshot[key][1], sensor_timeout)
    frame = pose['header']['frame_id']
    if not frame or anchors['header']['frame_id'] != frame or odom['child_frame_id'] != 'pidrone_body':
        raise ValueError('inconsistent map/body frames')
    if abs(stamp(pose['header']) - stamp(odom['header'])) > .15:
        raise ValueError('pose/velocity timestamp skew')
    covariance = pose['pose']['covariance']
    xx, xy, yx, yy = (covariance[i] for i in (0, 1, 6, 7))
    if (not all(map(math.isfinite, (xx, xy, yx, yy))) or xx < 0 or yy < 0
            or abs(xy - yx) > 1e-6 or xx * yy < xy * xy - 1e-12):
        raise ValueError('invalid XY covariance')
    q = pose['pose']['pose']['orientation']
    qx, qy, qz, qw = (float(q[k]) for k in ('x', 'y', 'z', 'w'))
    norm = math.hypot(math.hypot(qx, qy), math.hypot(qz, qw))
    if not math.isfinite(norm) or norm < 1e-6:
        raise ValueError('invalid attitude')
    qx, qy, qz, qw = (v / norm for v in (qx, qy, qz, qw))
    yaw = math.atan2(2*(qw*qz+qx*qy), 1-2*(qy*qy+qz*qz))
    velocity = odom['twist']['twist']['linear']
    vx, vy = float(velocity['x']), float(velocity['y'])
    world = {'x': math.cos(yaw)*vx-math.sin(yaw)*vy,
             'y': math.sin(yaw)*vx+math.cos(yaw)*vy, 'z': 0.0}
    p = pose['pose']['pose']['position']
    if not all(map(math.isfinite, (float(p['x']), float(p['y']), float(p['z']), world['x'], world['y']))):
        raise ValueError('invalid position/velocity')
    if len(set(anchors['anchor_ids'])) != 4 or len(anchors['anchor_ids']) != 4 or len(anchors['positions']) != 4:
        raise ValueError('four distinct surveyed anchors required')
    layout = sorted((key, tuple(float(p[k]) for k in ('x', 'y', 'z')))
                    for key, p in zip(anchors['anchor_ids'], anchors['positions']))
    if not all(math.isfinite(v) for _, p in layout for v in p):
        raise ValueError('invalid anchor geometry')
    oldest = min((pose['header'], odom['header']), key=stamp)
    return {'header': dict(oldest, frame_id=frame), 'pose': pose['pose'], 'velocity': world,
            'generation': data['generation']['data'], 'layout': layout}


def both_disarmed(snapshots, received_now):
    for snapshot in snapshots:
        mode = snapshot.get('mode')
        if mode is None or not 0 <= received_now - mode[1] <= STATE_TIMEOUT or mode[0].get('mode') != 'DISARMED':
            return False
    return True


def peer_messages(snapshots, now, received_now):
    states = [read_state(f'drone{index}', snapshot, now, received_now, PREFLIGHT_PEER_TIMEOUT)
              for index, snapshot in enumerate(snapshots, start=1)]
    if (states[0]['layout'] != states[1]['layout'] or
            states[0]['header']['frame_id'] != states[1]['header']['frame_id']):
        raise ValueError('drones must share the same surveyed anchor map')
    messages = []
    for recipient in (0, 1):
        peer = states[1-recipient]
        messages.append({'header': peer['header'], 'pose': peer['pose'], 'velocity': peer['velocity'],
                         'drone_id': 'drone%d' % (2-recipient), 'recipient_id': 'drone%d' % (recipient+1),
                         'recipient_generation': states[recipient]['generation']})
    return messages


async def relay(stop, endpoints=('ws://drone1.local:9090', 'ws://drone2.local:9090')):
    """Wait for both ROS connections and reconnect until the laptop server stops."""
    from websockets.asyncio.client import connect
    from websockets.exceptions import WebSocketException
    previous = None

    def report(status, key=None):
        nonlocal previous
        key = status if key is None else key
        if key != previous:
            print(status, flush=True)
            previous = key

    while not stop.is_set():
        try:
            async with AsyncExitStack() as stack:
                clients = []
                for url in endpoints:
                    if stop.is_set():
                        return
                    # Connect directly to the drones; telemetry still expires after 0.5 s.
                    clients.append(Client(await stack.enter_async_context(connect(
                        url, proxy=None, happy_eyeballs_delay=.25, open_timeout=3, close_timeout=.3,
                        ping_interval=1, ping_timeout=5))))
                    await asyncio.wait_for(clients[-1].start(), timeout=1)
                    stack.callback(clients[-1].receiver.cancel)
                deadline = time.monotonic()
                preview_active = False
                while not stop.is_set():
                    snapshots = [client.snapshot() for client in clients]
                    received_now = time.monotonic()
                    packets = [[], []]
                    status, status_key = 'Peer relay waiting for preflight.', None
                    preview = both_disarmed(snapshots, received_now)
                    if preview != preview_active:
                        await asyncio.wait_for(asyncio.gather(*(client.set_preview(preview) for client in clients)), .3)
                        preview_active = preview
                    if preview:
                        try:
                            for outgoing, message in zip(packets, peer_messages(snapshots, time.time(), received_now)):
                                outgoing.append({'op': 'publish', 'topic': PREVIEW_TOPIC, 'msg': message})
                            status = 'Relaying preflight peer telemetry.'
                        except (ValueError, KeyError, TypeError, IndexError, OverflowError) as error:
                            status = 'Peer relay paused: ' + str(error)
                            status_key = getattr(error, 'status_key', None)
                    # Stage progress remains useful if peer localization is temporarily unavailable.
                    for outgoing, peer in zip(packets, reversed(snapshots)):
                        stage = peer.get('stage')
                        if stage is not None and 0 <= received_now - stage[1] <= STATE_TIMEOUT:
                            outgoing.append({'op': 'publish', 'topic': PEER_STAGE_TOPIC, 'msg': stage[0]})
                            if not preview:
                                status = 'Relaying routine progress.'
                    # Both recipients start together; a stalled connection ends this pair.
                    if any(packets):
                        await asyncio.wait_for(asyncio.gather(*(
                            client.send(packet) for client, outgoing in zip(clients, packets)
                            for packet in outgoing)), timeout=.1)
                    report(status, status_key)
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
        print('\nRelay stopped.')
    finally:
        stop.set()
    return 0


if __name__ == '__main__':
    sys.exit(main())
