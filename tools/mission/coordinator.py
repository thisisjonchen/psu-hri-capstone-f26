#!/usr/bin/env python3
"""Laptop mission coordinator for paired payload pickup and delivery.

Run before starting routines/payload_mission.py on both drones:

  python3 tools/mission/coordinator.py --verify transit

It connects to both drones' rosbridge, waits for the dashboard's synchronized
start, plans the mission from the averaged AprilTag map (tag 0 PAYLOAD, tag 1
DROP_OFF; --payload/--dropoff override them) and each drone's room position, then
sends one phase at a time. Phases advance on time limits only; the coordinator never
waits for a drone. Watch both drones and disarm manually if they fall out of step.
Ctrl-C sends LAND; the drones also land if commands stop.
"""
import argparse
import json
import math
import sys
import threading
import time
import uuid

DRONES = ('drone1', 'drone2')
COMMAND_TOPIC = '/pidrone/mission/command'
STATUS_TOPIC = '/pidrone/mission/status'
TAKEOFF_HEIGHT_M = 0.25  # params/flight.yaml takeoff_height_m

# Time limits. Horizontal: 1.5x the speed-limited travel time plus 5 s for
# acceleration, the final proportional approach (move_gain 0.5 1/s) and rate-limited
# UWB corrections. Vertical: 6 s for the height loop to settle (time constant about
# 1.25 s, then altitude_settle_s) plus 10 s per metre for climb/descent limits and
# load. Takeoff and verification are fixed holds.
MOVE_FACTOR, MOVE_MARGIN_S = 1.5, 5.0
ALTITUDE_BASE_S, ALTITUDE_S_PER_M = 6.0, 10.0
TAKEOFF_S, VERIFY_S = 15.0, 5.0


def move_window(distance, speed):
    return MOVE_FACTOR * distance / speed + MOVE_MARGIN_S


def altitude_window(change):
    return ALTITUDE_BASE_S + ALTITUDE_S_PER_M * abs(change)


def sides(positions):
    """Map each drone to -1 (left, lower room X) or +1 (right) from its room position."""
    (first, a), (second, b) = sorted(positions.items(), key=lambda item: item[1][0])
    if b[0] - a[0] < 0.3:
        raise ValueError('drones must start side by side, at least 0.3 m apart in X')
    return {first: -1, second: 1}


class Planner(object):
    """Per-drone phase lists. Room +Y is the sweep direction; hooks open toward -Y."""

    def __init__(self, args, frame, positions):
        self.args, self.frame = args, frame
        self.side = sides(positions)
        self.position = dict((drone, tuple(xy)) for drone, xy in positions.items())
        self.height = dict((drone, TAKEOFF_HEIGHT_M) for drone in positions)

    def _altitude(self, phase, z):
        commands = {}
        for drone in self.side:
            commands[drone] = dict(phase=phase, action='ALTITUDE', z=z,
                                   window_s=altitude_window(z - self.height[drone]))
            self.height[drone] = z
        return commands

    def _move(self, phase, center, spacing, speed):
        commands = {}
        for drone, side in self.side.items():
            x, y = center[0] + side * spacing / 2., center[1]
            distance = math.hypot(x - self.position[drone][0], y - self.position[drone][1])
            commands[drone] = dict(phase=phase, action='MOVE', x=x, y=y, frame=self.frame,
                                   speed=speed, window_s=move_window(distance, speed))
            self.position[drone] = (x, y)
        return commands

    def _hold(self, phase, window):
        return dict((drone, dict(phase=phase, action='HOLD', window_s=window)) for drone in self.side)

    def takeoff(self):
        return [self._hold('TAKEOFF', TAKEOFF_S)]

    def pickup(self):
        a, (px, py) = self.args, self.args.payload
        return [self._altitude('STAGE_HEIGHT', a.stage_height),
                self._move('STAGE', (px, py - a.stage_back), a.sweep_spacing, a.speed),
                self._altitude('DESCEND', a.sweep_height),
                self._move('SWEEP', (px, py + a.sweep_past), a.sweep_spacing, a.sweep_speed),
                self._altitude('LIFT', a.lift_height),
                self._hold('VERIFY', VERIFY_S)]

    def delivery(self):
        a, (dx, dy) = self.args, self.args.dropoff
        return [self._move('TRANSIT', (dx, dy), a.hook_spacing, a.speed),
                self._altitude('LOWER', a.sweep_height),
                self._move('RELEASE', (dx, dy - a.release_back), a.hook_spacing, a.sweep_speed)]


class Bridge(object):
    """One rosbridge connection: latest message per subscribed topic."""

    TOPICS = {'/pidrone/routine/start': 'std_msgs/Empty',
              '/pidrone/localization/fused': 'geometry_msgs/PoseWithCovarianceStamped',
              '/pidrone/apriltag/map': 'pidrone_pkg/TagMap',
              STATUS_TOPIC: 'std_msgs/String'}

    def __init__(self, url):
        from websockets.sync.client import connect
        self.socket = connect(url, open_timeout=5, close_timeout=1)
        self.lock = threading.Lock()
        self.latest, self.received = {}, {}
        for topic, kind in self.TOPICS.items():
            self.send({'op': 'subscribe', 'topic': topic, 'type': kind, 'queue_length': 1})
        self.send({'op': 'advertise', 'topic': COMMAND_TOPIC, 'type': 'std_msgs/String'})
        threading.Thread(target=self.receive, daemon=True).start()

    def send(self, message):
        self.socket.send(json.dumps(message, allow_nan=False))

    def receive(self):
        for packet in self.socket:
            message = json.loads(packet)
            if message.get('op') == 'publish':
                with self.lock:
                    self.latest[message['topic']] = message['msg']
                    self.received[message['topic']] = time.monotonic()

    def get(self, topic):
        with self.lock:
            return self.latest.get(topic), self.received.get(topic)

    def command(self, command):
        self.send({'op': 'publish', 'topic': COMMAND_TOPIC, 'msg': {'data': json.dumps(command)}})


def tag_position(bridges, tag_id, frame):
    """Average one tag's mapped XY over the drones that have it, in the shared frame."""
    points = []
    for bridge in bridges.values():
        tags, _ = bridge.get('/pidrone/apriltag/map')
        if tags and tags['header']['frame_id'] == frame and tag_id in tags['tag_ids']:
            p = tags['positions'][tags['tag_ids'].index(tag_id)]
            points.append((p['x'], p['y']))
    if not points:
        raise ValueError('tag %d is not mapped; pass its position explicitly' % tag_id)
    return tuple(sum(values) / len(points) for values in zip(*points))


def room_positions(bridges, max_age=1.0):
    positions, frames = {}, set()
    for drone, bridge in bridges.items():
        pose, received = bridge.get('/pidrone/localization/fused')
        if pose is None or time.monotonic() - received > max_age:
            raise ValueError('%s has no fresh room position' % drone)
        p = pose['pose']['pose']['position']
        positions[drone] = (p['x'], p['y'])
        frames.add(pose['header']['frame_id'])
    if len(frames) != 1:
        raise ValueError('drones report different room frames: %s' % sorted(frames))
    return positions, frames.pop()


class Coordinator(object):
    def __init__(self, bridges, args):
        self.bridges, self.args = bridges, args
        self.mission = uuid.uuid4().hex
        self.seq = 0
        self.current = dict((drone, dict(phase='WAITING', action='HOLD', window_s=600.))
                            for drone in bridges)
        self.statuses = {}
        self.started = None

    def publish(self):
        for drone, bridge in self.bridges.items():
            bridge.command(dict(self.current[drone], drone=drone, mission=self.mission, seq=self.seq))

    def set_phase(self, commands):
        self.seq += 1
        self.current = commands
        phase = next(iter(commands.values()))['phase']
        print('[%6.1f s] %s (%s), limit %.1f s' % (
            self.elapsed(), phase, next(iter(commands.values()))['action'],
            max(command['window_s'] for command in commands.values())), flush=True)
        self.publish()

    def elapsed(self):
        return 0. if self.started is None else time.monotonic() - self.started

    def wait(self, seconds):
        """Republish the current phase at 5 Hz for its time limit and echo drone status."""
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.publish()
            for drone, bridge in self.bridges.items():
                status, _ = bridge.get(STATUS_TOPIC)
                if status and status != self.statuses.get(drone):
                    self.statuses[drone] = status
                    print('           %s: %s' % (drone, status['data']), flush=True)
            time.sleep(min(.2, max(0., deadline - time.monotonic())))

    def run_phases(self, phases):
        for commands in phases:
            self.set_phase(commands)
            self.wait(max(command['window_s'] for command in commands.values()))

    def land(self, reason):
        print('Landing: %s' % reason, flush=True)
        self.set_phase(dict((drone, dict(phase='LAND', action='LAND', window_s=600.))
                            for drone in self.bridges))
        self.wait(2.)

    def wait_for_start(self):
        print('Mission %s: waiting for the dashboard synchronized start...' % self.mission, flush=True)
        seen = dict((drone, bridge.get('/pidrone/routine/start')[1]) for drone, bridge in self.bridges.items())
        while True:
            self.publish()
            if any(bridge.get('/pidrone/routine/start')[1] != seen[drone]
                   for drone, bridge in self.bridges.items()):
                self.started = time.monotonic()
                return
            time.sleep(.2)

    def decide(self):
        """VERIFY outcome. The fused telemetry/CNN estimate replaces this flag later."""
        return self.args.verify

    def run(self):
        self.wait_for_start()
        try:
            positions, frame = room_positions(self.bridges)
            a = self.args
            a.payload = a.payload or tag_position(self.bridges, 0, frame)
            a.dropoff = a.dropoff or tag_position(self.bridges, 1, frame)
            planner = Planner(a, frame, positions)
        except (ValueError, KeyError, TypeError) as error:
            # The drones are already taking off; they land as soon as takeoff completes.
            return self.land('cannot plan mission: %s' % error)
        print('Payload %.2f, %.2f; drop-off %.2f, %.2f; left %s' % (
            a.payload + a.dropoff + (min(planner.side, key=planner.side.get),)), flush=True)
        self.run_phases(planner.takeoff())
        for attempt in range(a.attempts):
            self.run_phases(planner.pickup())
            decision = self.decide()
            print('VERIFY attempt %d: %s' % (attempt + 1, decision), flush=True)
            if decision == 'transit':
                self.run_phases(planner.delivery())
                return self.land('delivery complete')
            if decision != 'retry':
                return self.land('payload not verified')
        return self.land('no pickup after %d attempts' % a.attempts)


def parse_args(argv=None):
    def point(text):
        x, y = (float(v) for v in text.split(','))
        if not all(math.isfinite(v) for v in (x, y)):
            raise argparse.ArgumentTypeError('coordinates must be finite')
        return (x, y)

    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--payload', type=point, help='payload center X,Y in the room frame (default: tag 0)')
    parser.add_argument('--dropoff', type=point, help='drop-off center X,Y (default: tag 1)')
    parser.add_argument('--verify', choices=('land', 'transit', 'retry'), default='land',
                        help='VERIFY outcome until the payload estimate exists (default: land)')
    parser.add_argument('--attempts', type=int, default=3, help='pickup attempts before landing (default: 3)')
    # Geometry defaults are placeholders until the hand sweep test sets them.
    parser.add_argument('--hook-spacing', type=float, default=1.0, help='payload hook spacing in X (m)')
    parser.add_argument('--sweep-spacing', type=float, default=1.0, help='drone spacing during the sweep (m)')
    parser.add_argument('--stage-height', type=float, default=0.5, help='height for staging moves (m)')
    parser.add_argument('--sweep-height', type=float, default=0.3, help='height during the sweep (m)')
    parser.add_argument('--lift-height', type=float, default=0.9, help='carry height (m)')
    parser.add_argument('--stage-back', type=float, default=0.5, help='start this far -Y of the payload (m)')
    parser.add_argument('--sweep-past', type=float, default=0.15, help='end this far +Y of the payload (m)')
    parser.add_argument('--release-back', type=float, default=0.4, help='back off this far -Y to release (m)')
    parser.add_argument('--speed', type=float, default=0.05, help='staging/transit speed (m/s)')
    parser.add_argument('--sweep-speed', type=float, default=0.03, help='sweep/release speed (m/s)')
    args = parser.parse_args(argv)
    for name in ('hook_spacing', 'sweep_spacing', 'stage_height', 'sweep_height', 'lift_height',
                 'stage_back', 'sweep_past', 'release_back', 'speed', 'sweep_speed'):
        value = getattr(args, name)
        if not math.isfinite(value) or value <= 0:
            parser.error('--%s must be finite and positive' % name.replace('_', '-'))
    if max(args.speed, args.sweep_speed) > 0.066:
        parser.error('speeds above 0.066 m/s exceed the paired leader limit')
    if not 0.1 <= args.sweep_height < args.lift_height <= 2.0 or args.stage_height > 2.0:
        parser.error('heights must satisfy 0.1 <= sweep < lift <= 2.0 m')
    if not 1 <= args.attempts <= 5:
        parser.error('--attempts must be between 1 and 5')
    return args


def main():
    args = parse_args()
    bridges = dict((drone, Bridge('ws://%s.local:9090' % drone)) for drone in DRONES)
    coordinator = Coordinator(bridges, args)
    try:
        coordinator.run()
    except KeyboardInterrupt:
        coordinator.land('interrupted')
    return 0


if __name__ == '__main__':
    sys.exit(main())
