#!/usr/bin/env python3
"""Laptop mission coordinator for paired payload pickup and delivery.

Run before starting routines/payload_mission.py on both drones:

  python3 tools/mission/coordinator.py

It connects to both drones' rosbridge, waits for the dashboard's synchronized
start, plans the mission from the averaged AprilTag map (tag 0 PAYLOAD, tag 1
DROP_OFF; --payload/--dropoff override them) and each drone's room position, then
sends one phase at a time. Phases advance on time limits only; the coordinator never
waits for a drone. At the end of VERIFY, each drone's onboard telemetry estimate
decides: unless both drones are loaded (one hook, neither, or unclear) -> retry; with no
estimates from a drone -> land; both loaded -> the
payload tag (tag 0) is checked. Over LIFT and VERIFY the tag must rise with the drones;
with --tag-veto, a trusted tag that does not (not lifted, or one hook) turns delivery
into a retry; without it the tag result is only reported.
Watch both drones and disarm manually if they fall out of step.
Ctrl-C sends LAND; the drones also land if commands stop.
"""
import argparse
from collections import deque
import json
import math
import socket
import sys
import threading
import time
import uuid

DRONES = ('drone1', 'drone2')
COMMAND_TOPIC = '/pidrone/mission/command'
STATUS_TOPIC = '/pidrone/mission/status'
ESTIMATE_TOPIC = '/pidrone/payload/estimate'
RELATIVE_TOPIC = '/pidrone/apriltag/relative'
PAYLOAD_TAG = 0
# Tag height residual (m) at which the climb fit stops being trusted at all.
TAG_NOISE_M = 0.10
MIN_TAG_FRAMES = 5
TAKEOFF_HEIGHT_M = 0.25  # params/flight.yaml takeoff_height_m

# Time limits, kept short because a full pack lasts only about 65-70 s of loaded flight.
# Horizontal: 1.2x the speed-limited travel time plus 3 s for acceleration and the final
# approach. Vertical: 6 s plus 10 s per metre, deliberately not cut: under load a climb
# waits for the climb-rate integral to build the extra thrust (about 0.1 m/s^2 per s;
# a mission climb stalled ~4 s at 0.38 m this way), and VERIFY needs the drones settled.
# Descents need no extra thrust and finished in 1.4-3.5 s; at the 0.2 m/s descent limit they get
# 3 s plus 4 s per metre.
# Takeoff and verification are fixed holds.
MOVE_FACTOR, MOVE_MARGIN_S = 1.2, 3.0
ALTITUDE_BASE_S, ALTITUDE_S_PER_M = 6.0, 10.0
DESCENT_BASE_S, DESCENT_S_PER_M = 3.0, 4.0
# The drones settle about 3.5 s after the synchronized start; a pack lasts only about
# 65-70 s of loaded flight, so fixed waits are kept short.
TAKEOFF_S, VERIFY_S = 5.0, 5.0


def move_window(distance, speed):
    return MOVE_FACTOR * distance / speed + MOVE_MARGIN_S


def altitude_window(change):
    if change < 0:
        return DESCENT_BASE_S + DESCENT_S_PER_M * -change
    return ALTITUDE_BASE_S + ALTITUDE_S_PER_M * change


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

    def staging(self):
        """Each drone's staging spot: stage_back behind the payload (-Y), sweep spacing apart."""
        a, (px, py) = self.args, self.args.payload
        return dict((drone, (px + side * a.sweep_spacing / 2., py - a.stage_back))
                    for drone, side in self.side.items())

    def pickup(self, retry=False):
        """First attempt: the drones start at their staging spots, so STAGE only corrects
        position at takeoff height before dropping to sweep height. A retry backs off to
        the staging spots at lift height (sliding the thread out of a partial hook) first."""
        a, (px, py) = self.args, self.args.payload
        return [self._move('BACK_OFF' if retry else 'STAGE', (px, py - a.stage_back), a.sweep_spacing, a.speed),
                self._altitude('SWEEP_HEIGHT', a.sweep_height),
                self._move('SWEEP', (px, py + a.sweep_past), a.sweep_spacing, a.sweep_speed),
                self._altitude('LIFT', a.lift_height),
                self._hold('VERIFY', VERIFY_S)]

    def delivery(self):
        a, (dx, dy) = self.args, self.args.dropoff
        return [self._move('TRANSIT', (dx, dy), a.hook_spacing, a.speed),
                self._altitude('LOWER', a.sweep_height),
                self._move('RELEASE', (dx, dy - a.release_back), a.hook_spacing, a.release_speed)]


class Bridge(object):
    """One rosbridge connection: latest message per subscribed topic."""

    TOPICS = {'/pidrone/routine/start': 'std_msgs/Empty',
              '/pidrone/localization/fused': 'geometry_msgs/PoseWithCovarianceStamped',
              '/pidrone/apriltag/map': 'pidrone_pkg/TagMap',
              STATUS_TOPIC: 'std_msgs/String',
              ESTIMATE_TOPIC: 'std_msgs/String',
              RELATIVE_TOPIC: 'std_msgs/String'}
    # Every message of these is kept (about a minute), not just the latest.
    HISTORY = (ESTIMATE_TOPIC, RELATIVE_TOPIC)

    def __init__(self, url):
        from websockets.sync.client import connect
        self.socket = connect(url, open_timeout=10, close_timeout=1)
        self.lock = threading.Lock()
        self.latest, self.received = {}, {}
        self.history = dict((topic, deque(maxlen=1200)) for topic in self.HISTORY)
        for topic, kind in self.TOPICS.items():
            self.send({'op': 'subscribe', 'topic': topic, 'type': kind,
                       'queue_length': 20 if topic in self.HISTORY else 1})
        self.send({'op': 'advertise', 'topic': COMMAND_TOPIC, 'type': 'std_msgs/String'})
        threading.Thread(target=self.receive, daemon=True).start()

    def send(self, message):
        self.socket.send(json.dumps(message, allow_nan=False))

    def receive(self):
        for packet in self.socket:
            message = json.loads(packet)
            if message.get('op') == 'publish':
                now = time.monotonic()
                with self.lock:
                    self.latest[message['topic']] = message['msg']
                    self.received[message['topic']] = now
                    if message['topic'] in self.history:
                        self.history[message['topic']].append((now, message['msg']))

    def get(self, topic):
        with self.lock:
            return self.latest.get(topic), self.received.get(topic)

    def _since(self, topic, since):
        with self.lock:
            messages = [message for received, message in self.history[topic] if received >= since]
        reports = []
        for message in messages:
            try:
                reports.append(json.loads(message['data']))
            except (ValueError, KeyError, TypeError):
                continue
        return reports

    def estimates(self, since):
        """Valid onboard telemetry probabilities received since a monotonic time."""
        return [float(e['p']) for e in self._since(ESTIMATE_TOPIC, since)
                if isinstance(e, dict) and e.get('valid') and isinstance(e.get('p'), (int, float))
                and 0 <= e['p'] <= 1]

    def tag_frames(self, since):
        """Per-frame camera reports (with or without tags) received since a monotonic time."""
        return [r for r in self._since(RELATIVE_TOPIC, since)
                if isinstance(r, dict) and isinstance(r.get('tags'), list)
                and isinstance(r.get('drone_height'), (int, float))]

    def command(self, command):
        self.send({'op': 'publish', 'topic': COMMAND_TOPIC, 'msg': {'data': json.dumps(command)}})


def rosbridge_url(drone):
    """Connect over IPv4: drone*.local also resolves to an IPv6 link-local address that
    stalls for seconds before the connection falls back to IPv4."""
    host = '%s.local' % drone
    try:
        host = socket.getaddrinfo(host, 9090, socket.AF_INET, socket.SOCK_STREAM)[0][4][0]
    except OSError:
        pass  # Let the connection report the failure.
    return 'ws://%s:9090' % host


def mean_logit(probabilities):
    clipped = [min(1 - 1e-3, max(1e-3, p)) for p in probabilities]
    return sum(math.log(p / (1 - p)) for p in clipped) / len(clipped)


def telemetry_belief(probabilities):
    """One drone's P(hook caught) over VERIFY, averaged in log-odds; None without estimates."""
    return None if not probabilities else 1 / (1 + math.exp(-mean_logit(probabilities)))


def assess_tag(frames_by_drone, min_climb, lifted_ratio, min_height=0., tag_id=PAYLOAD_TAG):
    """Does the payload tag rise with the drones over the top of LIFT and VERIFY?

    Only frames with the drone at or above min_height count: lower in the climb the thread
    is still slack and a hooked payload stays on the floor.
    ratio: tag height gained / drone height gained (about 1 lifted, about 0.5 one hook,
    about 0 not lifted), fit per drone and pooled so each drone's offsets cancel.
    trust (0..1) = fraction of frames that saw the tag x climb covered / min_climb
    (capped at 1) x fit consistency. A tag that swings out of view earns little trust.
    """
    total, pairs = 0, []
    for frames in frames_by_drone.values():
        frames = [f for f in frames if f['drone_height'] >= min_height]
        total += len(frames)
        points = [(f['drone_height'], t['tag_height']) for f in frames for t in f['tags']
                  if t.get('id') == tag_id and isinstance(t.get('tag_height'), (int, float))]
        if len(points) >= 2:
            pairs.append(points)
    seen = sum(len(points) for points in pairs)
    result = dict(frames=total, seen=seen, seen_fraction=seen / total if total else 0.,
                  climb=0., ratio=None, residual=None, trust=0., lifted=False)
    if seen < MIN_TAG_FRAMES:
        return result
    centered = []
    for points in pairs:
        mean_x = sum(x for x, _ in points) / len(points)
        mean_y = sum(y for _, y in points) / len(points)
        centered += [(x - mean_x, y - mean_y) for x, y in points]
        result['climb'] = max(result['climb'], max(x for x, _ in points) - min(x for x, _ in points))
    spread = sum(x * x for x, _ in centered)
    if spread < 1e-6:
        return result
    ratio = sum(x * y for x, y in centered) / spread
    residual = math.sqrt(sum((y - ratio * x) ** 2 for x, y in centered) / len(centered))
    trust = (result['seen_fraction'] * min(1., result['climb'] / min_climb)
             * max(0., 1 - residual / TAG_NOISE_M))
    result.update(ratio=ratio, residual=residual, trust=trust, lifted=ratio >= lifted_ratio)
    return result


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
        self.lift_started = self.verify_started = None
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
        if phase == 'LIFT':
            self.lift_started = time.monotonic()
        if phase == 'VERIFY':
            self.verify_started = time.monotonic()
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
        """VERIFY outcome. Telemetry decides; the tag can only confirm or veto a 'yes'."""
        a = self.args
        if a.verify != 'estimate':
            return a.verify
        beliefs = {}
        for drone, bridge in sorted(self.bridges.items()):
            values = bridge.estimates(self.verify_started)
            beliefs[drone] = telemetry_belief(values)
            print('           %s telemetry: %d estimates -> %s' % (
                drone, len(values), 'none' if beliefs[drone] is None
                else 'P(caught) %.2f' % beliefs[drone]), flush=True)
        if any(belief is None for belief in beliefs.values()):
            return 'land'
        if not all(belief >= a.attach_threshold for belief in beliefs.values()):
            # Neither, only one hook, or unclear: back off (which frees a partial hook) and retry.
            return 'retry'
        tag = assess_tag(dict((drone, bridge.tag_frames(self.lift_started))
                              for drone, bridge in self.bridges.items()),
                         a.tag_min_climb, a.tag_lifted_ratio, a.lift_height - a.tag_fit_band)
        print('           tag %d: seen %d/%d frames, climb %.2f m, ratio %s, trust %.2f' % (
            PAYLOAD_TAG, tag['seen'], tag['frames'], tag['climb'],
            'n/a' if tag['ratio'] is None else '%.2f' % tag['ratio'], tag['trust']), flush=True)
        if tag['ratio'] is None or tag['lifted'] or tag['trust'] < a.tag_trust:
            return 'transit'
        if not a.tag_veto:
            print('           tag says not lifted, but the tag veto is off: delivering', flush=True)
            return 'transit'
        return 'retry'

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
        for drone, (x, y) in sorted(planner.staging().items()):
            off = math.hypot(x - positions[drone][0], y - positions[drone][1])
            print('  %s starts %.2f m from its staging spot (%.2f, %.2f)%s' % (
                drone, off, x, y, '' if off <= .3 else ' -- place drones at their staging spots'),
                flush=True)
        self.run_phases(planner.takeoff())
        for attempt in range(a.attempts):
            self.run_phases(planner.pickup(retry=attempt > 0))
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
    parser.add_argument('--verify', choices=('estimate', 'land', 'transit', 'retry'), default='estimate',
                        help='VERIFY outcome: from the payload estimates (default), or forced for testing')
    parser.add_argument('--attach-threshold', type=float, default=0.6,
                        help='deliver when every drone is at least this sure its hook is caught')
    parser.add_argument('--retry-threshold', type=float, default=0.2,
                        help='"not caught" level reported per drone; anything short of both caught retries')
    # Tag check placeholders until recorded climbs set them.
    parser.add_argument('--tag-lifted-ratio', type=float, default=0.75,
                        help='tag height gain / drone height gain that counts as lifted (default: 0.75)')
    parser.add_argument('--tag-trust', type=float, default=0.6,
                        help='trust (0-1) a non-lifted tag needs to veto delivery (default: 0.6)')
    parser.add_argument('--tag-veto', action='store_true',
                        help='let a trusted non-lifted tag turn delivery into a retry; off until the tag '
                             'thresholds are set from recorded not-lifted and one-hook climbs')
    parser.add_argument('--tag-min-climb', type=float, default=0.1,
                        help='climb (m) the tag must be seen over for full trust (default: 0.1)')
    parser.add_argument('--tag-fit-band', type=float, default=0.15,
                        help='fit only frames within this distance (m) below the lift height (default: 0.15)')
    parser.add_argument('--attempts', type=int, default=3, help='pickup attempts before landing (default: 3)')
    # Geometry defaults are placeholders until the hand sweep test sets them.
    parser.add_argument('--hook-spacing', type=float, default=1.0, help='payload hook spacing in X (m)')
    parser.add_argument('--sweep-spacing', type=float, default=1.0, help='drone spacing during the sweep (m)')
    parser.add_argument('--sweep-height', type=float, default=0.3, help='height during the sweep (m)')
    parser.add_argument('--lift-height', type=float, default=0.9, help='carry height (m)')
    parser.add_argument('--stage-back', type=float, default=0.3, help='start this far -Y of the payload (m)')
    parser.add_argument('--sweep-past', type=float, default=0.15, help='end this far +Y of the payload (m)')
    parser.add_argument('--release-back', type=float, default=0.3, help='back off this far -Y to release (m)')
    parser.add_argument('--speed', type=float, default=0.20, help='staging/transit/back-off speed (m/s)')
    parser.add_argument('--release-speed', type=float, default=0.20, help='release back-off speed (m/s)')
    parser.add_argument('--sweep-speed', type=float, default=0.08, help='sweep/release speed (m/s)')
    args = parser.parse_args(argv)
    for name in ('hook_spacing', 'sweep_spacing', 'sweep_height', 'lift_height',
                 'stage_back', 'sweep_past', 'release_back', 'speed', 'sweep_speed', 'release_speed'):
        value = getattr(args, name)
        if not math.isfinite(value) or value <= 0:
            parser.error('--%s must be finite and positive' % name.replace('_', '-'))
    if max(args.speed, args.sweep_speed, args.release_speed) > 0.25:
        parser.error('speeds above 0.25 m/s exceed what payload_mission.py accepts')
    if not 0.1 <= args.sweep_height < args.lift_height <= 2.0:
        parser.error('heights must satisfy 0.1 <= sweep < lift <= 2.0 m')
    if not 1 <= args.attempts <= 5:
        parser.error('--attempts must be between 1 and 5')
    if not 0 < args.retry_threshold < args.attach_threshold < 1:
        parser.error('thresholds must satisfy 0 < retry < attach < 1')
    if not (0 < args.tag_lifted_ratio and 0 < args.tag_trust <= 1 and 0 < args.tag_min_climb
            and 0 < args.tag_fit_band and all(math.isfinite(v) for v in (
                args.tag_lifted_ratio, args.tag_trust, args.tag_min_climb, args.tag_fit_band))):
        parser.error('tag thresholds must be positive and finite, with --tag-trust at most 1')
    return args


def main():
    args = parse_args()
    bridges = dict((drone, Bridge(rosbridge_url(drone))) for drone in DRONES)
    coordinator = Coordinator(bridges, args)
    try:
        coordinator.run()
    except KeyboardInterrupt:
        coordinator.land('interrupted')
    return 0


if __name__ == '__main__':
    sys.exit(main())
