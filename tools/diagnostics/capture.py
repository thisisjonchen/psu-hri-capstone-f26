#!/usr/bin/env python3
"""Record drone telemetry and EKF inputs over SSH.

  record     stream topic data to CSV files on the laptop
  ekf        capture integrated IMU, JPEGs, range and published estimates
  telemetry  capture sensor and controller data without images
  analyze    summarize CSV recordings, including legacy optical-flow captures

Usage (from the repository root):
  python3 tools/diagnostics/capture.py record --drone drone1 --seconds 30
  python3 tools/diagnostics/capture.py analyze recordings/capture_<time>
  python3 tools/diagnostics/capture.py ekf --drone drone1 --seconds 30
  python3 tools/diagnostics/capture.py telemetry --drone drone2 --seconds 45

Uses the dashboard's SSH host aliases. Subscribers run in the drone's
pidrone_pkg container.
"""
from __future__ import print_function

import argparse
import base64
import csv
import json
import math
import re
import subprocess
import sys
import threading
import time
import uuid
from collections import Counter

TOPICS = {
    'state': '/pidrone/state',
    'imu': '/pidrone/imu',
    'range': '/pidrone/range',
    'status': '/pidrone/localization/fusion_status',
    'mode': '/pidrone/mode',
    'commands': '/pidrone/fly_commands',
    'battery': '/pidrone/battery',
}


VERTICAL_TRACE_TOPIC = '/pidrone/ekf/vertical_trace'
ROS_TOPICS = (
    '/pidrone/imu', '/pidrone/imu_msp', '/pidrone/imu_integrated', '/pidrone/range',
    '/pidrone/battery',
    '/pidrone/fly_commands', '/pidrone/controller/trim', '/pidrone/mode',
    '/pidrone/payload/estimate', '/pidrone/apriltag/relative', '/pidrone/apriltag/detections',
    '/pidrone/heartbeat/pid_controller',
    '/pidrone/desired/takeoff_height', '/pidrone/desired/pose', '/pidrone/desired/land',
    '/raspicam_node/image/compressed',
    '/raspicam_node/camera_info',
    '/pidrone/state', '/pidrone/ekf/odometry', '/pidrone/localization/odometry',
    VERTICAL_TRACE_TOPIC,
    '/pidrone/ekf/status', '/pidrone/localization/fusion_status',
    '/pidrone/localization/horizontal_velocity_fault',
    '/pidrone/localization/uwb', '/pidrone/ekf/uwb_ranges',
    '/pidrone/routine/path',
    '/rosout_agg',
)
# A recording is complete when it ran its full duration or its routine finished.
COMPLETE_REASONS = ('duration', 'routine_end')
TELEMETRY_TOPICS = tuple(topic for topic in ROS_TOPICS if not topic.startswith('/raspicam_node/'))


class CaptureWriter(object):
    """Write message schemas and payloads under the caller's lock."""
    def __init__(self, stream, metadata, topics=ROS_TOPICS):
        self.stream = stream
        self.sequence = 0
        self.counts = dict((topic, 0) for topic in topics)
        self.schemas = set()
        self.write(dict(kind='session', version=1, topics=topics, metadata=metadata))

    def write(self, record):
        self.stream.write(json.dumps(record, sort_keys=True, allow_nan=False) + '\n')
        self.stream.flush()

    def message(self, topic, type_name, md5sum, definition, payload,
                received_ns, elapsed_ns, header_stamp_ns):
        schema = (type_name, md5sum)
        if schema not in self.schemas:
            self.write(dict(kind='schema', type=type_name, md5sum=md5sum, definition=definition))
            self.schemas.add(schema)
        self.write(dict(kind='message', sequence=self.sequence, topic=topic,
                        type=type_name, md5sum=md5sum, received_ns=received_ns,
                        elapsed_ns=elapsed_ns, header_stamp_ns=header_stamp_ns,
                        payload=base64.b64encode(payload).decode('ascii')))
        self.sequence += 1
        self.counts[topic] = self.counts.get(topic, 0) + 1

    def finish(self, reason):
        self.write(dict(kind='end', reason=reason, messages=self.sequence, counts=self.counts))


# Same match as the dashboard's routine check; [r] keeps pgrep from matching itself.
ROUTINE_PATTERN = '(^|[ /])[r]outines/[A-Za-z0-9_-]+[.]py([[:space:]]|$)'
ROUTINE_START_GRACE_S = 30.0  # The routine must appear this soon after recording starts.
ROUTINE_TAIL_S = 2.0  # Keep recording briefly after it exits, through landing and disarm.


def routine_running():
    # stdout is the recording stream, so discard pgrep's output explicitly.
    process = subprocess.Popen(['pgrep', '-f', ROUTINE_PATTERN], stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    process.communicate()
    return process.returncode == 0


def stream_ros(seconds, images=True, imu_trace=False, vertical_noise_trace=False, until_routine=False,
               max_hz=None):
    """Record for `seconds`; with until_routine, stop earlier once the onboard routine exits.
    With max_hz, keep about max_hz messages per topic and drop the rest before decoding."""
    import rospy
    from roslib.message import get_message_class
    try:
        from time import monotonic
    except ImportError:
        from monotonic import monotonic

    # Reserve stdout for the recording.
    output, sys.stdout = sys.stdout, sys.stderr
    topics = ROS_TOPICS if images else TELEMETRY_TOPICS
    if vertical_noise_trace:
        # This stream includes the active trace and triggers a second EKF projection.
        topics = tuple('/pidrone/ekf/vertical_noise_trace' if topic == VERTICAL_TRACE_TOPIC else topic
                       for topic in topics)
    if imu_trace:
        topics += ('/pidrone/imu_attitude_trace',)
    rospy.init_node('ekf_capture' if images else 'telemetry_capture', anonymous=True,
                   argv=[sys.argv[0], '__log:=/dev/null'], disable_rosout=True, log_level=rospy.WARN)
    metadata = dict(started_ns=rospy.Time.now().to_nsec(),
                    parameters=dict((name, rospy.get_param(name, {})) for name in
                                    ('/ekf_localization', '/fusion', '/cam',
                                     '/pidrone/altitude')),
                    integrated_imu=True,
                    imu_stamp='FC interval clock anchored to host request time; raw MSP stamps are packet receipt',
                    camera_images='Original JPEG images from image/compressed' if images else 'Not recorded',
                    camera_stamp='Driver callback time; exposure time unavailable',
                    order='serialized recorder callbacks; not hardware acquisition order',
                    max_hz=max_hz)
    writer = CaptureWriter(output, metadata, topics)
    lock = threading.Lock()
    state = dict(accepting=True, failed=False)
    classes = {}
    start = monotonic()
    # Per-topic budget of max_hz messages a second: a slot opens every 1/max_hz s, and up to
    # one missed slot carries over, so a jittery topic already near max_hz keeps every message.
    period = 1. / max_hz if max_hz else 0.
    keep_at = {}

    def receive(raw, topic):
        with lock:
            if not state['accepting']:
                return
            if period:
                now = monotonic()
                due = keep_at.get(topic, 0.)
                if now < due:
                    return
                keep_at[topic] = max(due, now - period) + period
            received_ns = rospy.Time.now().to_nsec()
            elapsed_ns = int((monotonic() - start) * 1e9)
            try:
                type_name = raw._connection_header['type']
                md5sum = raw._connection_header['md5sum']
                if type_name not in classes:
                    classes[type_name] = get_message_class(type_name)
                cls = classes[type_name]
                if cls is None or cls._md5sum != md5sum:
                    raise ValueError('message definition unavailable or mismatched: ' + type_name)
                message = cls().deserialize(raw._buff)
                header = getattr(message, 'header', None)
                stamp = header.stamp.to_nsec() if header is not None else None
                writer.message(topic, type_name, md5sum, cls._full_text, raw._buff,
                               received_ns, elapsed_ns, stamp)
            except Exception as error:
                state['failed'] = True
                state['accepting'] = False
                print('Capture failed on %s: %s' % (topic, error), file=sys.stderr)

    subscribers = [rospy.Subscriber(topic, rospy.AnyMsg, receive, callback_args=topic,
                                   queue_size=100, buff_size=2**20) for topic in topics]
    print('Recording sensor callbacks for %g seconds%s' % (
        seconds, ' or until the routine exits' if until_routine else ''), file=sys.stderr)
    waiter = threading.Event()
    routine = dict(seen=False, gone_at=None, checked=0., ended=None)
    try:
        while not rospy.is_shutdown() and not state['failed'] and monotonic() - start < seconds:
            waiter.wait(min(.1, max(0, seconds - (monotonic() - start))))
            now = monotonic()
            if until_routine and now - routine['checked'] >= .5:
                routine['checked'] = now
                if routine_running():
                    routine['seen'], routine['gone_at'] = True, None
                elif routine['seen']:
                    routine['gone_at'] = routine['gone_at'] or now
                    if now - routine['gone_at'] >= ROUTINE_TAIL_S:
                        routine['ended'] = 'routine_end'
                        break
                elif now - start >= ROUTINE_START_GRACE_S:
                    routine['ended'] = 'no_routine'
                    print('No routine started within %g seconds' % ROUTINE_START_GRACE_S, file=sys.stderr)
                    break
    finally:
        with lock:
            state['accepting'] = False
            reason = 'error' if state['failed'] else ('shutdown' if rospy.is_shutdown() else
                                                      routine['ended'] or 'duration')
            state['failed'] = state['failed'] or reason == 'no_routine'
            required = ('/pidrone/imu_integrated', '/pidrone/range')
            required += (('/raspicam_node/image/compressed', '/raspicam_node/camera_info')
                         if images else ('/pidrone/state', '/pidrone/heartbeat/pid_controller'))
            missing = [topic for topic in required
                       if not writer.counts[topic]]
            if reason in COMPLETE_REASONS and missing:
                state['failed'], reason = True, 'missing_data'
                print('Capture missing required data: ' + ', '.join(missing), file=sys.stderr)
            writer.finish(reason)
        for subscriber in subscribers:
            subscriber.unregister()
    return 1 if state['failed'] else 0

def record_ekf(drone, seconds, out_dir, images=True, imu_trace=False, vertical_noise_trace=False,
               until_routine=False, max_hz=None):
    """Stream telemetry to the laptop; buffer full camera captures on the Pi.

    With until_routine, `seconds` is a maximum and recording ends shortly after the
    onboard routine exits.
    """
    if not 0 < seconds <= 3600:
        raise ValueError('seconds must be in (0, 3600]')
    out_dir.mkdir(parents=True)
    with open(__file__, 'rb') as script:
        worker = script.read()
    remote_path = '/tmp/pals-ekf-%s.jsonl' % uuid.uuid4().hex if images else None
    worker_args = '--ros-worker %d' % seconds
    if not images:
        worker_args += ' --telemetry'
    if imu_trace:
        worker_args += ' --imu-trace'
    if vertical_noise_trace:
        worker_args += ' --vertical-noise-trace'
    if until_routine:
        worker_args += ' --until-routine'
    if max_hz:
        worker_args += ' --max-hz %g' % max_hz
    if images:
        command = ("umask 077; docker exec -i pidrone_pkg bash -ic 'exec python -u - %s' > %s; "
                   "pals_status=$?; cat %s || exit $?; exit \"$pals_status\"") % (worker_args, remote_path, remote_path)
        print('Recording images on %s for %d seconds. Download follows. Keep the drone disarmed.' % (drone, seconds))
    else:
        command = "docker exec -i pidrone_pkg bash -ic 'exec python -u - %s'" % worker_args
        print('Recording telemetry from %s for %d seconds directly to the laptop; no images.' % (drone, seconds))
    with (out_dir / 'events.jsonl').open('wb') as output, (out_dir / 'capture.stderr').open('wb') as errors:
        errors.write(('Remote recording: %s:%s\n' % (drone, remote_path) if images
                      else 'Telemetry streamed directly to the laptop.\n').encode())
        errors.flush()
        try:
            result = subprocess.run(['ssh', drone, command], input=worker, stdout=output,
                                    stderr=errors, timeout=seconds + 600)
        except subprocess.TimeoutExpired:
            location = '%s:%s' % (drone, remote_path) if images else str(out_dir / 'events.jsonl')
            raise RuntimeError('Capture timed out; data retained at ' + location)
    if result.returncode:
        raise RuntimeError('Capture failed; see %s.%s' %
                           (out_dir / 'capture.stderr', ' Remote recording: %s:%s' % (drone, remote_path) if images else ''))
    # Keep the remote recording until the local completion marker and counts agree.
    for _ in read_ekf_events(out_dir):
        pass
    if remote_path:
        try:
            cleanup = subprocess.run(['ssh', drone, 'rm -f ' + remote_path],
                                     stderr=subprocess.PIPE, timeout=10)
            cleaned = cleanup.returncode == 0
        except (OSError, subprocess.TimeoutExpired):
            cleaned = False
        if not cleaned:
            print('Saved locally; remote cleanup failed: %s:%s' % (drone, remote_path), file=sys.stderr)
    print('Saved capture to %s' % out_dir)


def read_ekf_events(folder, metadata=None):
    """Read messages in arrival order with their original timestamps.

    Reading through the end also checks that the recording completed.
    """
    session = None
    schemas, counts = {}, Counter()
    sequence, last_elapsed, finished = 0, -1, False
    with (folder / 'events.jsonl').open() as stream:
        for line_number, line in enumerate(stream, 1):
            try:
                record = json.loads(line)
            except ValueError:
                if session is None:  # An interactive login shell can print a preamble.
                    continue
                raise ValueError('Invalid JSON at line %d' % line_number)
            if not isinstance(record, dict):
                raise ValueError('Expected a record at line %d' % line_number)
            kind = record.get('kind')
            if session is None:
                if kind != 'session' or record.get('version') != 1:
                    raise ValueError('Unsupported or missing capture session')
                session = record
                if metadata is not None:
                    metadata.update(record.get('metadata', {}))
                continue
            if finished:
                raise ValueError('Unexpected data after capture completion')
            if kind == 'schema':
                schemas[(record['type'], record['md5sum'])] = record['definition']
            elif kind == 'message':
                if record['sequence'] != sequence:
                    raise ValueError('Missing or reordered event at sequence %d' % sequence)
                for field in ('received_ns', 'elapsed_ns'):
                    if type(record[field]) is not int or record[field] < 0:
                        raise ValueError('Invalid integer timestamp: ' + field)
                stamp = record['header_stamp_ns']
                if stamp is not None and (type(stamp) is not int or stamp < 0):
                    raise ValueError('Invalid header timestamp')
                if record['elapsed_ns'] < last_elapsed:
                    raise ValueError('Recorder monotonic time moved backwards')
                last_elapsed = record['elapsed_ns']
                schema = (record['type'], record['md5sum'])
                if schema not in schemas:
                    raise ValueError('Message has no recorded schema')
                record['definition'] = schemas[schema]
                record['payload'] = base64.b64decode(record['payload'], validate=True)
                counts[record['topic']] += 1
                sequence += 1
                yield record
            elif kind == 'end':
                if record['reason'] not in COMPLETE_REASONS:
                    raise ValueError('Capture ended early: ' + record['reason'])
                if record['messages'] != sequence or any(
                        record['counts'].get(topic, 0) != counts[topic]
                        for topic in set(record['counts']) | set(counts)):
                    raise ValueError('Capture completion counts do not match')
                finished = True
            else:
                raise ValueError('Unknown capture record: %s' % kind)
    if not finished:
        raise ValueError('Incomplete capture: missing completion marker')


class CaptureDecoder(object):
    """Decode recorded messages from their stored schemas (laptop only; needs rosbags)."""
    def __init__(self):
        from rosbags.typesys import Stores, get_typestore, get_types_from_msg
        self.store = get_typestore(Stores.EMPTY)
        self.types_from_msg = get_types_from_msg
        self.schemas = {}

    def decode(self, record):
        name = record['type'].replace('/', '/msg/', 1)
        key = (name, record['md5sum'])
        if key not in self.schemas:
            self.store.register(self.types_from_msg(record['definition'], name))
            if self.store.generate_msgdef(name)[1] != record['md5sum']:
                raise ValueError('Recorded schema MD5 mismatch: ' + name)
            self.schemas[key] = record['definition']
        elif self.schemas[key] != record['definition']:
            raise ValueError('Recorded schema changed without an MD5 change')
        message = self.store.deserialize_ros1(record['payload'], name)
        header = getattr(message, 'header', None)
        if header is not None:
            stamp = header.stamp.sec*10**9 + header.stamp.nanosec
            if stamp != record['header_stamp_ns']:
                raise ValueError('Recorded header disagrees with payload timestamp')
        return message


def record(drone, seconds, out_dir):
    out_dir.mkdir(parents=True)
    processes = []
    for name, topic in TOPICS.items():
        command = "docker exec pidrone_pkg bash -ic 'timeout %d rostopic echo -p %s'" % (seconds + 5, topic)
        stream = open(out_dir / (name + '.csv'), 'w')
        processes.append((name, stream, subprocess.Popen(
            ['ssh', drone, command], stdout=stream, stderr=subprocess.DEVNULL)))
    print('Connecting to %s; start moving when told.' % drone)
    time.sleep(4)
    for count in (3, 2, 1):
        print('  %d...' % count)
        time.sleep(1)
    print('RECORDING for %d s: move the drone now. Note each motion and its distance.' % seconds)
    start = time.time()
    while time.time() - start < seconds:
        time.sleep(1)
        left = seconds - int(time.time() - start)
        if left % 5 == 0 and left:
            print('  %d s left' % left)
    print('Stopping...')
    for name, stream, process in processes:
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            process.terminate()
        stream.close()
        rows = max(0, sum(1 for _ in open(out_dir / (name + '.csv'))) - 1)
        print('  %-7s %6d messages  (%s)' % (name, rows, TOPICS[name]))
    print('Saved to %s\nAnalyze with: python3 tools/diagnostics/capture.py analyze %s' % (out_dir, out_dir))


def load(path):
    """Rows of a `rostopic echo -p` file as dicts, skipping any shell noise before the header."""
    lines = path.read_text(errors='replace').splitlines() if path.exists() else []
    start = next((i for i, line in enumerate(lines) if line.startswith('%time')), None)
    if start is None:
        return []
    return list(csv.DictReader(lines[start:]))


def number(row, *names):
    for name in names:
        try:
            return float(row[name])
        except (KeyError, TypeError, ValueError):
            continue
    return float('nan')


def series(rows, t0, *fields):
    return [(float(r['%time']) / 1e9 - t0,) + tuple(number(r, f) for f in fields) for r in rows]


def rate_report(name, samples):
    if len(samples) < 2:
        return '  %-6s %5d msgs  NO DATA' % (name, len(samples))
    times = [s[0] for s in samples]
    gaps = [b - a for a, b in zip(times, times[1:])]
    return '  %-6s %5d msgs  %5.1f Hz  largest gap %.2f s' % (
        name, len(samples), (len(times) - 1) / (times[-1] - times[0]), max(gaps))


def nearest(samples, t):
    best = min(samples, key=lambda s: abs(s[0] - t)) if samples else None
    return best if best and abs(best[0] - t) < 0.2 else None


def smooth(values, width=5):
    half = width // 2
    return [sum(values[max(0, i - half):i + half + 1]) / len(values[max(0, i - half):i + half + 1])
            for i in range(len(values))]


def correlation(a, b):
    pairs = [(x, y) for x, y in zip(a, b) if not (math.isnan(x) or math.isnan(y))]
    if len(pairs) < 10:
        return float('nan')
    ma, mb = sum(p[0] for p in pairs) / len(pairs), sum(p[1] for p in pairs) / len(pairs)
    sa = math.sqrt(sum((p[0] - ma) ** 2 for p in pairs))
    sb = math.sqrt(sum((p[1] - mb) ** 2 for p in pairs))
    return sum((p[0] - ma) * (p[1] - mb) for p in pairs) / (sa * sb) if sa and sb else float('nan')


def sign_check(flow, imu, axis):
    """Correlate flow-derived acceleration with IMU acceleration on one body axis."""
    if len(flow) < 20 or len(imu) < 20:
        return 'not enough data'
    times = [s[0] for s in flow]
    velocity = smooth([s[axis] for s in flow])
    flow_accel = [(velocity[i + 1] - velocity[i - 1]) / (times[i + 1] - times[i - 1])
                  for i in range(1, len(times) - 1)]
    imu_accel = []
    for t in times[1:-1]:
        sample = nearest(imu, t)
        imu_accel.append(sample[axis] if sample else float('nan'))
    r = correlation(smooth(flow_accel), smooth(imu_accel))
    verdict = ('AGREE' if r > 0.3 else 'OPPOSITE SIGN?' if r < -0.3 else 'unclear (move more, or flow is weak)')
    return 'r = %+.2f  -> %s' % (r, verdict)


def camera_report(folder, t0, imu, flow):
    """Summarize image motion from a legacy encoder-vector capture."""
    rows = load(folder / 'vectors.csv')
    if not rows:
        return
    columns = list(rows[0])
    xs = sorted((c for c in columns if re.match(r'field\.x\d+$', c)), key=lambda c: int(c[7:]))
    ys = sorted((c for c in columns if re.match(r'field\.y\d+$', c)), key=lambda c: int(c[7:]))
    sads = sorted((c for c in columns if re.match(r'field\.sad\d+$', c)), key=lambda c: int(c[9:]))
    count = len(xs)
    if not count or count != len(ys):
        print('Skipping malformed encoder vectors: missing or mismatched X/Y columns.')
        return
    width = int(number(rows[0], 'field.mbx')) if not math.isnan(number(rows[0], 'field.mbx')) else 0
    if not width or count % width:
        width = next((w for w in (16, 21, 15, 20) if count % w == 0), count)
    height = count // width
    frames = []
    for row in rows:
        x = [number(row, c) for c in xs]
        y = [number(row, c) for c in ys]
        sad = [number(row, c) for c in sads]
        if any(math.isnan(v) for v in x + y):
            continue
        frames.append((float(row['%time']) / 1e9 - t0, x, y, sad))
    print('\n== Raw camera motion vectors: %d frames, %d x %d macroblock grid (columns x rows)' % (
        len(frames), width, height))
    print(rate_report('vectors', [(f[0],) for f in frames]))
    if not frames:
        return

    def moving(frame):
        accel = nearest(imu, frame[0])
        return accel is not None and math.hypot(accel[1], accel[2]) > 0.4

    print('\n   time | blocks moving | mean x  mean y (px/frame) | mean |v| | mean sad | flow node x  y')
    end = frames[-1][0]
    t = 0.0
    while t < end:
        window = [f for f in frames if t <= f[0] < t + .5]
        if window:
            nonzero = sum(sum(1 for a, b in zip(f[1], f[2]) if a or b) for f in window) / (count * len(window))
            mx = sum(sum(f[1]) / count for f in window) / len(window)
            my = sum(sum(f[2]) / count for f in window) / len(window)
            mag = sum(sum(math.hypot(a, b) for a, b in zip(f[1], f[2])) / count for f in window) / len(window)
            sad = sum(sum(f[3]) / max(1, len(f[3])) for f in window) / len(window)
            fl = [s for s in flow if t <= s[0] < t + .5]
            fx = sum(s[1] for s in fl) / len(fl) if fl else float('nan')
            fy = sum(s[2] for s in fl) / len(fl) if fl else float('nan')
            print('  %5.1f |     %5.1f%%    | %+6.2f  %+6.2f            |  %5.2f   | %7.0f  | %+6.3f %+6.3f' % (
                t, 100 * nonzero, mx, my, mag, sad, fx, fy))
        t += .5

    active = [f for f in frames if moving(f)] or frames
    print('\n== Image rows while moving (%d frames with IMU motion); row 0 = top of the image' % len(active))
    print('   row | mean |x|  mean |y| | spread from centre (x * side)')
    for r in range(height):
        cells = [(f[1][r * width + c], f[2][r * width + c], c) for f in active for c in range(width)]
        ax = sum(abs(a) for a, _, _ in cells) / len(cells)
        ay = sum(abs(b) for _, b, _ in cells) / len(cells)
        spread = sum(a * (1 if c >= width / 2.0 else -1) for a, _, c in cells) / len(cells)
        print('   %3d |  %6.2f    %6.2f   |  %+6.2f' % (r, ax, ay, spread))


def command_report(data, t0):
    """Roll/pitch/throttle sent to Betaflight while FLYING (commands are only sent then)."""
    commands = series(data.get('commands', []), t0, 'field.roll', 'field.pitch', 'field.throttle')
    if not commands:
        return
    print('\n== Commands to Betaflight while flying (us; 1500 = level)')
    for i, name in ((1, 'roll'), (2, 'pitch'), (3, 'throttle')):
        values = sorted(c[i] for c in commands if not math.isnan(c[i]))
        print('  %-8s mean %7.1f  min %7.1f  max %7.1f  median %7.1f' % (
            name, sum(values) / len(values), values[0], values[-1], values[len(values) // 2]))
    for i, name in ((1, 'roll'), (2, 'pitch')):
        extreme = max(abs(c[i] - 1500) for c in commands)
        pinned = sum(1 for c in commands if abs(c[i] - 1500) >= extreme - 0.5) / len(commands)
        print('  %-8s at its largest lean (%.1f us) %.0f%% of the time' % (name, extreme, 100 * pinned))
    print('  The steady throttle in a level hover approximates altitude.hover_throttle (params/flight.yaml).')
    battery = [b for b in series(data.get('battery', []), t0, 'field.vbat') if not math.isnan(b[1])]
    if battery:
        start, end = commands[0][0], commands[-1][0]
        flying = [b[1] for b in battery if start <= b[0] <= end] or [b[1] for b in battery]
        print('  battery  %.2f V at start of flight, %.2f V lowest, %.2f V at end' % (
            flying[0], min(flying), flying[-1]))


def analyze(folder):
    data = {name: load(folder / (name + '.csv')) for name in TOPICS}
    data['flow'] = load(folder / 'flow.csv')
    starts = [float(rows[0]['%time']) / 1e9 for rows in data.values() if rows]
    if not starts:
        sys.exit('No data in %s' % folder)
    t0 = min(starts)
    flow = series(data['flow'], t0, 'field.twist.linear.x', 'field.twist.linear.y')
    state = series(data['state'], t0, 'field.twist_with_covariance.twist.linear.x',
                   'field.twist_with_covariance.twist.linear.y', 'field.pose_with_covariance.pose.position.z')
    imu = series(data['imu'], t0, 'field.linear_acceleration.x', 'field.linear_acceleration.y',
                 'field.angular_velocity.x', 'field.angular_velocity.y', 'field.angular_velocity.z')
    height = series(data['range'], t0, 'field.range')

    print('== Recorded topic rates')
    for name, samples in (('flow', flow), ('imu', imu), ('range', height), ('state', state)):
        print(rate_report(name, samples))
    modes = Counter(r.get('field.mode', '?') for r in data['mode'])
    print('  modes seen: %s' % (dict(modes) or 'none'))

    ranges = [s[1] for s in height if not math.isnan(s[1])]
    if ranges:
        print('\n== ToF height: min %.3f  median %.3f  max %.3f m' % (
            min(ranges), sorted(ranges)[len(ranges) // 2], max(ranges)))

    print('\n== Velocity over time, 0.5 s bins (body frame: x = right, y = forward, m/s)')
    print('   time  height | flow x  flow y | fused x fused y | gyro z')
    end = max((s[0] for s in flow + state + imu + height), default=0)
    t = 0.0
    while t < end:
        def mean(samples, i):
            values = [s[i] for s in samples if t <= s[0] < t + .5 and not math.isnan(s[i])]
            return sum(values) / len(values) if values else float('nan')
        print('  %5.1f  %6.3f | %+6.2f  %+6.2f | %+6.2f  %+6.2f | %+5.2f' % (
            t, mean(height, 1), mean(flow, 1), mean(flow, 2), mean(state, 1), mean(state, 2), mean(imu, 5)))
        t += .5

    def distance(samples, i):
        total = 0.0
        for a, b in zip(samples, samples[1:]):
            if not (math.isnan(a[i]) or b[0] - a[0] > .2):
                total += a[i] * (b[0] - a[0])
        return total
    print('\n== Net distance (velocity integrated over the recording)')
    if state:
        print('  fused: right %+.2f m, forward %+.2f m' % (distance(state, 1), distance(state, 2)))
    if flow:
        print('  flow : right %+.2f m, forward %+.2f m' % (distance(flow, 1), distance(flow, 2)))
        print('\n== Sign check: flow acceleration vs IMU acceleration (same body axis)')
        print('  x (right)  : %s' % sign_check(flow, imu, 1))
        print('  y (forward): %s' % sign_check(flow, imu, 2))
    camera_report(folder, t0, imu, flow)
    command_report(data, t0)

    # Some diagnostic values contain commas ([x, y]), so read key,value pairs from the raw text.
    results, sources = Counter(), Counter()
    path = folder / 'status.csv'
    for line in (path.read_text(errors='replace').splitlines() if path.exists() else []):
        for key, counter in (('last_velocity_result', results), ('velocity_source', sources)):
            match = re.search(r',%s,([^,]*)' % key, line)
            if match:
                counter[match.group(1)] += 1
    if results:
        print('\n== Fusion results (how often each message appeared)')
        for name, counter in (('velocity source', sources), ('last velocity result', results)):
            for value, count in counter.most_common():
                print('  %-22s %5d  %s' % (name, count, value))


def main():
    from pathlib import Path  # Laptop CLI only.

    recordings = Path(__file__).resolve().parents[2] / 'recordings'
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='command', required=True)
    rec = sub.add_parser('record', help='record while moving the drone by hand')
    rec.add_argument('--drone', required=True, choices=('drone1', 'drone2'))
    rec.add_argument('--seconds', type=int, default=30)
    rec.add_argument('--out', type=Path, help='output folder (default: recordings/capture_<time>)')
    ana = sub.add_parser('analyze', help='summarize a recording')
    ana.add_argument('folder', type=Path)
    for name, help_text in (('ekf', 'capture IMU, images and other EKF inputs while disarmed'),
                            ('telemetry', 'capture sensors and controller data without images or drone-side data files')):
        capture = sub.add_parser(name, help=help_text)
        capture.add_argument('--drone', required=True, choices=('drone1', 'drone2'))
        capture.add_argument('--seconds', type=int, default=30)
        capture.add_argument('--out', type=Path, help='output folder (default: recordings/capture_%s_<time>)' % name)
        capture.add_argument('--imu-trace', action='store_true', help='also record high-rate flight controller attitude diagnostics')
        capture.add_argument('--vertical-noise-trace', action='store_true',
                             help='record the vertical trace with a second noise projection')
    args = parser.parse_args()
    if args.command == 'record':
        record(args.drone, args.seconds, args.out or recordings / ('capture_' + time.strftime('%Y%m%d_%H%M%S')))
    elif args.command in ('ekf', 'telemetry'):
        record_ekf(args.drone, args.seconds,
                   args.out or recordings / ('capture_' + args.command + '_' + time.strftime('%Y%m%d_%H%M%S')),
                   images=args.command == 'ekf', imu_trace=args.imu_trace,
                   vertical_noise_trace=args.vertical_noise_trace)
    else:
        analyze(args.folder)


if __name__ == '__main__':
    # SSH feeds this file to the onboard interpreter on stdin.
    if sys.argv[1:2] == ['--ros-worker']:
        duration = float(sys.argv[2])
        if not 0 < duration <= 3600:
            sys.exit('seconds must be in (0, 3600]')
        sys.exit(stream_ros(duration, images='--telemetry' not in sys.argv[3:],
                            imu_trace='--imu-trace' in sys.argv[3:],
                            vertical_noise_trace='--vertical-noise-trace' in sys.argv[3:],
                            until_routine='--until-routine' in sys.argv[3:],
                            max_hz=(float(sys.argv[sys.argv.index('--max-hz') + 1])
                                    if '--max-hz' in sys.argv[3:] else None)))
    main()
