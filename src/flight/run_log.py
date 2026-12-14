"""--log for routines: one JSON-lines file per drone with the routine's decisions, the
leader/follower coordination and a 10 Hz state snapshot. Compatible with Python 2.7.

Logging never affects flight: a write failure warns once and stops the log. See
tools/diagnostics/ROUTINE_LOGS.md for the format and tools/diagnostics/routine_log.py
for a merged timeline of both drones.
"""
import json
import logging
import math
import os
import subprocess
import sys
import threading
import time
import traceback

import rospy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist, Vector3Stamped
from pidrone_pkg.msg import RC

SNAPSHOT_S = 0.1
FLUSH_S = 1.0  # write buffered lines to the SD card at most this often (close() writes the rest)
# Latest value of each joins the snapshot.
TELEMETRY = {'throttle': ('/pidrone/fly_commands', RC),
             'trim': ('/pidrone/controller/trim', Vector3Stamped),
             'command': ('/pidrone/desired/twist', Twist)}
# Logged as an event whenever a status entry's level or message changes.
STATUS = {'ekf_status': '/pidrone/ekf/status', 'fusion_status': '/pidrone/localization/fusion_status'}


def plain(value):
    """ROS messages, times and containers as JSON values."""
    if hasattr(value, 'to_sec'):
        return value.to_sec()
    if hasattr(value, '__slots__'):
        return dict((name, plain(getattr(value, name))) for name in value.__slots__ if name != 'header')
    if isinstance(value, dict):
        return dict((str(key), plain(item)) for key, item in value.items())
    if isinstance(value, (list, tuple)):
        return [plain(item) for item in value]
    if isinstance(value, float) and (math.isnan(value) or math.isinf(value)):
        return None
    return value


def constants(namespace):
    """Upper-case numeric and text settings of a module or class."""
    return dict((name, value) for name, value in namespace.items()
                if name.isupper() and isinstance(value, (int, float, str)) and not isinstance(value, bool))


class _Handler(logging.Handler):
    def __init__(self, log):
        logging.Handler.__init__(self)
        self.log = log

    def emit(self, record):
        self.log.write('log', level=record.levelname, message=record.getMessage())


class RunLog(object):
    def __init__(self, path):
        self.path = path
        self.lock = threading.Lock()
        self.stream = open(path, 'w')
        self.flushed_at = time.time()
        # Fixed keys: subscriber threads replace values while the snapshot timer reads them.
        self.sources, self.latest, self.status = [], dict.fromkeys(TELEMETRY), {}
        self.subscribers, self.timer = [], None
        self.handler = _Handler(self)

    def write(self, kind, **fields):
        record = dict(fields, t=time.time(), kind=kind)
        try:
            line = json.dumps(plain(record), sort_keys=True)
        except (TypeError, ValueError) as error:
            line = json.dumps({'t': record['t'], 'kind': 'log_error', 'about': kind, 'error': str(error)})
        failure = None
        with self.lock:
            if self.stream is None:
                return
            try:
                self.stream.write(line + '\n')
                if record['t'] - self.flushed_at >= FLUSH_S:
                    self.stream.flush()
                    self.flushed_at = record['t']
            except (IOError, OSError, ValueError) as error:
                self.stream, failure = None, error
        if failure is not None:
            rospy.logwarn('Routine log stopped: %s', failure)

    def add_source(self, source):
        """source() returns a dict merged into every snapshot."""
        self.sources.append(source)

    def start(self, header):
        self.write('header', **header)
        for name, (topic, kind) in TELEMETRY.items():
            self.subscribers.append(rospy.Subscriber(
                topic, kind, lambda msg, name=name: self.latest.__setitem__(name, msg), queue_size=1))
        for name, topic in STATUS.items():
            self.subscribers.append(rospy.Subscriber(
                topic, DiagnosticArray, lambda msg, name=name: self._status(name, msg), queue_size=1))
        logging.getLogger('rosout').addHandler(self.handler)
        self.timer = rospy.Timer(rospy.Duration(SNAPSHOT_S), self._snapshot)

    def _status(self, name, msg):
        summary = [(s.name, s.level, s.message) for s in msg.status]
        if summary != self.status.get(name):
            self.status[name] = summary
            self.write(name, status=msg.status)

    def _snapshot(self, event):
        state = {}
        for source in self.sources:
            try:
                state.update(source())
            except Exception as error:  # a snapshot must never stop the routine
                state['snapshot_error'] = str(error)
        state.update(self.latest)
        self.write('state', **state)

    def close(self):
        """Record the end, with the error that is ending the routine if one is active."""
        if self.timer is not None:
            self.timer.shutdown()
        for subscriber in self.subscribers:
            subscriber.unregister()
        logging.getLogger('rosout').removeHandler(self.handler)
        error = sys.exc_info()[1]
        self.write('end', error=traceback.format_exc() if error is not None else None)
        with self.lock:
            if self.stream is not None:
                self.stream.close()
                self.stream = None


def _revision(package):
    try:
        with open(os.devnull, 'w') as quiet:
            return subprocess.check_output(['git', '-C', package, 'rev-parse', 'HEAD'],
                                           stderr=quiet).decode().strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def start(drone, routine_file, routine_constants):
    """Open the routine's log in <package>/logs, set drone.log and return it; None if the
    file cannot be opened (the routine still flies)."""
    from flight import coordination, settings
    package = os.path.dirname(os.path.dirname(os.path.abspath(routine_file)))
    routine = os.path.splitext(os.path.basename(routine_file))[0]
    own = coordination.identity()
    folder = os.path.join(package, 'logs')
    path = os.path.join(folder, '%s_%s_%s.jsonl' % (time.strftime('%Y%m%d_%H%M%S'), routine, own))
    try:
        if not os.path.isdir(folder):
            os.makedirs(folder)
        log = RunLog(path)
    except (IOError, OSError) as error:
        rospy.logerr('Routine log not started: %s', error)
        return None
    drone.log = log
    log.add_source(drone.snapshot)
    log.start(dict(
        routine=routine, argv=sys.argv[1:], drone=own, revision=_revision(package),
        routine_constants=constants(routine_constants),
        actions=dict((name, constants(vars(type(action)))) for name, action in coordination.ACTIONS.items()),
        handshake=constants(vars(coordination)),
        drone_constants=constants(vars(type(drone))),
        settings=dict(flight=settings.load_flight_settings(), position=settings.load_position_settings(),
                      coordination=settings.load_coordination_settings()),
        altitude_controller=rospy.get_param('/pidrone/altitude/controller', None),
        velocity_controller=rospy.get_param('/pidrone/velocity/controller', None),
        anchors=drone.anchors, ground_height=drone.ground_height, voltage=drone.voltage))
    rospy.loginfo('Routine log: %s', path)
    return log
