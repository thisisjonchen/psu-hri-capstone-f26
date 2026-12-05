#!/usr/bin/env python
"""Autonomous payload pickup and delivery, phased by the laptop mission coordinator.

Start tools/mission/coordinator.py first, then run this on both drones from the
dashboard. After the synchronized takeoff, the drone runs each phase the coordinator
sends on /pidrone/mission/command. The coordinator advances phases on time limits:
a phase still running when the next one arrives is stopped and the new one starts.
Between phases the drone holds its local X/Y position. If the coordinator is silent
for --link-timeout seconds, the drone lands. Be ready to disarm both drones.
"""

import argparse
import json
import math
import os
import sys
import threading

import rospy
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from flight.drone_controller import Drone
from flight.settings import coordination_identities
from localization import monotonic


ACTIONS = ('HOLD', 'ALTITUDE', 'MOVE', 'LAND')
MAX_SPEED_M_S = 0.15
MAX_HEIGHT_M = 2.0


class PhaseChanged(Exception):
    """The coordinator started another phase."""


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and not (
        math.isnan(value) or math.isinf(value))


def parse_command(data, drone_id):
    """Validate one coordinator command (JSON text); raise ValueError if unusable."""
    command = json.loads(data)
    if not isinstance(command, dict):
        raise ValueError('command must be an object')
    if command.get('drone') != drone_id:
        raise ValueError('command is for %r, not %r' % (command.get('drone'), drone_id))
    if command.get('action') not in ACTIONS:
        raise ValueError('unknown action %r' % command.get('action'))
    seq = command.get('seq')
    if not isinstance(command.get('mission'), type(u'')) or not command['mission'] or \
            not isinstance(seq, int) or isinstance(seq, bool) or seq < 0:
        raise ValueError('mission and sequence number required')
    window = command.get('window_s')
    if not _finite(window) or not 0 < window <= 600:
        raise ValueError('window_s must be in (0, 600] seconds')
    if command['action'] == 'ALTITUDE' and not (_finite(command.get('z'))
                                                and 0 < command['z'] <= MAX_HEIGHT_M):
        raise ValueError('altitude must be in (0, %.1f] m' % MAX_HEIGHT_M)
    if command['action'] == 'MOVE':
        if not all(_finite(command.get(key)) for key in ('x', 'y', 'speed')):
            raise ValueError('move requires finite x, y and speed')
        if not 0 < command['speed'] <= MAX_SPEED_M_S:
            raise ValueError('speed must be in (0, %.2f] m/s' % MAX_SPEED_M_S)
        if not isinstance(command.get('frame'), type(u'')) or not command['frame']:
            raise ValueError('move requires a frame')
    return command


class MissionLink(object):
    """Latest command from the coordinator; status reports are informational only."""

    def __init__(self, drone_id):
        self.drone_id = drone_id
        self.lock = threading.Lock()
        self.command = self.received = None
        self.status_pub = rospy.Publisher('/pidrone/mission/status', String, queue_size=1)
        rospy.Subscriber('/pidrone/mission/command', String, self.callback, queue_size=1)

    def callback(self, msg):
        try:
            command = parse_command(msg.data, self.drone_id)
        except (ValueError, TypeError) as error:
            rospy.logwarn_throttle(1, 'Ignoring mission command: %s' % error)
            return
        with self.lock:
            current = self.command
            if current is not None and command['mission'] != current['mission']:
                # A restarted coordinator must not take over a mission in progress.
                rospy.logwarn_throttle(1, 'Ignoring command from another mission')
                return
            if current is not None and command['seq'] < current['seq']:
                return
            self.command, self.received = command, monotonic()

    def latest(self):
        with self.lock:
            age = None if self.received is None else monotonic() - self.received
            return self.command, age

    def report(self, command, state):
        self.status_pub.publish(String(data=json.dumps(dict(
            drone=self.drone_id, mission=command['mission'], seq=command['seq'],
            phase=command.get('phase', ''), state=state))))


def run_phase(drone, link, command, link_timeout):
    """Run one action; return True if it finished, False if it ended at its limit."""
    def check():
        latest, age = link.latest()
        if latest is None or latest['seq'] != command['seq']:
            raise PhaseChanged()
        if age > link_timeout:
            raise RuntimeError('Mission coordinator silent for %.1f s' % age)

    action, window = command['action'], command['window_s']
    if action == 'ALTITUDE':
        return drone.move_to_altitude(command['z'], check=check, timeout=window, strict=False)
    if action == 'MOVE':
        drone.unlock_xy()
        try:
            return drone.move_to(command['x'], command['y'], command['frame'],
                                 speed_limit=command['speed'], timeout=window,
                                 check=check, strict=False)
        finally:
            drone.lock_xy()
    return True


def follow(drone, link, link_timeout):
    """Run coordinator phases until it sends LAND or goes silent."""
    seq = None
    while True:
        command, age = link.latest()
        if command is None or age > link_timeout:
            raise RuntimeError('Mission coordinator silent; landing')
        if command['seq'] == seq:
            drone.hover(0.1)
            continue
        seq = command['seq']
        if command['action'] == 'LAND':
            link.report(command, 'landing')
            rospy.loginfo('Mission phase %s: landing', command.get('phase'))
            return
        rospy.loginfo('Mission phase %s: %s', command.get('phase'), command['action'])
        link.report(command, 'running')
        try:
            state = 'done' if run_phase(drone, link, command, link_timeout) else 'time_limit'
        except PhaseChanged:
            state = 'preempted'
        link.report(command, state)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fly', action='store_true', help='run the flight')
    parser.add_argument('--link-timeout', type=float, default=3.0,
                        help='land after this many seconds without coordinator commands (default: 3)')
    parser.add_argument('--min-start-v', type=float, default=16.3,
                        help='refuse to take off below this battery voltage; a full pack lasts only '
                             'about 65-70 s of loaded flight (default: 16.3)')
    args = parser.parse_args()
    if math.isnan(args.link_timeout) or not 0.5 <= args.link_timeout <= 10:
        parser.error('--link-timeout must be between 0.5 and 10 seconds')
    if math.isnan(args.min_start_v) or not 14.0 <= args.min_start_v <= 17.0:
        parser.error('--min-start-v must be between 14.0 and 17.0 V')
    if not args.fly:
        parser.print_help()
        return

    rospy.init_node('payload_mission', disable_signals=True)
    # Same identity rule as out_and_back: an explicit parameter, else ROS_MASTER_URI.
    drone_id = (rospy.get_param('/pidrone/coordination', {}) or {}).get('drone_id')
    if not drone_id:
        drone_id = coordination_identities(os.environ.get('ROS_MASTER_URI', ''))['drone_id']
    link = MissionLink(drone_id)
    drone = Drone()
    drone.ready()
    if drone.voltage < args.min_start_v:
        raise RuntimeError('Battery %.1f V is below %.1f V: put in a full pack before a mission' % (
            drone.voltage, args.min_start_v))
    command, age = link.latest()
    if command is None or age > args.link_timeout:
        raise RuntimeError('No mission coordinator commands; start tools/mission/coordinator.py first')
    try:
        drone.takeoff(hold_xy=True)
        follow(drone, link, args.link_timeout)
    finally:
        drone.finish(hold_xy=True)


if __name__ == '__main__':
    main()
