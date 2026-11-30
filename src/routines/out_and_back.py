#!/usr/bin/env python
"""Fly 1 m along map +Y, dip, climb, return to Home, and land.

Run from the dashboard with both drones connected, side by side and facing map +Y.
"""

import argparse
import os
import sys

import rospy
from nav_msgs.msg import Path
from pidrone_pkg.msg import FlightReadiness, PeerState

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from flight.drone_controller import Drone
from flight.room_course import room_path, surveyed_outline
from flight.routine_sync import RoutineSync
from flight.settings import coordination_identities, load_coordination_settings
from localization import finite, monotonic, stamp_fresh
from localization.fusion import inside_outline


DISTANCE_M = 1.0
CRUISE_HEIGHT_M = 0.75
LOW_HEIGHT_M = 0.30
TRANSIT_SPEED_M_S = 0.06
MAX_START_Y_OFFSET_M = 0.15
TRANSIT_TIMEOUT_S = 23.0
HEIGHT_TIMEOUT_S = 12.0
PREFLIGHT_WAIT_S = 8.0
STAGES = ('preflight', 'takeoff', 'outbound', 'dip', 'climb', 'return')


def wait_for_preflight(local_timeout, peer_timeout):
    reports = {}
    subscribers = []
    deadline = monotonic() + PREFLIGHT_WAIT_S
    reason = 'Waiting for local preflight'

    def receive(message, key):
        reports[key] = message

    try:
        for key, message_type in (('preflight', FlightReadiness), ('peer_preview', PeerState)):
            subscribers.append(rospy.Subscriber('/pidrone/coordination/' + key, message_type,
                                                receive, callback_args=key, queue_size=1))
        while monotonic() < deadline and not rospy.is_shutdown():
            now = rospy.get_time()
            readiness, peer = reports.get('preflight'), reports.get('peer_preview')
            if readiness is None or not stamp_fresh(readiness.header.stamp.to_sec(), now, local_timeout):
                reason = 'Waiting for fresh local preflight'
            elif not readiness.ready or readiness.mode != 'DISARMED':
                raise RuntimeError('Both drones must report fresh preflight readiness: ' + readiness.reason)
            elif peer is None:
                reason = 'Waiting for peer position from the dashboard relay'
            elif not stamp_fresh(peer.header.stamp.to_sec(), now, peer_timeout):
                reason = 'No fresh peer position (latest age {:.2f} s, limit {:.2f} s)'.format(
                    now - peer.header.stamp.to_sec(), peer_timeout)
            else:
                return peer
            rospy.sleep(.05)
        raise RuntimeError(reason)
    finally:
        for subscriber in subscribers:
            subscriber.unregister()


def paired_route(drone, frame, outline, config, timing):
    peer = wait_for_preflight(timing['state_timeout_s'], timing['preflight_peer_timeout_s'])
    x, y, own_frame = drone.room_position()
    if own_frame != frame or peer.header.frame_id != frame:
        raise RuntimeError('The drones must use the same room frame')
    if peer.drone_id != config.get('peer_id') or peer.recipient_id != config.get('drone_id'):
        raise RuntimeError('Peer position has the wrong drone identities')
    other = peer.pose.pose.position
    if (not (finite(other.x) and finite(other.y)) or abs(other.x - x) < float(config['min_distance'])
            or abs(other.y - y) > MAX_START_Y_OFFSET_M):
        raise RuntimeError('Start both drones side by side, with separation along map X')
    locations = ((x, y), (x, y + DISTANCE_M), (other.x, other.y), (other.x, other.y + DISTANCE_M))
    if any(not inside_outline(point, outline) for point in locations):
        raise RuntimeError('Both 1 m lanes must fit inside the surveyed anchors')
    return (x, y, frame), (x, y + DISTANCE_M, frame)


def move_along_lane(drone, target, sync, phase):
    x, y, frame = target
    rospy.loginfo('%s to %.2f, %.2f in %s', phase, *target)
    drone.unlock_xy()
    drone.move_to(x, y, frame, speed_limit=TRANSIT_SPEED_M_S, timeout=TRANSIT_TIMEOUT_S, check=sync.check)
    drone.lock_xy(room_target=target)


def change_height(drone, height, sync, stage):
    deadline = monotonic() + HEIGHT_TIMEOUT_S

    def check():
        sync.check()
        if monotonic() >= deadline:
            raise RuntimeError('Paired {} did not settle in time'.format(stage))

    rospy.loginfo('%s to %.2f m', stage.capitalize(), height)
    drone.move_to_altitude(height, check=check)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fly', action='store_true', help='run the paired flight')
    parser.add_argument('--run-id', help=argparse.SUPPRESS)
    args = parser.parse_args()
    if not args.fly:
        parser.print_help()
        return
    if not args.run_id:
        parser.error('Start this routine on both drones from the dashboard')

    rospy.init_node('out_and_back', disable_signals=True)
    drone = Drone()
    drone.ready()
    _, _, frame = drone.room_position()
    outline = surveyed_outline(frame)
    timing = load_coordination_settings()
    config = dict(timing)
    config.update(rospy.get_param('/pidrone/coordination', {}))
    if 'drone_id' not in config or 'peer_id' not in config:
        config.update(coordination_identities(os.environ.get('ROS_MASTER_URI', '')))
    # Both routines check their lanes before declaring readiness to the dashboard.
    paired_route(drone, frame, outline, config, timing)
    sync = RoutineSync(args.run_id, STAGES, timing)
    route, paths = [], []
    path_pub = rospy.Publisher('/pidrone/routine/path', Path, queue_size=1, latch=True)

    def before_arm():
        home, far = paired_route(drone, frame, outline, config, timing)
        route[:] = home, far
        points = ((home, drone.ground_height), (home, CRUISE_HEIGHT_M), (far, CRUISE_HEIGHT_M),
                  (far, LOW_HEIGHT_M), (far, CRUISE_HEIGHT_M), (home, CRUISE_HEIGHT_M),
                  (home, drone.ground_height))
        paths.append(room_path(frame, ((target[0], target[1], height) for target, height in points)))
        sync.arrive('preflight')

    def check_takeoff():
        mode = drone.mode
        if mode == 'FLYING':
            sync.check()
        else:
            sync.wait_for_heartbeat()
            if drone.mode != mode:
                raise RuntimeError('Flight mode changed while waiting for the peer heartbeat')

    def publish_path(_event):
        if paths and drone.mode in ('ARMED', 'FLYING'):
            try:
                path_pub.publish(paths[0])
            except rospy.ROSException as error:
                rospy.logwarn_throttle(5, 'Could not publish paired route: %s', error)

    timer = rospy.Timer(rospy.Duration(1.0), publish_path)
    try:
        drone.takeoff(hold_xy=True, height=CRUISE_HEIGHT_M, before_arm=before_arm, check=check_takeoff)
        home, far = route
        drone.lock_xy(room_target=home)
        sync.arrive('takeoff', drone.hover)
        move_along_lane(drone, far, sync, 'Outbound leg')
        sync.arrive('outbound', drone.hover)
        for height, stage in ((LOW_HEIGHT_M, 'dip'), (CRUISE_HEIGHT_M, 'climb')):
            change_height(drone, height, sync, stage)
            sync.arrive(stage, drone.hover)
        move_along_lane(drone, home, sync, 'Return leg')
        sync.arrive('return', drone.hover)
    except Exception:
        sync.abort()
        raise
    finally:
        try:
            if drone.mode != 'DISARMED':
                drone.finish(hold_xy=True)
        finally:
            timer.shutdown()
            sync.close()


if __name__ == '__main__':
    main()
