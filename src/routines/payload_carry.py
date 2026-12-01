#!/usr/bin/env python
"""Paired payload carry with visual lift confirmation before horizontal transport.

Run on both drones from the dashboard. Tag 0 must be attached to the payload.
The optional attachment hold is at takeoff height, BEFORE the final climb.
Both drones must observe a lift; otherwise they keep holding for manual recovery.
"""

import argparse
import math
import os
import sys
import time

import rospy

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from flight.drone_controller import Drone
from flight.payload import PayloadMonitor


# Attachment window starts after the synchronized takeoff allowance.
CLIMB_WINDOW_S = 15.0
LAND_MARGIN_S = 6.0


def check_on_time(deadline, phase):
    late = time.time() - deadline
    if late > 0:
        raise RuntimeError('{} finished {:.1f} s late; drones are out of step'.format(phase, late))


def hold_until(drone, deadline, phase):
    check_on_time(deadline, phase)
    drone.hover(deadline - time.time())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fly', action='store_true', help='run the flight')
    parser.add_argument('--height', type=float, default=0.914,
                        help='carry height in meters, 0.25-1.0 (default: 0.914, 3 ft)')
    parser.add_argument('--attach-seconds', type=float, default=0.0,
                        help='minimum hold at takeoff height while the payload is attached; '
                             'time left from a quick takeoff is added. 0 skips the hold '
                             'for a pre-attached payload (default: 0)')
    parser.add_argument('--distance', type=float, default=1.0,
                        help='forward distance in meters; 0 skips the move (default: 1.0)')
    parser.add_argument('--speed', type=float, default=0.05,
                        help='forward speed in m/s; keep below the leader limit of about 0.067 '
                             'so both drones move alike (default: 0.05)')
    args = parser.parse_args()
    values = (args.height, args.attach_seconds, args.distance, args.speed)
    if any(math.isnan(v) or math.isinf(v) for v in values):
        parser.error('arguments must be finite')
    if not 0.25 <= args.height <= 1.0:
        parser.error('--height must be between 0.25 and 1.0 m')
    if args.attach_seconds < 0:
        parser.error('--attach-seconds must not be negative')
    if args.distance != 0 and args.distance <= 0.06:
        parser.error('--distance must be 0 or greater than the 0.06 m arrival tolerance')
    if not 0 < args.speed <= 0.066:
        parser.error('--speed must be positive and at most 0.066 m/s')
    if not args.fly:
        parser.print_help()
        return

    rospy.init_node('payload_carry', disable_signals=True)
    drone = Drone()
    drone.ready()
    payload = PayloadMonitor(drone)
    if args.height < drone.takeoff_height + payload.tracker.settings['min_drone_rise_m']:
        payload.close()
        parser.error('--height must allow at least %.2f m of climb above takeoff height' %
                     payload.tracker.settings['min_drone_rise_m'])
    try:
        drone.takeoff(hold_xy=True)
        if args.attach_seconds:
            deadline = drone.start_at + CLIMB_WINDOW_S
            check_on_time(deadline, 'Climb')
            deadline += args.attach_seconds
            rospy.loginfo('At takeoff height: attach the payload now (%.0f s hold)',
                          deadline - time.time())
            hold_until(drone, deadline, 'Payload hold')
        rospy.loginfo('Climbing to %.3f m; checking visual payload lift', args.height)
        drone.move_to_altitude(args.height)
        if not payload.wait_for_pickup():
            return

        if args.distance:
            move_timeout = args.distance / args.speed + 8.0
            deadline = time.time() + args.distance / args.speed + LAND_MARGIN_S
            rospy.loginfo('Moving forward %.2f m at %.3f m/s', args.distance, args.speed)
            drone.unlock_xy()
            drone.move_forward(args.distance, speed_limit=args.speed, timeout=move_timeout)
            drone.lock_xy()
            hold_until(drone, deadline, 'Forward move')
        rospy.loginfo('Landing')
    finally:
        try:
            payload.lowering()
        finally:
            try:
                drone.finish(hold_xy=True)
            finally:
                payload.close()


if __name__ == '__main__':
    main()
