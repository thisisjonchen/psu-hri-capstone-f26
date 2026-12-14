#!/usr/bin/env python
"""Paired move: take off together, move to a room midpoint D apart along X, land together.

Select both drones and run this once; drone1 leads the plan handshake and
drone2 follows. Start the drones side by side along X on the same Y, at least 0.5 m
apart; the leader measures their spacing D at startup and keeps it for the move.
Add --log to record each drone's decisions, coordination and state for debugging
(tools/diagnostics/ROUTINE_LOGS.md).
"""

import argparse
import math
import os
import sys

import rospy

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from flight import actions, run_log  # actions registers the paired blocks
from flight.coordination import LEADER, Follower, Leader, identity
from flight.drone_controller import Drone


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fly', action='store_true', help='run the flight')
    parser.add_argument('--log', action='store_true', help='record a debugging log on each drone')
    parser.add_argument('--x', type=float, required=True, help='room midpoint X in meters')
    parser.add_argument('--y', type=float, required=True, help='room midpoint Y in meters')
    parser.add_argument('--height', type=float, default=0.5,
                        help='flight height in meters (default: 0.5)')
    args = parser.parse_args()
    if any(math.isnan(v) or math.isinf(v) for v in (args.x, args.y)):
        parser.error('--x and --y must be finite')
    if math.isnan(args.height) or math.isinf(args.height) or args.height <= 0:
        parser.error('--height must be finite and positive')
    if not args.fly:
        parser.print_help()
        return

    rospy.init_node('paired_move', disable_signals=True)
    drone = Drone()
    drone.ready()
    log = run_log.start(drone, __file__, globals()) if args.log else None
    try:
        if identity() == LEADER:
            pair = Leader(drone)
            if log is not None:
                log.add_source(pair.snapshot)
            spacing = actions.measure_spacing(drone)
            rospy.loginfo('Drone spacing D = %.3f m', spacing)
            drone.record('spacing', d=spacing)
            pair.takeoff(args.height)
            pair.move_to(args.x, args.y, spacing)
            pair.land()
            pair.finish()
        else:
            follower = Follower(drone)
            if log is not None:
                log.add_source(follower.snapshot)
            follower.run()
    finally:
        try:
            drone.finish(hold_xy=True)
        finally:
            if log is not None:
                log.close()


if __name__ == '__main__':
    main()
