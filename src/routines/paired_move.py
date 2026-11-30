#!/usr/bin/env python
"""Paired move: take off together, move to a room midpoint D apart along X, land together.

Select both drones and run this once; drone1 leads the plan handshake and
drone2 follows. Start the drones on the same Y, about D apart along X.
"""

import argparse
import math
import os
import sys

import rospy

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from flight import actions  # registers the paired blocks
from flight.coordination import LEADER, Follower, Leader, identity
from flight.drone_controller import Drone


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fly', action='store_true', help='run the flight')
    parser.add_argument('--x', type=float, required=True, help='room midpoint X in meters')
    parser.add_argument('--y', type=float, required=True, help='room midpoint Y in meters')
    parser.add_argument('--d', type=float,
                        help='spacing along X in meters, at least 0.5 (default: payload_geometry.yaml)')
    parser.add_argument('--height', type=float, default=0.5,
                        help='flight height in meters, 0.25-1.0 (default: 0.5)')
    args = parser.parse_args()
    if any(math.isnan(v) or math.isinf(v) for v in (args.x, args.y)):
        parser.error('--x and --y must be finite')
    if args.d is not None and not args.d >= 0.5:
        parser.error('--d must be at least 0.5')
    if math.isnan(args.height) or not 0.25 <= args.height <= 1.0:
        parser.error('--height must be 0.25-1.0 m')
    if not args.fly:
        parser.print_help()
        return

    rospy.init_node('paired_move', disable_signals=True)
    drone = Drone()
    drone.ready()
    try:
        if identity() == LEADER:
            pair = Leader(drone)
            pair.takeoff(args.height)
            pair.move_to(*([args.x, args.y] + ([args.d] if args.d is not None else [])))
            pair.land()
            pair.finish()
        else:
            Follower(drone).run()
    finally:
        drone.finish(hold_xy=True)


if __name__ == '__main__':
    main()
