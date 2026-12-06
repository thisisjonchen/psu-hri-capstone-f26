#!/usr/bin/env python
"""Land now, holding X/Y, and disarm at touchdown. The dashboard's emergency land
runs this when no routine is running; a running routine is interrupted instead."""

import os
import sys
import time

import rospy
from std_msgs.msg import Float32

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from flight.drone_controller import Drone


def main():
    rospy.init_node('land_routine', disable_signals=True)
    drone = Drone()
    # The PID publishes, latched, the floor height it saw when this flight took off.
    drone.ground_height = rospy.wait_for_message('/pidrone/ground_height', Float32, timeout=2.0).data
    deadline = time.time() + 2.0
    while True:
        try:
            drone._check_sensors()
            break
        except RuntimeError:
            if time.time() > deadline:
                raise
            rospy.sleep(0.05)
    if drone.mode == 'FLYING':
        try:
            drone.lock_xy()
        except RuntimeError as error:
            rospy.logwarn('Landing without X/Y hold: %s', error)
    drone.finish(hold_xy=True)


if __name__ == '__main__':
    main()
