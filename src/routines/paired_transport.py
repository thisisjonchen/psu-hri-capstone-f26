#!/usr/bin/env python
"""Paired payload transport: lift off, center on the payload, pick it up, find the drop-off, land.

Select both drones and run this once with --fly; drone1 leads the plan handshake and
drone2 follows. Place the drones on the same Y about D apart along X, facing +Y,
with the payload tag ahead of them. Each step's parameters are set below.
"""

import argparse
import os
import sys

import rospy

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from flight import actions  # registers the paired blocks
from flight.coordination import LEADER, Follower, Leader, identity
from flight.drone_controller import Drone

# Between steps
STEP_LEAD_S = 3.0  # notice before each step starts (2-60 s); the drones hover meanwhile
HOLD_PAD_S = 5.0   # slack for proposing the next step before the hold expires

# Step 1: paired lift-off and hover
LIFTOFF_HEIGHT_M = 0.75  # 0.25-1.0 m; tune with the payload's +Y distance for the camera view
PAYLOAD_SEARCH_S = 30.0  # longest hover for either drone's camera to locate the payload tag

# Step 2: center the pair on the payload in X
CENTER_TOLERANCE_M = 0.10  # done when the pair's midpoint is this close to the payload X
CENTER_SPEED = 0.05        # average move speed (m/s); move_to accepts at most 0.06
TRACKED_S = 1.0            # a payload reading this recent counts as still tracked

# Step 3: pick up the payload by flying through it (the hooks sit left and right of the tag)
SWEEP_HEIGHT_M = 0.4   # lower to this height (0.25-1.0 m) so the cord hangs below the hooks
SWEEP_PAST_M = 0.25    # sweep forward (+Y) at least this far past the payload Y
SWEEP_SPEED = 0.05     # average sweep speed (m/s); move_to accepts at most 0.06
CARRY_HEIGHT_M = 0.75  # climb in place to this height (0.25-1.0 m) after the sweep

# Step 4: search forward (+Y) for the drop-off zone tag
SEARCH_HOP_M = 0.25  # forward hop while the drop-off is not seen
SEARCH_SPEED = 0.05  # average hop speed (m/s); move_to accepts at most 0.06


def lift_off_and_hover(pair, drone):
    """Step 1 (LIFTOFF_HEIGHT_M, PAYLOAD_SEARCH_S): take off together, each drone settling
    within 5 cm of the height, then hover until either drone has located the payload tag."""
    pair.takeoff(LIFTOFF_HEIGHT_M, hold_s=PAYLOAD_SEARCH_S + STEP_LEAD_S + HOLD_PAD_S)
    pair.wait_for(lambda: Drone.PAYLOAD_TAG_ID in drone.tags, PAYLOAD_SEARCH_S, 'Payload tag')
    rospy.loginfo('Payload tag at (%.2f, %.2f)', *drone.tag_xy(Drone.PAYLOAD_TAG_ID))


def spacing():
    """Drone spacing D along X for every move."""
    return actions.nominal_separation()


def center_on_payload(pair, drone):
    """Step 2 (CENTER_TOLERANCE_M, CENTER_SPEED, TRACKED_S): move the pair along X, keeping
    its Y, until its midpoint is within the tolerance of the payload X. After each move,
    repeat while the payload is still tracked and off; an untracked payload ends the step
    at the last reading. A move that would leave the anchor outline lands both drones."""
    moved = False
    while True:
        payload = drone.tags[Drone.PAYLOAD_TAG_ID]
        if moved and rospy.get_time() - payload[2] > TRACKED_S:
            rospy.loginfo('Payload not tracked after the move; centered on its last reading')
            return
        (ax, ay), (bx, by) = drone.room_xy(), drone.peer_xy()
        mid_x, mid_y = (ax + bx) / 2, (ay + by) / 2
        offset = payload[0] - mid_x
        if abs(offset) <= CENTER_TOLERANCE_M:
            rospy.loginfo('Centered on the payload: midpoint X %.2f, payload X %.2f', mid_x, payload[0])
            return
        rospy.loginfo('Payload is %.2f m off in X; centering', offset)
        pair.move_to(payload[0], mid_y, spacing(), CENTER_SPEED,
                     lead_s=STEP_LEAD_S, hold_s=STEP_LEAD_S + HOLD_PAD_S)
        moved = True


def pick_up_payload(pair, drone):
    """Step 3 (SWEEP_HEIGHT_M, SWEEP_PAST_M, SWEEP_SPEED, CARRY_HEIGHT_M): lower, fly
    forward through the payload so the cord catches both hooks, stop SWEEP_PAST_M past
    it, then climb in place. The newest payload reading at the start is the ground
    truth for the whole step; later readings keep updating the table but don't move it."""
    x, y = drone.tag_xy(Drone.PAYLOAD_TAG_ID)
    rospy.loginfo('Picking up the payload at (%.2f, %.2f)', x, y)
    timing = dict(lead_s=STEP_LEAD_S, hold_s=STEP_LEAD_S + HOLD_PAD_S)
    pair.move_to_altitude(SWEEP_HEIGHT_M, **timing)
    pair.move_to(x, y + SWEEP_PAST_M, spacing(), SWEEP_SPEED, **timing)
    pair.move_to_altitude(CARRY_HEIGHT_M, **timing)
    # Pickup success is assumed for now. A neural-net check of the pickup goes here:
    # mark the payload attached only if it passes, otherwise handle the failed pickup.
    drone.set_payload_attached()
    rospy.loginfo('Payload marked as picked up')


def search_for_drop_off(pair, drone):
    """Step 4 (SEARCH_HOP_M, SEARCH_SPEED): until either drone has seen the drop-off tag,
    hop forward (+Y) from the pair's midpoint, keeping formation and height. A hop that
    would leave the anchor outline is refused and both drones land."""
    timing = dict(lead_s=STEP_LEAD_S, hold_s=STEP_LEAD_S + HOLD_PAD_S)
    while Drone.DROP_OFF_TAG_ID not in drone.tags:
        (ax, ay), (bx, by) = drone.room_xy(), drone.peer_xy()
        rospy.loginfo('Drop-off not seen; moving forward %.2f m', SEARCH_HOP_M)
        pair.move_to((ax + bx) / 2, (ay + by) / 2 + SEARCH_HOP_M, spacing(), SEARCH_SPEED, **timing)
    rospy.loginfo('Drop-off zone at (%.2f, %.2f)', *drone.tag_xy(Drone.DROP_OFF_TAG_ID))


def land(pair):
    """Step 5: the synchronized paired landing where the search ended."""
    pair.land(lead_s=STEP_LEAD_S, hold_s=HOLD_PAD_S)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fly', action='store_true', help='run the flight')
    if not parser.parse_args().fly:
        parser.print_help()
        return

    rospy.init_node('paired_transport', disable_signals=True)
    drone = Drone()
    drone.ready()
    try:
        if identity() == LEADER:
            pair = Leader(drone)
            lift_off_and_hover(pair, drone)
            center_on_payload(pair, drone)
            pick_up_payload(pair, drone)
            search_for_drop_off(pair, drone)
            land(pair)
            pair.finish()
        else:
            Follower(drone).run()
    finally:
        drone.finish(hold_xy=True)


if __name__ == '__main__':
    main()
