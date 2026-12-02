#!/usr/bin/env python
"""Paired payload transport: lift off, center on the payload, pick it up, find the drop-off,
set the payload down on it.

Select both drones and run this once with --fly; drone1 leads the plan handshake and
drone2 follows. Place the drones side by side along X on the same Y, facing +Y, with the
payload tag ahead of them; for a pickup, place them the hook spacing (0.762 m) apart. The
leader measures their spacing D at startup and keeps it for every move. Each step's
parameters are set below.

To test without the real payload or drop-off, add --sim-payload X Y and/or
--sim-drop-off X Y (room meters); the leader then acts as if it sees those tags.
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

# Steps 4-5: find the drop-off zone tag, then set the payload down on it
SEARCH_HOP_M = 0.25  # forward hop while the drop-off is not seen
CARRY_SPEED = 0.05   # average speed carrying the payload (m/s); move_to accepts at most 0.06

# Testing without a payload or drop-off: --sim-payload X Y and --sim-drop-off X Y
SIM_VIEW_M = 0.6  # a simulated tag counts as seen while this close to the pair's midpoint (m)


def simulate_tags(drone, simulated):
    """Leader only: 10 Hz, report each simulated tag {id: (x, y)} as a fresh sighting while it
    is within SIM_VIEW_M of the pair's midpoint, as the camera would. The payload stops being
    reported once attached, so it follows the pair as usual. Real sightings still merge."""
    def look(event):
        try:
            (ax, ay), (bx, by) = drone.room_xy(), drone.peer_xy()
        except RuntimeError as error:
            rospy.logwarn_throttle(5, 'Simulated tags paused: %s', error)
            return
        for tag_id, (x, y) in simulated.items():
            if tag_id == Drone.PAYLOAD_TAG_ID and drone.payload_attached:
                continue
            if math.hypot(x - (ax + bx) / 2, y - (ay + by) / 2) <= SIM_VIEW_M:
                drone.set_tag(tag_id, x, y)
    return rospy.Timer(rospy.Duration(0.1), look)


def finite_xy(text):
    value = float(text)
    if math.isnan(value) or math.isinf(value):
        raise argparse.ArgumentTypeError('must be finite')
    return value


def lift_off_and_hover(pair, drone):
    """Step 1 (LIFTOFF_HEIGHT_M, PAYLOAD_SEARCH_S): take off together, each drone settling
    within 5 cm of the height, then hover until either drone has located the payload tag."""
    pair.takeoff(LIFTOFF_HEIGHT_M, hold_s=PAYLOAD_SEARCH_S + STEP_LEAD_S + HOLD_PAD_S)
    pair.wait_for(lambda: Drone.PAYLOAD_TAG_ID in drone.tags, PAYLOAD_SEARCH_S, 'Payload tag')
    rospy.loginfo('Payload tag at (%.2f, %.2f)', *drone.tag_xy(Drone.PAYLOAD_TAG_ID))


def center_on_payload(pair, drone, spacing):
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
        pair.move_to(payload[0], mid_y, spacing, CENTER_SPEED,
                     lead_s=STEP_LEAD_S, hold_s=STEP_LEAD_S + HOLD_PAD_S)
        moved = True


def pick_up_payload(pair, drone, spacing):
    """Step 3 (SWEEP_HEIGHT_M, SWEEP_PAST_M, SWEEP_SPEED, CARRY_HEIGHT_M): lower, fly
    forward through the payload so the cord catches both hooks, stop SWEEP_PAST_M past
    it, then climb in place. The newest payload reading at the start is the ground
    truth for the whole step; later readings keep updating the table but don't move it."""
    x, y = drone.tag_xy(Drone.PAYLOAD_TAG_ID)
    rospy.loginfo('Picking up the payload at (%.2f, %.2f)', x, y)
    timing = dict(lead_s=STEP_LEAD_S, hold_s=STEP_LEAD_S + HOLD_PAD_S)
    pair.move_to_altitude(SWEEP_HEIGHT_M, **timing)
    pair.move_to(x, y + SWEEP_PAST_M, spacing, SWEEP_SPEED, **timing)
    pair.move_to_altitude(CARRY_HEIGHT_M, **timing)
    # Pickup success is assumed for now. A neural-net check of the pickup goes here:
    # mark the payload attached only if it passes, otherwise handle the failed pickup.
    drone.set_payload_attached()
    rospy.loginfo('Payload marked as picked up')


def search_for_drop_off(pair, drone, spacing):
    """Step 4 (SEARCH_HOP_M, CARRY_SPEED): done if either drone has already located the
    drop-off tag. Otherwise move the pair's midpoint to the center of the anchor outline,
    then hop forward (+Y) from the pair's midpoint until either drone sees the tag, keeping
    formation and height. A hop that would leave the anchor outline is refused and both land."""
    if Drone.DROP_OFF_TAG_ID in drone.tags:
        rospy.loginfo('Drop-off zone already located at (%.2f, %.2f)', *drone.tag_xy(Drone.DROP_OFF_TAG_ID))
        return
    timing = dict(lead_s=STEP_LEAD_S, hold_s=STEP_LEAD_S + HOLD_PAD_S)
    x, y = drone.room_center()
    rospy.loginfo('Drop-off not located; moving to the room center (%.2f, %.2f)', x, y)
    pair.move_to(x, y, spacing, CARRY_SPEED, **timing)
    while Drone.DROP_OFF_TAG_ID not in drone.tags:
        (ax, ay), (bx, by) = drone.room_xy(), drone.peer_xy()
        rospy.loginfo('Drop-off not seen; moving forward %.2f m', SEARCH_HOP_M)
        pair.move_to((ax + bx) / 2, (ay + by) / 2 + SEARCH_HOP_M, spacing, CARRY_SPEED, **timing)
    rospy.loginfo('Drop-off zone at (%.2f, %.2f)', *drone.tag_xy(Drone.DROP_OFF_TAG_ID))


def deliver_to_drop_off(pair, drone, spacing):
    """Step 5 (CARRY_SPEED): fly the pair's midpoint, under which the payload hangs, halfway
    to the drop-off tag and look for a fresher reading; then fly over the fresher reading, or
    the original one if none arrived, and land so the payload rests on the marker. The tag
    table keeps the location once the tag is out of view or covered."""
    timing = dict(lead_s=STEP_LEAD_S, hold_s=STEP_LEAD_S + HOLD_PAD_S)
    x, y, observed = drone.tags[Drone.DROP_OFF_TAG_ID]
    (ax, ay), (bx, by) = drone.room_xy(), drone.peer_xy()
    rospy.loginfo('Delivering to the drop-off at (%.2f, %.2f); halfway first', x, y)
    pair.move_to(((ax + bx) / 2 + x) / 2, ((ay + by) / 2 + y) / 2, spacing, CARRY_SPEED, **timing)
    newest = drone.tags[Drone.DROP_OFF_TAG_ID]
    if newest[2] > observed:
        x, y = newest[:2]
        rospy.loginfo('Fresher drop-off reading at (%.2f, %.2f)', x, y)
    else:
        rospy.loginfo('No fresher drop-off reading; using the original')
    pair.move_to(x, y, spacing, CARRY_SPEED, **timing)
    pair.land(lead_s=STEP_LEAD_S, hold_s=HOLD_PAD_S)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fly', action='store_true', help='run the flight')
    for name, what in (('payload', 'payload'), ('drop-off', 'drop-off zone')):
        parser.add_argument('--sim-' + name, nargs=2, type=finite_xy, metavar=('X', 'Y'),
                            help='test without a %s: act as if its tag is at room X Y' % what)
    args = parser.parse_args()
    if not args.fly:
        parser.print_help()
        return
    simulated = {tag_id: tuple(xy) for tag_id, xy in ((Drone.PAYLOAD_TAG_ID, args.sim_payload),
                                                       (Drone.DROP_OFF_TAG_ID, args.sim_drop_off)) if xy}

    rospy.init_node('paired_transport', disable_signals=True)
    drone = Drone()
    drone.ready()
    try:
        if identity() == LEADER:
            pair = Leader(drone)
            spacing = actions.measure_spacing(drone)
            rospy.loginfo('Drone spacing D = %.3f m', spacing)
            if simulated:
                rospy.logwarn('Simulated tags (id: x, y): %s', simulated)
                simulate_tags(drone, simulated)
            lift_off_and_hover(pair, drone)
            center_on_payload(pair, drone, spacing)
            pick_up_payload(pair, drone, spacing)
            search_for_drop_off(pair, drone, spacing)
            deliver_to_drop_off(pair, drone, spacing)
            pair.finish()
        else:
            Follower(drone).run()
    finally:
        drone.finish(hold_xy=True)


if __name__ == '__main__':
    main()
