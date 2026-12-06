#!/usr/bin/env python
"""Paired payload transport: lift off, center on the payload, pick it up, find the drop-off,
set the payload down on it.

Select both drones and run this once with --fly; drone1 leads the plan handshake and
drone2 follows. Place the drones side by side along X on the same Y, facing +Y, with the
payload tag ahead of them; for a pickup, place them the hook spacing (0.762 m) apart. The
leader measures their spacing D at startup and keeps it for every move. Each step's
parameters are set below.

To test without the real payload or drop-off, add --sim-payload X Y and/or
--sim-drop-off X Y (room meters); the leader then acts as if it sees those tags from
takeoff, wherever they are, so a simulated drop-off skips the step 4 search.
Add --log to record each drone's decisions, coordination and state for debugging
(tools/diagnostics/ROUTINE_LOGS.md).
"""

import argparse
import math
import os
import sys

import json

import rospy
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from flight import actions, run_log  # actions registers the paired blocks
from flight.coordination import LEADER, Follower, Leader, identity
from flight.drone_controller import Drone
from flight.room_course import RoutinePath

# Between steps
STEP_LEAD_S = 2.0  # notice before each step starts (1-60 s); the drones hover meanwhile
HOLD_PAD_S = 15.0  # slack for proposing the next step before the hold expires

# Step 1: paired lift-off and hover
LIFTOFF_HEIGHT_M = 1.25  # tune with the payload's +Y distance for the camera view
PAYLOAD_SEARCH_S = 60.0  # longest hover for either drone's camera to locate the payload tag

# Step 2: center the pair on the payload in X
CENTER_TOLERANCE_M = 0.10  # done when the pair's midpoint is this close to the payload X
CENTER_SPEED = 0.20        # move speed cap (m/s), as ai-int's moves; move_to accepts at most 0.25
TRACKED_S = 1.0            # a payload reading this recent counts as still tracked

# Step 3: pick up the payload by flying through it (the hooks sit left and right of the tag)
SWEEP_HEIGHT_M = 1.0   # lower to this height so the cord hangs below the hooks
SWEEP_PAST_M = 0.25    # sweep forward (+Y) at least this far past the payload Y
SWEEP_SPEED = 0.20     # sweep speed (m/s), as ai-int's moves; at most 0.25
CARRY_HEIGHT_M = 1.25  # climb in place to this height after the sweep
PICKUP_VERTICAL_SPEED = 0.15  # lower and climb rate (m/s), constant; at most 0.2
PICKUP_PAUSE_S = 2.0   # settle after lowering, after the sweep and after the climb

# Steps 4-5: find the drop-off zone tag, then set the payload down on it
SEARCH_HOP_M = 0.25  # forward hop while the drop-off is not seen
REVEAL_DROP_OFF_M = 1.0  # dashboard shows an unseen simulated drop-off once the pair's midpoint is this close
CARRY_SPEED = 0.20   # speed cap carrying the payload (m/s), as ai-int's moves; at most 0.25


def simulate_tags(drone, simulated):
    """Leader only: 10 Hz, report each simulated tag {id: (x, y)} as a fresh sighting wherever
    the pair is, so both tags are known from takeoff. The payload stops being reported once
    attached, so it follows the pair as usual. Real sightings still merge."""
    def look(event):
        for tag_id, (x, y) in simulated.items():
            if tag_id == Drone.PAYLOAD_TAG_ID and drone.payload_attached:
                continue
            drone.set_tag(tag_id, x, y)
    return rospy.Timer(rospy.Duration(0.1), look)


class TagReveal(object):
    """Leader only, display only: tells the dashboard which tags are simulated and which of
    them to show even if no camera has seen the real tag (latched JSON on
    /pidrone/routine/tag_reveal). The dashboard hides a simulated tag until a drone's camera
    map confirms it after `started`, or until it is listed in `forced`: the payload when
    centering starts (reveal_payload), the drop-off once the pair's midpoint is within
    REVEAL_DROP_OFF_M of it. The routine itself always uses the simulated positions."""
    def __init__(self, drone, simulated):
        self.drone, self.simulated, self.forced = drone, simulated, set()
        self.started = rospy.get_time()
        self.publisher = rospy.Publisher('/pidrone/routine/tag_reveal', String, queue_size=1, latch=True)
        self.publish()
        self.timer = rospy.Timer(rospy.Duration(0.1), self._check_drop_off)

    def publish(self):
        self.publisher.publish(String(data=json.dumps({
            'started': self.started, 'simulated': sorted(self.simulated), 'forced': sorted(self.forced)})))

    def force(self, tag_id):
        if tag_id in self.simulated and tag_id not in self.forced:
            self.forced.add(tag_id)
            self.publish()

    def reveal_payload(self):
        self.force(Drone.PAYLOAD_TAG_ID)

    def _check_drop_off(self, event):
        tag_id = Drone.DROP_OFF_TAG_ID
        if tag_id not in self.simulated or tag_id in self.forced:
            return
        try:
            (ax, ay), (bx, by) = self.drone.room_xy(), self.drone.peer_xy()
        except RuntimeError:
            return
        x, y = self.simulated[tag_id]
        if math.hypot((ax + bx) / 2 - x, (ay + by) / 2 - y) <= REVEAL_DROP_OFF_M:
            self.force(tag_id)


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
    """Step 3 (SWEEP_HEIGHT_M, SWEEP_PAST_M, SWEEP_SPEED, CARRY_HEIGHT_M,
    PICKUP_VERTICAL_SPEED, PICKUP_PAUSE_S): one handshake, then a fixed timeline: lower,
    fly forward through the payload so the cord catches both hooks, stop SWEEP_PAST_M past
    it, then climb in place. The newest payload reading at the start is the ground
    truth for the whole step; later readings keep updating the table but don't move it."""
    x, y = drone.tag_xy(Drone.PAYLOAD_TAG_ID)
    rospy.loginfo('Picking up the payload at (%.2f, %.2f)', x, y)
    pair.pick_up(x, y + SWEEP_PAST_M, spacing, SWEEP_HEIGHT_M, CARRY_HEIGHT_M, SWEEP_SPEED,
                 PICKUP_VERTICAL_SPEED, PICKUP_PAUSE_S, lead_s=STEP_LEAD_S, hold_s=STEP_LEAD_S + HOLD_PAD_S)
    # Pickup success is assumed for now. A neural-net check of the pickup goes here:
    # mark the payload attached only if it passes, otherwise handle the failed pickup.
    drone.set_payload_attached()
    rospy.loginfo('Pickup trajectory complete; payload attachment assumed, not verified')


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


def step(drone, function, *args):
    """Run one routine step, marking its start and end in the --log file."""
    drone.record('step', name=function.__name__, phase='start')
    function(*args)
    drone.record('step', name=function.__name__, phase='done')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fly', action='store_true', help='run the flight')
    parser.add_argument('--log', action='store_true', help='record a debugging log on each drone')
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
    drone.routine_path = RoutinePath(drone)
    log = run_log.start(drone, __file__, globals()) if args.log else None
    pair = None
    try:
        if identity() == LEADER:
            pair = Leader(drone)
            if log is not None:
                log.add_source(pair.snapshot)
            spacing = actions.measure_spacing(drone)
            rospy.loginfo('Drone spacing D = %.3f m', spacing)
            drone.record('spacing', d=spacing)
            if simulated:
                targets = []
                if args.sim_payload:
                    x, y = args.sim_payload
                    mid_y = (drone.room_xy()[1] + drone.peer_xy()[1]) / 2
                    targets.extend([(x, mid_y), (x, y + SWEEP_PAST_M)])
                if args.sim_drop_off:
                    targets.append(tuple(args.sim_drop_off))
                actions.check_targets(drone, targets, spacing)
                rospy.logwarn('Simulated tags (id: x, y): %s', simulated)
                simulate_tags(drone, simulated)
                reveal = TagReveal(drone, simulated)
            step(drone, lift_off_and_hover, pair, drone)
            if simulated:
                reveal.reveal_payload()  # dashboard: show an unseen simulated payload from centering on
            step(drone, center_on_payload, pair, drone, spacing)
            step(drone, pick_up_payload, pair, drone, spacing)
            step(drone, search_for_drop_off, pair, drone, spacing)
            step(drone, deliver_to_drop_off, pair, drone, spacing)
            pair.finish()
        else:
            pair = Follower(drone)
            if log is not None:
                log.add_source(pair.snapshot)
            pair.run()
    except Exception as error:
        if pair is not None:
            pair.report_failure(error)
        raise
    finally:
        try:
            drone.finish(hold_xy=True)
        finally:
            drone.routine_path.shutdown()
            if log is not None:
                log.close()


if __name__ == '__main__':
    main()
