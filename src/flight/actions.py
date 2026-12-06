"""Paired action blocks for coordination.Leader. Compatible with Python 2.7.

Each block is a thin wrapper over Drone: it builds and checks the plan params,
gives the shared duration, and calls one Drone method. Flight behaviour and
its timing belong to Drone; pads and limits here are mission policy.
"""
import math

from flight.coordination import LEADER, Action, identity, register


def finite(params):
    return all(not math.isnan(v) and not math.isinf(v) for v in params)


def measure_spacing(drone):
    """The pair's spacing D for move_to: the distance between the drones, measured
    on the ground when a paired routine starts."""
    if drone.mode != 'DISARMED':
        raise RuntimeError('Measure the drone spacing on the ground')
    d = drone.peer_distance()
    if d < MoveTo.MIN_SPACING:
        raise ValueError('Drones are {:.2f} m apart; place them at least {} m apart'.format(
            d, MoveTo.MIN_SPACING))
    return d


def check_targets(drone, midpoints, spacing):
    """Validate both drones' destinations, including known targets before takeoff."""
    if not finite([spacing]) or spacing < MoveTo.MIN_SPACING:
        raise ValueError('Paired spacing must be finite and at least {} m'.format(MoveTo.MIN_SPACING))
    points = [(x + side * spacing / 2, y) for x, y in midpoints for side in (-1.0, 1.0)]
    if not all(finite(point) for point in points):
        raise ValueError('Paired targets must be finite')
    if points:
        drone.check_in_room(points)


@register
class Takeoff(Action):
    """Plan params [height m, action seconds]; the routine passes only [height].

    Arm at the start, fly one second later, ramp to the height and settle. Each
    drone is done once it has held the height for the settle time after the ramp,
    and the leader plans the next step as soon as both are done. The plan's
    duration is only the deadline: the solo takeoff's window after arming
    (Drone.TAKEOFF_TIMEOUT_SECONDS), so a lifted payload has time to come up.
    """
    name = 'takeoff'
    finishes_early = True
    MIN_HEIGHT, MAX_HEIGHT = 0.25, 1.0
    MAX_SECONDS = 60.0

    def prepare(self, drone, params):
        if len(params) != 1:
            raise ValueError('takeoff takes [height]')
        return [params[0], drone.ARM_SECONDS + drone.TAKEOFF_TIMEOUT_SECONDS]

    def validate(self, drone, params):
        if len(params) != 2 or not finite(params):
            raise ValueError('takeoff params are [height, seconds]')
        height, seconds = params
        if not self.MIN_HEIGHT <= height <= self.MAX_HEIGHT:
            raise ValueError('takeoff height must be {}-{} m'.format(self.MIN_HEIGHT, self.MAX_HEIGHT))
        if drone.mode != 'DISARMED':
            raise ValueError('takeoff starts disarmed on the ground')
        needed = drone.takeoff_seconds(height) + drone.altitude_settle
        if not needed <= seconds <= self.MAX_SECONDS:
            raise ValueError('takeoff needs {:.1f}-{:.0f} s, plan gives {:.1f} s'.format(
                needed, self.MAX_SECONDS, seconds))
        drone._check_battery(require_fresh=True)
        if drone.voltage < drone.min_start_v:
            raise ValueError('battery {:.1f} V is too low to start'.format(drone.voltage))
        drone._hold_pose(max_age=drone.PLAN_POSE_SECONDS)              # EKF room estimate ready
        drone._hold_pose(local=True, max_age=drone.PLAN_POSE_SECONDS)  # EKF local estimate ready

    def duration(self, params):
        return params[1]

    def run(self, drone, start, end, params, check):
        drone.takeoff_at(params[0], start, end, check)


@register
class Land(Action):
    """Plan params [action seconds]; the routine passes nothing.

    Descend holding X/Y and disarm at touchdown by the shared end. The leader
    adds a pad to its own descent time; each drone checks its own descent fits.
    """
    name = 'land'
    PAD_S = 10.0         # generous: a payload can slow the descent
    MAX_SECONDS = 30.0

    def prepare(self, drone, params):
        if params:
            raise ValueError('land takes no params')
        return [drone.landing_seconds() + self.PAD_S]

    def validate(self, drone, params):
        if len(params) != 1 or not finite(params):
            raise ValueError('land params are [seconds]')
        if drone.mode != 'FLYING':
            raise ValueError('land starts in flight')
        needed = drone.landing_seconds()
        if not needed <= params[0] <= self.MAX_SECONDS:
            raise ValueError('land needs {:.1f}-{:.0f} s, plan gives {:.1f} s'.format(
                needed, self.MAX_SECONDS, params[0]))

    def duration(self, params):
        return params[0]

    def run(self, drone, start, end, params, check):
        drone.land(hold_xy=True, check=check, deadline=end)


@register
class MoveTo(Action):
    """Routine params [x, y, d] or [x, y, d, speed]; plan params
    [x, y, d, drone1 side, speed, seconds]. Routines pass d = measure_spacing(drone).

    The pair moves to the room midpoint (x, y), d apart along room X: the drone
    with the lower X takes x - d/2, so they never cross. Each drone flies straight
    at its target in the ai-int style (move_gain x error, capped at speed) and is
    done once within Drone.MOVE_ARRIVE_M on each axis; the leader plans the next
    step as soon as both are done. The plan time is only the deadline: the longer
    of the two drones' paths at speed, plus SETTLE_PAD_S. Each drone's target
    comes from the plan alone: a drone that has drifted out of formation still
    flies to its assigned target and corrects in flight.
    """
    name = 'move_to'
    finishes_early = True
    SPEED = 0.20         # default speed cap (m/s), as ai-int's moves
    MAX_SPEED = 0.25     # fastest cap a routine may request (ai-int's MAX_SPEED_M_S)
    SETTLE_PAD_S = 10.0  # deadline slack beyond the path time: the final approach slows down
    MIN_SPACING = 0.5
    MIN_ORDER_M = 0.25   # drones closer than this along X have no clear side order
    MAX_SECONDS = 300.0

    @staticmethod
    def _target(params):
        x, y, d, side = params[:4]
        if identity() != LEADER:
            side = -side
        return x + side * d / 2, y

    def _side(self, drone):
        own, peer = drone.room_xy(drone.PLAN_POSE_SECONDS)[0], drone.peer_xy(drone.PLAN_POSE_SECONDS)[0]
        if abs(own - peer) < self.MIN_ORDER_M:
            raise ValueError('drones are not side by side along X ({:.2f} m apart)'.format(abs(own - peer)))
        return -1.0 if own < peer else 1.0

    def prepare(self, drone, params):
        if len(params) not in (3, 4):
            raise ValueError('move_to takes [x, y, d] or [x, y, d, speed]')
        x, y, d = params[:3]
        speed = params[3] if len(params) == 4 else self.SPEED
        if not 0 < speed <= self.MAX_SPEED:
            raise ValueError('move_to speed must be above 0 and at most {} m/s'.format(self.MAX_SPEED))
        side = self._side(drone)
        (ox, oy), (px, py) = drone.room_xy(drone.PLAN_POSE_SECONDS), drone.peer_xy(drone.PLAN_POSE_SECONDS)
        own = math.hypot(x + side * d / 2 - ox, y - oy)
        peer = math.hypot(x - side * d / 2 - px, y - py)
        return [x, y, d, side, speed, max(own, peer) / speed + self.SETTLE_PAD_S]

    def validate(self, drone, params):
        if len(params) != 6 or not finite(params):
            raise ValueError('move_to params are [x, y, d, side, speed, seconds]')
        x, y, d, side, speed, seconds = params
        if not 0 < speed <= self.MAX_SPEED:
            raise ValueError('move_to speed must be above 0 and at most {} m/s'.format(self.MAX_SPEED))
        if side not in (-1.0, 1.0):
            raise ValueError('move_to side must be -1 or 1')
        if not self.SETTLE_PAD_S <= seconds <= self.MAX_SECONDS:
            raise ValueError('move_to time must be {:.0f}-{:.0f} s'.format(self.SETTLE_PAD_S, self.MAX_SECONDS))
        if drone.mode != 'FLYING':
            raise ValueError('move_to starts in flight')
        own_side = side if identity() == LEADER else -side
        if self._side(drone) != own_side:
            raise ValueError('drone X order does not match the planned sides')
        check_targets(drone, [(x, y)], d)

    def duration(self, params):
        return params[5]

    def run(self, drone, start, end, params, check):
        tx, ty = self._target(params)
        drone.move_to_at(tx, ty, params[4], end, check)


@register
class MoveToAltitude(Action):
    """Routine params [height]; plan params [height, seconds].

    Both drones ease their height target from the current one to height, holding
    X/Y, arriving SETTLE_PAD_S before the shared end. The leader sets the time
    from its own change; each drone checks its own change fits.
    """
    name = 'move_to_altitude'
    SPEED = 0.10         # leader's average vertical speed (m/s), the takeoff climb rate
    MAX_SPEED = 0.12     # eased peak ~1.6x this stays under the 0.2 m/s descent limit
    SETTLE_PAD_S = 15.0  # generous: lifting the payload needs time for the thrust integral to build
    MIN_HEIGHT, MAX_HEIGHT = Takeoff.MIN_HEIGHT, Takeoff.MAX_HEIGHT
    MAX_SECONDS = 60.0

    def prepare(self, drone, params):
        if len(params) != 1:
            raise ValueError('move_to_altitude takes [height]')
        return [params[0], abs(params[0] - drone.target_height) / self.SPEED + self.SETTLE_PAD_S]

    def validate(self, drone, params):
        if len(params) != 2 or not finite(params):
            raise ValueError('move_to_altitude params are [height, seconds]')
        height, seconds = params
        if not self.MIN_HEIGHT <= height <= self.MAX_HEIGHT:
            raise ValueError('move_to_altitude height must be {}-{} m'.format(self.MIN_HEIGHT, self.MAX_HEIGHT))
        if not self.SETTLE_PAD_S <= seconds <= self.MAX_SECONDS:
            raise ValueError('move_to_altitude time must be {:.0f}-{:.0f} s'.format(self.SETTLE_PAD_S, self.MAX_SECONDS))
        if drone.mode != 'FLYING':
            raise ValueError('move_to_altitude starts in flight')
        change, path = abs(height - drone.target_height), seconds - self.SETTLE_PAD_S
        if change > self.MAX_SPEED * path:
            raise ValueError('move_to_altitude needs {:.2f} m in {:.1f} s, over {} m/s'.format(
                change, path, self.MAX_SPEED))

    def duration(self, params):
        return params[1]

    def run(self, drone, start, end, params, check):
        drone.move_to_altitude_at(params[0], start, end - self.SETTLE_PAD_S, end, check)


@register
class PickUp(Action):
    """Routine params [x, y, d, low, high, sweep speed, vertical speed, pause]; plan params
    [x, y, d, drone1 side, low, high, lower s, sweep s, climb s, pause s].

    One handshake for the whole pick-up, then a fixed timeline from the shared start:
    lower to `low`, pause, sweep the pair's midpoint to (x, y) d apart along room X (sides
    as in move_to), pause, climb to `high`, pause. The leader sets each phase's time: the
    vertical phases from its own height change at the vertical speed, the sweep from the
    longer of the two drones' paths at the sweep speed. Each drone checks its own share
    fits under the speed limits. The drones follow the clock, not each other's progress.
    """
    name = 'pick_up'
    MAX_VERTICAL_SPEED = 0.2  # the altitude controller's descent limit (m/s)
    MIN_HEIGHT, MAX_HEIGHT = Takeoff.MIN_HEIGHT, Takeoff.MAX_HEIGHT
    MAX_PAUSE_S = 5.0
    MAX_SECONDS = 120.0

    def prepare(self, drone, params):
        if len(params) != 8:
            raise ValueError('pick_up takes [x, y, d, low, high, sweep speed, vertical speed, pause]')
        x, y, d, low, high, speed, vz, pause = params
        if not 0 < speed <= MoveTo.MAX_SPEED:
            raise ValueError('pick_up sweep speed must be above 0 and at most {} m/s'.format(MoveTo.MAX_SPEED))
        if not 0 < vz <= self.MAX_VERTICAL_SPEED:
            raise ValueError('pick_up vertical speed must be above 0 and at most {} m/s'.format(
                self.MAX_VERTICAL_SPEED))
        side = MoveTo()._side(drone)
        (ox, oy), (px, py) = drone.room_xy(drone.PLAN_POSE_SECONDS), drone.peer_xy(drone.PLAN_POSE_SECONDS)
        path = max(math.hypot(x + side * d / 2 - ox, y - oy), math.hypot(x - side * d / 2 - px, y - py))
        return [x, y, d, side, low, high, abs(drone.target_height - low) / vz, path / speed,
                abs(high - low) / vz, pause]

    @staticmethod
    def times(start, params):
        """(lower start, lowered, sweep start, swept, climb start, climbed) and the end."""
        lower, sweep, climb, pause = params[6:10]
        lowered = start + lower
        swept = lowered + pause + sweep
        climbed = swept + pause + climb
        return (start, lowered, lowered + pause, swept, swept + pause, climbed), climbed + pause

    def validate(self, drone, params):
        if len(params) != 10 or not finite(params):
            raise ValueError('pick_up params are [x, y, d, side, low, high, lower s, sweep s, climb s, pause s]')
        x, y, d, side, low, high, lower, sweep, climb, pause = params
        for name, height in (('low', low), ('high', high)):
            if not self.MIN_HEIGHT <= height <= self.MAX_HEIGHT:
                raise ValueError('pick_up {} height must be {}-{} m'.format(name, self.MIN_HEIGHT, self.MAX_HEIGHT))
        if side not in (-1.0, 1.0):
            raise ValueError('pick_up side must be -1 or 1')
        if not 0 <= pause <= self.MAX_PAUSE_S or min(lower, sweep, climb) <= 0:
            raise ValueError('pick_up phase times must be positive and pauses 0-{:.0f} s'.format(self.MAX_PAUSE_S))
        if self.duration(params) > self.MAX_SECONDS:
            raise ValueError('pick_up takes {:.1f} s, over {:.0f} s'.format(self.duration(params), self.MAX_SECONDS))
        if drone.mode != 'FLYING':
            raise ValueError('pick_up starts in flight')
        own_side = side if identity() == LEADER else -side
        if MoveTo()._side(drone) != own_side:
            raise ValueError('drone X order does not match the planned sides')
        check_targets(drone, [(x, y)], d)
        # This drone's own share must fit its phase times.
        for change, seconds in ((abs(drone.target_height - low), lower), (abs(high - low), climb)):
            if change > self.MAX_VERTICAL_SPEED * seconds + 1e-9:
                raise ValueError('pick_up needs {:.2f} m in {:.1f} s, over {} m/s'.format(
                    change, seconds, self.MAX_VERTICAL_SPEED))
        tx, ty = MoveTo._target(params)
        (ox, oy) = drone.room_xy(drone.PLAN_POSE_SECONDS)
        if math.hypot(tx - ox, ty - oy) > MoveTo.MAX_SPEED * sweep + 1e-9:
            raise ValueError('pick_up sweep needs {:.2f} m in {:.1f} s, over {} m/s'.format(
                math.hypot(tx - ox, ty - oy), sweep, MoveTo.MAX_SPEED))

    def duration(self, params):
        lower, sweep, climb, pause = params[6:10]
        return lower + sweep + climb + 3 * pause

    def run(self, drone, start, end, params, check):
        times, _ = self.times(start, params)
        drone.pick_up_at(MoveTo._target(params), params[4], params[5], times, end, check)
