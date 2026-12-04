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
        drone._check_battery()
        if drone.voltage < drone.min_start_v:
            raise ValueError('battery {:.1f} V is too low to start'.format(drone.voltage))
        drone._hold_pose()            # EKF room estimate ready and fresh
        drone._hold_pose(local=True)  # EKF local estimate ready and fresh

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
    """Routine params [x, y, d] or [x, y, d, speed]; plan params [x, y, d, drone1 side, seconds].
    Routines pass d = measure_spacing(drone) from their start.

    The pair moves to the room midpoint (x, y), d apart along room X: the drone
    with the lower X takes x - d/2, so they never cross. Both follow eased timed
    paths arriving SETTLE_PAD_S before the shared end, then hold. The leader sets
    the time from its own distance; this assumes the drones start in formation.
    """
    name = 'move_to'
    SPEED = 0.05         # default leader's average path speed (m/s)
    MAX_SPEED = 0.06     # fastest average speed a drone accepts for its own path
    SETTLE_PAD_S = 10.0  # generous: a carried payload can swing while settling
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
        own, peer = drone.room_xy()[0], drone.peer_xy()[0]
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
        tx, ty = self._target([x, y, d, side])
        ox, oy = drone.room_xy()
        return [x, y, d, side, math.hypot(tx - ox, ty - oy) / speed + self.SETTLE_PAD_S]

    def validate(self, drone, params):
        if len(params) != 5 or not finite(params):
            raise ValueError('move_to params are [x, y, d, side, seconds]')
        x, y, d, side, seconds = params
        if d < self.MIN_SPACING:
            raise ValueError('move_to spacing must be at least {} m'.format(self.MIN_SPACING))
        if side not in (-1.0, 1.0):
            raise ValueError('move_to side must be -1 or 1')
        if not self.SETTLE_PAD_S <= seconds <= self.MAX_SECONDS:
            raise ValueError('move_to time must be {:.0f}-{:.0f} s'.format(self.SETTLE_PAD_S, self.MAX_SECONDS))
        if drone.mode != 'FLYING':
            raise ValueError('move_to starts in flight')
        own_side = side if identity() == LEADER else -side
        if self._side(drone) != own_side:
            raise ValueError('drone X order does not match the planned sides')
        drone.check_in_room([(x - d / 2, y), (x + d / 2, y)])
        tx, ty = self._target(params)
        ox, oy = drone.room_xy()
        distance, path = math.hypot(tx - ox, ty - oy), seconds - self.SETTLE_PAD_S
        if distance > self.MAX_SPEED * path:
            raise ValueError('move_to needs {:.2f} m in {:.1f} s, over {} m/s'.format(
                distance, path, self.MAX_SPEED))

    def duration(self, params):
        return params[4]

    def run(self, drone, start, end, params, check):
        tx, ty = self._target(params)
        drone.move_to_at(tx, ty, start, end - self.SETTLE_PAD_S, end, check)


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
