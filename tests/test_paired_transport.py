"""Paired transport against a simulated pair, without ROS."""
import json
import math
import os
import runpy
import sys
import unittest
from types import ModuleType, SimpleNamespace as NS
from unittest import mock

from contracts import drone_mock, pair_mock

SCRIPT = os.path.join(os.path.dirname(__file__), '..', 'src', 'routines', 'paired_transport.py')
PAYLOAD = 0
DROP_OFF = 1
D = 0.762


class World(object):
    """Two drones on room X/Y and a payload a camera re-observes after every move."""

    def __init__(self, leader, follower, payload_x, readings=None, arrive_error=0.0):
        self.now = 100.0
        self.leader, self.follower = list(leader), list(follower)
        self.payload_x = payload_x
        self.readings = readings  # payload X seen after each move; None entry = not seen
        self.arrive_error = arrive_error
        self.moves = []
        self.tags = {PAYLOAD: (payload_x, 3.0, self.now - 20)}  # located during step 1, long ago

    def move_to(self, x, y, d, speed, lead_s, hold_s):
        self.moves.append((x, y, d, speed))
        order = 1 if self.leader[0] < self.follower[0] else -1  # the lower X takes x - d/2
        for drone, side in ((self.leader, -order), (self.follower, order)):
            drone[:] = [x + side * d / 2 + self.arrive_error, y]
        self.now += 30
        seen = self.readings.pop(0) if self.readings else self.payload_x
        if seen is not None:
            self.tags[PAYLOAD] = (seen, 3.0, self.now - 0.1)


def flight_modules(actions, coordination, controller, run_log=None):
    """Stub the flight package modules the routine imports."""
    run_log = run_log or ModuleType('run_log')
    package = ModuleType('flight')
    package.actions, package.coordination, package.drone_controller = actions, coordination, controller
    package.run_log = run_log
    room_course = ModuleType('flight.room_course')
    room_course.RoutinePath = mock.Mock()
    return {'flight': package, 'flight.actions': actions, 'flight.coordination': coordination,
            'flight.drone_controller': controller, 'flight.run_log': run_log,
            'flight.room_course': room_course}


def load(name, now=lambda: 100.0):
    rospy = ModuleType('rospy')
    rospy.get_time = now
    rospy.loginfo = mock.Mock()
    actions = ModuleType('actions')
    coordination = ModuleType('coordination')
    coordination.LEADER, coordination.identity = 'drone1', lambda: 'drone1'
    coordination.Leader = coordination.Follower = object
    controller = ModuleType('drone_controller')
    controller.Drone = type('Drone', (), {'PAYLOAD_TAG_ID': PAYLOAD, 'DROP_OFF_TAG_ID': DROP_OFF})
    with mock.patch.dict(sys.modules, dict(flight_modules(actions, coordination, controller), rospy=rospy)):
        return runpy.run_path(SCRIPT)[name], rospy.loginfo


class PickUpPayloadTest(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        self.step = load('pick_up_payload', lambda: self.now)[0]
        ros = self.step.__globals__['rospy']
        self.listeners = {}
        def subscribe(topic, kind, callback, callback_args, queue_size):
            self.listeners[topic] = lambda data: callback(NS(data=json.dumps(data)), callback_args)
        ros.Subscriber = subscribe
        modules = mock.patch.dict(sys.modules, {'rospy': ros, 'std_msgs.msg': NS(String=NS)})
        modules.start()
        self.addCleanup(modules.stop)
        self.scores = [(.9, .8)]
        self.tag_ratio = None
        self.calls = []
        self.tags = {PAYLOAD: (2.0, 3.0)}
        self.pair = pair_mock()
        self.drone = drone_mock(tag_xy=lambda tag_id: self.tags[tag_id])
        self.drone.set_payload_attached.side_effect = lambda: self.calls.append(('attached',))

        def pick_up(*params, **timing):
            self.calls.append(('pick_up',) + params)
            self.assertGreaterEqual(timing['hold_s'], timing['lead_s'], 'hold covers the next lead')
            self.tags[PAYLOAD] = (2.3, 3.4)  # a newer, different reading arrives meanwhile
            self.drone.pickup_climb_at = self.now
            if self.tag_ratio is not None:
                for i in range(7):
                    self.now += .2
                    self.listeners['/pidrone/apriltag/relative'](dict(
                        stamp=self.now, drone_height=1.1 + i * .025,
                        tags=[dict(id=PAYLOAD, tag_height=.1 + i * .025 * self.tag_ratio)]))
            self.now += 4.
        self.pair.pick_up.side_effect = pick_up

        def hold(condition, timeout, what):
            self.assertFalse(condition())
            self.now += 5.
            self.assertTrue(condition())
            for prefix, p in zip(('', 'peer_'), self.scores.pop(0)):
                if p is not None:
                    self.listeners['/pidrone/payload/' + prefix + 'estimate'](
                        dict(valid=True, p=p, window_end=self.now - .25))
        self.pair.wait_for.side_effect = hold

    def test_one_handshake_lowers_sweeps_past_the_locked_payload_climbs_then_marks_attached(self):
        with mock.patch.dict(self.step.__globals__, SWEEP_HEIGHT_M=.4, CARRY_HEIGHT_M=.75):
            self.step(self.pair, self.drone, D)
        self.assertEqual(self.calls, [('pick_up', 2.0, 3.25, D, .4, .75, .2, .15, 2.0), ('attached',)])
        self.pair.move_to.assert_not_called()
        self.pair.move_to_altitude.assert_not_called()

    def test_partial_pickup_backs_off_and_retries_the_original_point(self):
        self.scores = [(.95, .1), (.85, .8)]
        self.assertTrue(self.step(self.pair, self.drone, D))
        self.assertEqual(self.pair.move_to.call_args.args, (2., 2.7, D, .2))
        self.assertEqual([call[:3] for call in self.calls],
                         [('pick_up', 2., 3.25), ('pick_up', 2., 3.25), ('attached',)])
        self.pair.land.assert_not_called()

    def test_missing_estimate_on_retry_cannot_reuse_previous_success(self):
        self.scores = [(.9, .1), (None, .9)]
        self.assertFalse(self.step(self.pair, self.drone, D))
        self.assertEqual(self.pair.pick_up.call_count, 2)
        self.pair.land.assert_called_once()
        self.drone.set_payload_attached.assert_not_called()

    def test_stale_replayed_and_invalid_peer_estimates_do_not_authorize_delivery(self):
        def hold(*args):
            peer = self.listeners['/pidrone/payload/peer_estimate']
            early = dict(valid=True, p=.95, window_end=self.now)
            peer(early)
            self.now += 5.
            peer(early)
            for p in (True, '0.9', float('nan'), 1.01):
                peer(dict(valid=True, p=p, window_end=self.now))
            peer(dict(valid=False, p=.99, window_end=self.now))
            self.listeners['/pidrone/payload/estimate'](dict(valid=True, p=.95, window_end=self.now))
        self.pair.wait_for.side_effect = hold
        self.assertFalse(self.step(self.pair, self.drone, D))
        self.pair.pick_up.assert_called_once()
        self.pair.land.assert_called_once()
        self.drone.set_payload_attached.assert_not_called()

    def test_tag_can_veto_but_cannot_replace_telemetry(self):
        self.tag_ratio = .5
        self.scores = [(.9, .9), (.9, .9), (.9, .9), (.9, .4)]
        self.assertTrue(self.step(self.pair, self.drone, D))
        self.assertFalse(self.step(self.pair, self.drone, D, attempts=1, tag_veto=True))
        self.tag_ratio = 1.
        self.assertTrue(self.step(self.pair, self.drone, D, tag_veto=True))
        self.assertFalse(self.step(self.pair, self.drone, D, attempts=1, tag_veto=True))
        self.assertEqual(self.pair.land.call_count, 2)
        self.assertEqual(self.drone.set_payload_attached.call_count, 2)

    def test_simulated_payload_needs_no_physical_hook_reports(self):
        self.assertTrue(self.step(self.pair, self.drone, D, simulated=True))
        self.pair.wait_for.assert_not_called()
        self.drone.set_payload_attached.assert_called_once()

    def test_failed_pick_up_never_marks_the_payload_attached(self):
        self.pair.pick_up.side_effect = RuntimeError('Peer plan status is stale')
        with self.assertRaisesRegex(RuntimeError, 'stale'):
            self.step(self.pair, self.drone, D)
        self.assertNotIn(('attached',), self.calls)

    def test_unlocated_payload_fails_before_any_motion(self):
        self.tags.clear()
        self.drone.tag_xy = mock.Mock(side_effect=RuntimeError('Tag 0 has not been located in this run'))
        with self.assertRaisesRegex(RuntimeError, 'not been located'):
            self.step(self.pair, self.drone, D)
        self.assertEqual(self.calls, [])


class SearchForDropOffTest(unittest.TestCase):
    """Pair at carry height; a camera sees the drop-off once it is within VIEW_M ahead."""
    VIEW_M = 0.6

    def setUp(self):
        self.step = load('search_for_drop_off')[0]
        self.leader, self.follower = [1.62, 3.25], [2.38, 3.27]  # where the pickup ended
        self.tags, self.moves = {}, []
        self.drone = drone_mock(tags=self.tags, room_xy=lambda: tuple(self.leader),
                               peer_xy=lambda: tuple(self.follower),
                               tag_xy=lambda tag_id: self.tags[tag_id][:2],
                               room_center=lambda: (1.5, 2.0))
        self.pair = pair_mock()
        self.pair.move_to.side_effect = self.move

    def move(self, x, y, d, speed, lead_s, hold_s):
        self.assertGreaterEqual(hold_s, lead_s)
        self.moves.append((x, y, d, speed))
        self.leader[:] = [x - d / 2 + 0.03, y - 0.02]  # arrives a few cm off, inside the tolerance
        self.follower[:] = [x + d / 2 + 0.03, y + 0.01]
        self.see()

    def see(self):
        if self.drop_off[1] - (self.leader[1] + self.follower[1]) / 2 <= self.VIEW_M:
            self.tags[DROP_OFF] = self.drop_off + (0.0,)

    def test_already_located_drop_off_needs_no_move(self):
        self.drop_off = (2.0, 3.5)
        self.see()
        self.step(self.pair, self.drone, D)
        self.assertEqual(self.moves, [])

    def test_unlocated_drop_off_moves_to_the_room_center_then_hops_forward_until_seen(self):
        self.drop_off = (1.9, 3.3)  # 1.3 m ahead of the center: in view (0.6 m) after 3 hops
        self.step(self.pair, self.drone, D)
        self.assertEqual(self.moves[0], (1.5, 2.0, D, .2), 'first to the room center')
        hops = self.moves[1:]
        self.assertEqual(len(hops), 3, 'no extra hop after the tag is seen')
        ys = [2.0] + [m[1] for m in hops]
        for before, (x, y, d, speed) in zip(ys, hops):
            self.assertAlmostEqual(y - before, .25, delta=.03, msg='each hop is forward by about 0.25 m')
            self.assertAlmostEqual(x, 1.5, delta=.1, msg='stays on the formation X, not the drop-off X')
            self.assertEqual((d, speed), (D, .2))

    def test_hops_are_measured_from_where_the_pair_is_not_accumulated(self):
        self.drop_off = (2.0, 9.0)
        targets = []

        def drifting(x, y, d, speed, lead_s, hold_s):
            targets.append(y)
            self.leader[1] = self.follower[1] = y - .05  # arrives 5 cm short each time
            if len(targets) == 3:
                raise ValueError('(1.62, 4.00) is outside the anchor outline')
        self.pair.move_to.side_effect = drifting
        with self.assertRaisesRegex(ValueError, 'outside'):
            self.step(self.pair, self.drone, D)
        self.assertAlmostEqual(targets[2] - targets[1], .20)  # from the 5 cm-short position

    def test_unseen_drop_off_ends_at_the_anchor_outline_and_both_land(self):
        self.drop_off = (2.0, 9.0)
        original = self.move

        def until_wall(*args, **kwargs):
            if args[1] > 4.5:
                raise ValueError('(1.62, 4.76) is outside the anchor outline')
            original(*args, **kwargs)
        self.pair.move_to.side_effect = until_wall
        with self.assertRaisesRegex(ValueError, 'outside'):
            self.step(self.pair, self.drone, D)
        self.assertNotIn(DROP_OFF, self.tags)


class DeliverToDropOffTest(unittest.TestCase):
    """Pair at carry height after the search, the drop-off located 0.6 m ahead at time 99."""

    def setUp(self):
        self.step = load('deliver_to_drop_off')[0]
        self.leader, self.follower = [1.62, 2.0], [2.38, 2.0]
        self.tags, self.calls = {DROP_OFF: (2.2, 2.6, 99.0)}, []
        self.fresher = None  # reading that arrives during the halfway move
        self.drone = drone_mock(tags=self.tags, room_xy=lambda: tuple(self.leader),
                               peer_xy=lambda: tuple(self.follower))
        self.pair = pair_mock()
        self.pair.move_to.side_effect = self.move
        self.pair.land.side_effect = lambda **timing: self.calls.append(('land', timing))

    def move(self, x, y, d, speed, lead_s, hold_s):
        self.assertGreaterEqual(hold_s, lead_s)
        self.calls.append(('move', round(x, 3), round(y, 3), d, speed))
        self.leader[:], self.follower[:] = [x - d / 2, y], [x + d / 2, y]
        if self.fresher:
            self.tags[DROP_OFF], self.fresher = self.fresher, None

    def test_stops_halfway_then_lands_on_a_fresher_reading(self):
        self.fresher = (2.25, 2.68, 105.0)
        self.step(self.pair, self.drone, D)
        self.assertEqual(self.calls, [('move', 2.1, 2.3, D, .2), ('move', 2.25, 2.68, D, .2),
                                      ('land', {'lead_s': 2.0, 'hold_s': 15.0})])

    def test_without_a_fresher_reading_lands_on_the_original_location(self):
        self.step(self.pair, self.drone, D)
        self.assertEqual(self.calls[1:], [('move', 2.2, 2.6, D, .2),
                                          ('land', {'lead_s': 2.0, 'hold_s': 15.0})])

    def test_failed_move_does_not_start_the_paired_landing(self):
        self.pair.move_to.side_effect = RuntimeError('Peer plan status is stale')
        with self.assertRaisesRegex(RuntimeError, 'stale'):
            self.step(self.pair, self.drone, D)
        self.assertEqual(self.calls, [], 'each drone lands itself through the routine finally')


class CenterOnPayloadTest(unittest.TestCase):
    def run_step(self, world):
        step, log = load('center_on_payload', lambda: world.now)
        drone = drone_mock(tags=world.tags, room_xy=lambda: tuple(world.leader),
                          peer_xy=lambda: tuple(world.follower))
        step(world, drone, D)
        return log

    def midpoint(self, world):
        return ((world.leader[0] + world.follower[0]) / 2, (world.leader[1] + world.follower[1]) / 2)

    def test_already_centered_within_10_cm_does_not_move(self):
        for payload_x in (2.09, 1.91):
            with self.subTest(payload_x=payload_x):
                world = World((1.619, 2.0), (2.381, 2.0), payload_x)
                self.run_step(world)
                self.assertEqual(world.moves, [])

    def test_just_over_10_cm_moves_once_onto_the_payload_keeping_y_and_spacing(self):
        world = World((1.619, 2.0), (2.381, 2.04), 2.11)
        self.run_step(world)
        self.assertEqual(len(world.moves), 1)
        x, y, d, speed = world.moves[0]
        self.assertAlmostEqual(x, 2.11)
        self.assertAlmostEqual(y, 2.02, msg='keeps the pair midpoint Y, not one drone or the payload Y')
        self.assertEqual(d, D)
        self.assertEqual(speed, 0.20, 'ai-int move speed cap')
        self.assertAlmostEqual(abs(world.follower[0] - world.leader[0]), D)

    def test_large_offset_either_side_ends_centered(self):
        for payload_x in (0.6, 3.4):
            with self.subTest(payload_x=payload_x):
                world = World((1.619, 2.0), (2.381, 2.0), payload_x)
                self.run_step(world)
                self.assertLessEqual(abs(self.midpoint(world)[0] - payload_x), 0.10)

    def test_follower_on_the_left_still_centers(self):
        world = World((2.381, 2.0), (1.619, 2.0), 1.0)
        self.run_step(world)
        self.assertAlmostEqual(self.midpoint(world)[0], 1.0)
        self.assertGreater(world.leader[0], world.follower[0], 'drones never cross')

    def test_repeats_while_tracked_reading_is_still_off(self):
        # First estimate (from far away) was 30 cm wrong; the closer view corrects it.
        world = World((1.619, 2.0), (2.381, 2.0), 3.0, readings=[3.3, 3.31])
        self.run_step(world)
        self.assertEqual([round(m[0], 2) for m in world.moves], [3.0, 3.3])
        self.assertLessEqual(abs(self.midpoint(world)[0] - 3.31), 0.10)

    def test_arrival_error_inside_the_move_tolerance_does_not_cause_extra_moves(self):
        world = World((1.619, 2.0), (2.381, 2.0), 3.0, arrive_error=0.06)
        self.run_step(world)
        self.assertEqual(len(world.moves), 1)

    def test_untracked_payload_after_the_move_ends_the_step_on_the_last_reading(self):
        world = World((1.619, 2.0), (2.381, 2.0), 3.0, readings=[None], arrive_error=0.2)
        log = self.run_step(world)
        self.assertEqual(len(world.moves), 1, 'a stale reading never triggers another move')
        self.assertIn('not tracked', log.call_args[0][0])

    def test_reading_just_older_than_1_s_counts_as_untracked(self):
        world = World((1.619, 2.0), (2.381, 2.0), 3.0, arrive_error=0.2)
        original = world.move_to

        def move_then_wait(*args, **kwargs):
            original(*args, **kwargs)
            world.now += 0.95  # reading was 0.1 s old at arrival -> 1.05 s
        world.move_to = move_then_wait
        self.run_step(world)
        self.assertEqual(len(world.moves), 1)

    def test_move_refused_by_the_block_propagates_so_both_land(self):
        world = World((1.619, 2.0), (2.381, 2.0), 3.0)
        world.move_to = mock.Mock(side_effect=ValueError('(3.38, 2.00) is outside the anchor outline'))
        with self.assertRaisesRegex(ValueError, 'outside'):
            self.run_step(world)


class SimulatedTagsTest(unittest.TestCase):
    """--sim-payload / --sim-drop-off: fake sightings wherever the pair is."""

    def setUp(self):
        self.now = 100.0
        rospy = ModuleType('rospy')
        rospy.get_time = lambda: self.now
        rospy.loginfo = rospy.logwarn_throttle = mock.Mock()
        rospy.Duration = lambda seconds: seconds
        self.timers = []
        rospy.Timer = lambda period, callback: self.timers.append((period, callback))
        self.rospy = rospy
        actions = ModuleType('actions')
        coordination = ModuleType('coordination')
        coordination.LEADER, coordination.identity = 'drone1', lambda: 'drone1'
        coordination.Leader = coordination.Follower = object
        controller = ModuleType('drone_controller')
        controller.Drone = type('Drone', (), {'PAYLOAD_TAG_ID': PAYLOAD, 'DROP_OFF_TAG_ID': DROP_OFF})
        with mock.patch.dict(sys.modules, dict(flight_modules(actions, coordination, controller), rospy=rospy)):
            self.module = runpy.run_path(SCRIPT)
        self.drone = drone_mock(payload_attached=False, tags={})
        self.drone.set_tag.side_effect = lambda tag, x, y: self.drone.tags.__setitem__(tag, (x, y, self.now))
        self.place(0.0, 0.0)

    def place(self, mid_x, mid_y):
        self.drone.room_xy.return_value = (mid_x - D / 2, mid_y)
        self.drone.peer_xy.return_value = (mid_x + D / 2, mid_y)

    def look(self, simulated):
        self.module['simulate_tags'](self.drone, simulated)
        period, callback = self.timers[-1]
        self.assertEqual(period, 0.1)
        callback(None)

    def test_tags_are_seen_however_far_from_the_pair(self):
        self.drone.room_xy.side_effect = self.drone.peer_xy.side_effect = AssertionError('no pose needed')
        self.look({PAYLOAD: (5.0, 9.0), DROP_OFF: (-3.0, 20.0)})
        self.assertEqual(self.drone.tags[PAYLOAD], (5.0, 9.0, 100.0))
        self.assertEqual(self.drone.tags[DROP_OFF], (-3.0, 20.0, 100.0))

    def test_each_sighting_is_fresh_so_centering_keeps_tracking_it(self):
        self.look({PAYLOAD: (0.1, 0.3)})
        self.now += 5
        self.timers[-1][1](None)
        self.assertEqual(self.drone.tags[PAYLOAD], (0.1, 0.3, 105.0))

    def test_attached_payload_is_not_reset_to_its_old_spot(self):
        self.drone.payload_attached = True
        self.drone.tags[PAYLOAD] = (0.0, 0.5, 99.0)  # follows the pair while carried
        self.look({PAYLOAD: (0.0, 0.3), DROP_OFF: (0.0, 0.4)})
        self.assertEqual(self.drone.tags[PAYLOAD], (0.0, 0.5, 99.0))
        self.assertIn(DROP_OFF, self.drone.tags, 'the drop-off is still simulated')


class WholeRoutineTest(unittest.TestCase):
    def run_main(self, role, fail_at=None, argv=(), picked_up=True):
        calls = []
        self.timers = []
        rospy = ModuleType('rospy')
        rospy.init_node = rospy.loginfo = rospy.logwarn = lambda *args, **kwargs: None
        rospy.Duration = lambda seconds: seconds
        rospy.Timer = lambda period, callback: self.timers.append(callback)
        rospy.get_time = lambda: 50.0
        coordination = ModuleType('coordination')
        coordination.LEADER, coordination.identity = 'drone1', lambda: role
        pair = pair_mock()
        coordination.Leader = lambda drone: pair
        coordination.Follower = lambda drone: mock.Mock(run=lambda: calls.append('follower run'))
        controller = ModuleType('drone_controller')
        self.pair_xy = [(1., 2.), (1. + D, 2.)]
        drone = drone_mock(room_xy=lambda: self.pair_xy[0], peer_xy=lambda: self.pair_xy[1])
        drone.finish.side_effect = lambda **kwargs: calls.append('drone finish')
        controller.Drone = mock.Mock(return_value=drone, PAYLOAD_TAG_ID=PAYLOAD, DROP_OFF_TAG_ID=DROP_OFF)
        actions = ModuleType('flight.actions')
        actions.measure_spacing = lambda drone: calls.append('measure spacing') or D
        def check_targets(drone, targets, spacing):
            calls.append('check targets')
            if fail_at == 'preflight':
                raise ValueError('outside the anchor outline')
        actions.check_targets = self.check_targets = mock.Mock(side_effect=check_targets)
        run_log = ModuleType('flight.run_log')
        self.log = mock.Mock()
        self.log.close.side_effect = lambda: calls.append('log close')
        run_log.start = lambda drone, routine_file, namespace: calls.append('log start') or self.log
        modules = flight_modules(actions, coordination, controller, run_log)
        self.paths = modules['flight.room_course'].RoutinePath.return_value
        for patch in (mock.patch.dict(sys.modules, dict(modules, rospy=rospy)),
                      mock.patch.object(sys, 'argv', [SCRIPT, '--fly'] + list(argv))):
            patch.start()
            self.addCleanup(patch.stop)
        module = runpy.run_path(SCRIPT)
        steps = ['lift_off_and_hover', 'center_on_payload', 'pick_up_payload', 'search_for_drop_off',
                 'deliver_to_drop_off']
        main = module['main']
        def fake(name):
            def step(*args, **kwargs):
                calls.append(name)
                if name != 'lift_off_and_hover':
                    self.assertEqual(args[2], D, 'every move uses the spacing measured at startup')
                if name == fail_at:
                    raise RuntimeError('step failed')
                if name == 'pick_up_payload':
                    return picked_up
            return step
        for name in steps:
            main.__globals__[name] = fake(name)
        pair.land.side_effect = lambda **timing: calls.append(('land', timing))
        pair.finish.side_effect = lambda: calls.append('pair finish')
        pair.report_failure.side_effect = lambda error: calls.append(('failed', str(error)))
        if fail_at:
            error, reason = (ValueError, 'outside') if fail_at == 'preflight' else (RuntimeError, 'step failed')
            with self.assertRaisesRegex(error, reason):
                main()
        else:
            main()
        return calls

    def test_leader_runs_the_five_steps_in_order_then_finishes(self):
        self.assertEqual(self.run_main('drone1'), [
            'measure spacing', 'lift_off_and_hover', 'center_on_payload', 'pick_up_payload', 'search_for_drop_off',
            'deliver_to_drop_off', 'pair finish', 'drone finish'])
        self.assertEqual(self.timers, [], 'no simulated tags without sim arguments')

    def test_follower_only_runs_the_plans(self):
        self.assertEqual(self.run_main('drone2'), ['follower run', 'drone finish'])

    def test_unverified_pickup_finishes_after_landing_without_delivery(self):
        self.assertEqual(self.run_main('drone1', picked_up=False), [
            'measure spacing', 'lift_off_and_hover', 'center_on_payload', 'pick_up_payload',
            'pair finish', 'drone finish'])

    def test_sim_arguments_start_simulation_on_the_leader_only_and_steps_are_unchanged(self):
        argv = ['--sim-payload', '1.2', '3.0', '--sim-drop-off', '1.8', '3.2']
        self.assertEqual(self.run_main('drone1', argv=argv)[:6], [
            'measure spacing', 'check targets', 'lift_off_and_hover', 'center_on_payload',
            'pick_up_payload', 'search_for_drop_off'])
        self.assertEqual(self.check_targets.call_args[0][1:], ([(1.2, 2.), (1.2, 3.25), (1.8, 3.2)], D))
        self.assertEqual(len(self.timers), 1, 'only the tag simulation runs onboard')
        self.assertEqual(self.run_main('drone2', argv=argv), ['follower run', 'drone finish'])
        self.assertEqual(self.timers, [], 'the follower simulates nothing')
        self.check_targets.assert_not_called()

    def test_outside_simulated_route_reports_failure_before_takeoff(self):
        calls = self.run_main('drone1', fail_at='preflight', argv=['--sim-drop-off', '3.0', '3.2'])
        self.assertEqual(calls, ['measure spacing', 'check targets',
                                ('failed', 'outside the anchor outline'), 'drone finish'])
        self.assertEqual(self.timers, [])

    def test_bad_sim_arguments_are_refused_before_flight(self):
        for argv in (['--sim-payload', '1.0'], ['--sim-payload', 'nan', '2'],
                     ['--sim-drop-off', '1', 'inf'], ['--sim-payload', 'a', 'b']):
            with self.subTest(argv=argv), mock.patch('sys.stderr'):
                with self.assertRaises(SystemExit):
                    self.run_main('drone1', argv=argv)

    def test_log_starts_before_flight_and_closes_after_landing_even_on_failure(self):
        for role, fail_at in (('drone1', None), ('drone1', 'pick_up_payload'), ('drone2', None)):
            with self.subTest(role=role, fail_at=fail_at):
                calls = self.run_main(role, fail_at=fail_at, argv=['--log'])
                self.assertEqual(calls[0], 'log start')
                self.assertEqual(calls[-2:], ['drone finish', 'log close'])
                self.paths.shutdown.assert_called_once_with()
                self.assertEqual(len(self.log.add_source.call_args_list), 1, 'the handshake joins the snapshot')
        self.assertNotIn('log start', self.run_main('drone1'))

    def test_any_failed_step_tells_the_peer_before_landing_and_skips_the_rest(self):
        for step in ('center_on_payload', 'pick_up_payload', 'search_for_drop_off', 'deliver_to_drop_off'):
            with self.subTest(step=step):
                calls = self.run_main('drone1', fail_at=step)
                self.assertEqual(calls[-3:], [step, ('failed', 'step failed'), 'drone finish'])
                self.assertNotIn('pair finish', calls, 'the follower is not told the routine ended normally')


if __name__ == '__main__':
    unittest.main()
