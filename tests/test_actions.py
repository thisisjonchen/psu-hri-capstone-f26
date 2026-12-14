"""Paired action blocks: plan params, shared durations and rejections, without ROS."""
import os
import runpy
import sys
import unittest
from types import ModuleType
from unittest import mock

from contracts import drone as fake_drone

SCRIPT = os.path.join(os.path.dirname(__file__), '..', 'src', 'flight', 'actions.py')


class ActionsTest(unittest.TestCase):
    def setUp(self):
        self.role = 'drone1'
        coordination = ModuleType('coordination')
        coordination.Action, coordination.register = object, lambda cls: cls
        coordination.LEADER, coordination.identity = 'drone1', lambda: self.role
        with mock.patch.dict(sys.modules, {'flight.coordination': coordination}):
            self.actions = runpy.run_path(SCRIPT)
        self.drone = fake_drone(mode='DISARMED', voltage=16., altitude_settle=1., min_start_v=15.2,
                               ARM_SECONDS=1., TAKEOFF_TIMEOUT_SECONDS=20., PLAN_POSE_SECONDS=2.,
                        takeoff_seconds=lambda height: 1 + (height - .05) / .1,
                        _check_battery=lambda require_fresh=False: None, _hold_pose=lambda local=False, max_age=None: self.assertEqual(max_age, 2.))

    def test_takeoff_plan_allows_the_solo_takeoff_window_and_rejects_unsafe_starts(self):
        takeoff = self.actions['Takeoff']()
        for height in (.2, 1.25):
            params = takeoff.prepare(self.drone, [height])
            self.assertEqual(params[1], 1 + 20)
            takeoff.validate(self.drone, params)
            self.assertEqual(takeoff.duration(params), params[1])
        stale = mock.Mock(side_effect=RuntimeError('Fused position is missing/stale'))
        for change, bad, reason in [
                ({}, [0, 20], 'positive'), ({}, [-.1, 20], 'positive'),
                ({}, [float('nan'), 20], 'params'), ({}, [float('inf'), 20], 'params'),
                ({}, [.5, 6], 'needs'), ({'mode': 'FLYING'}, params, 'disarmed'),
                ({'voltage': 15.}, params, 'battery'), ({'_hold_pose': stale}, params, 'stale')]:
            with self.subTest(reason=reason):
                with self.assertRaisesRegex((ValueError, RuntimeError), reason):
                    takeoff.validate(fake_drone(**dict(vars(self.drone), **change)), bad)

    def test_land_plan_adds_a_pad_and_rejects_unsafe_starts(self):
        land = self.actions['Land']()
        drone = fake_drone(mode='FLYING', landing_seconds=lambda: 4.)
        params = land.prepare(drone, [])
        self.assertEqual(params, [4. + land.PAD_S])
        land.validate(drone, params)
        self.assertEqual(land.duration(params), params[0])
        for change, bad, reason in [({}, [3.], 'needs'), ({'mode': 'DISARMED'}, params, 'in flight')]:
            with self.subTest(reason=reason):
                with self.assertRaisesRegex(ValueError, reason):
                    land.validate(fake_drone(**dict(vars(drone), **change)), bad)

    def test_pick_up_is_one_plan_with_a_fixed_timeline_each_drone_checks_its_share(self):
        pick_up = self.actions['PickUp']()
        room = []
        leader = fake_drone(mode='FLYING', PLAN_POSE_SECONDS=2., target_height=.75, check_in_room=room.append,
                            room_xy=lambda max_age: (1.11, .8), peer_xy=lambda max_age: (1.89, .8))
        # Midpoint to (1.5, 2.5): each drone sweeps 1.7 m straight ahead (+Y).
        params = pick_up.prepare(leader, [1.5, 2.5, .78, .2, 1.25, .2, .15, .5])
        self.assertEqual(params[:6], [1.5, 2.5, .78, -1., .2, 1.25])
        lower, sweep, climb, pause = params[6:]
        self.assertAlmostEqual(lower, .55 / .15)
        self.assertAlmostEqual(sweep, 1.7 / .2)
        self.assertAlmostEqual(climb, 1.05 / .15)
        self.assertEqual(pause, .5)
        self.assertAlmostEqual(pick_up.duration(params), lower + sweep + climb + 1.5)
        times, end = pick_up.times(100., params)
        self.assertEqual(len(times), 6)
        self.assertAlmostEqual(times[1], 100 + lower)
        self.assertAlmostEqual(times[2], times[1] + .5, msg='pause after lowering')
        self.assertAlmostEqual(times[4], times[3] + .5, msg='pause after the sweep')
        self.assertAlmostEqual(end, times[5] + .5, msg='pause after the climb')
        self.assertAlmostEqual(end, 100 + pick_up.duration(params))
        pick_up.validate(leader, params)
        self.assertEqual(room[-1], [(1.5 - .39, 2.5), (1.5 + .39, 2.5)])
        # The follower runs the same plan from the other side.
        self.role = 'drone2'
        follower = fake_drone(**dict(vars(leader), room_xy=lambda max_age: (1.89, .8), peer_xy=lambda max_age: (1.11, .8)))
        pick_up.validate(follower, params)
        for change, bad, reason in [
                ({}, params[:6] + [lower, sweep, climb, 6.], 'pauses'),
                ({}, params[:4] + [-.1] + params[5:], 'low height'),
                ({}, params[:5] + [0] + params[6:], 'high height'),
                ({}, params[:5] + [float('nan')] + params[6:], 'params'),
                ({'target_height': 1.0}, params, 'over 0.2 m/s'),          # its own descent would be too fast
                ({'room_xy': lambda max_age: (1.89, -1.)}, params, 'sweep needs'),  # too far to sweep in time
                ({'mode': 'HOVER'}, params, 'in flight'),
                ({'room_xy': lambda max_age: (.5, .8)}, params, 'X order')]:
            with self.subTest(reason=reason):
                with self.assertRaisesRegex(ValueError, reason):
                    pick_up.validate(fake_drone(**dict(vars(follower), **change)), bad)
        for bad, reason in [([1.5, 2.5, .78, .4, .75, .3, .15, .5], 'sweep speed'),
                            ([1.5, 2.5, .78, .4, .75, .2, .25, .5], 'vertical speed')]:
            with self.subTest(reason=reason):
                with self.assertRaisesRegex(ValueError, reason):
                    pick_up.prepare(leader, bad)

    def test_move_plan_assigns_sides_by_x_order_and_targets_ignore_drift(self):
        move = self.actions['MoveTo']()
        room = []
        leader = fake_drone(mode='FLYING', PLAN_POSE_SECONDS=2., room_xy=lambda max_age: self.assertEqual(max_age, 2.) or (1., 2.), peer_xy=lambda max_age: self.assertEqual(max_age, 2.) or (1.762, 2.),
                    check_in_room=room.append)
        params = move.prepare(leader, [2.381, 2, .762])  # lower X: leader goes 1 m to x - d/2
        self.assertEqual(params[:5], [2.381, 2, .762, -1., .2], 'the plan carries the 0.20 m/s cap')
        self.assertAlmostEqual(params[5], 1 / .2 + move.SETTLE_PAD_S, msg='deadline: path at the cap + pad')
        self.assertTrue(move.finishes_early, 'done once both drones arrive')
        move.validate(leader, params)
        self.assertEqual([tuple(round(v, 6) for v in p) for p in room[-1]], [(2., 2), (2.762, 2)])
        self.assertEqual(move.duration(params), params[5])
        slow = move.prepare(leader, [2.381, 2, .762, .025])  # 1 m at 0.025 m/s
        self.assertAlmostEqual(slow[5], 40 + move.SETTLE_PAD_S)
        self.assertEqual(slow[:5], params[:4] + [.025])
        # Out of formation: the peer drifted 0.26 m toward the leader, so its path is the longer one.
        drifted = fake_drone(**dict(vars(leader), peer_xy=lambda max_age: self.assertEqual(max_age, 2.) or (1.5, 2.)))
        timed = move.prepare(drifted, [2.381, 2, .762])
        self.assertAlmostEqual(timed[5], 1.262 / .2 + move.SETTLE_PAD_S, msg='timed by the longer path')
        self.assertEqual(timed[:4], params[:4], 'targets do not depend on where the drones are')
        for speed in (0., -.05, .251, float('nan'), float('inf')):
            with self.subTest(speed=speed):
                with self.assertRaisesRegex(ValueError, 'speed'):
                    move.prepare(leader, [2.381, 2, .762, speed])
        self.role = 'drone2'
        follower = fake_drone(mode='FLYING', PLAN_POSE_SECONDS=2., room_xy=lambda max_age: self.assertEqual(max_age, 2.) or (1.762, 2.), peer_xy=lambda max_age: self.assertEqual(max_age, 2.) or (1., 2.),
                      check_in_room=room.append)
        move.validate(follower, params)  # same distance on the +D/2 side
        self.assertEqual(tuple(round(v, 6) for v in move._target(params)), (2.762, 2))
        far = fake_drone(**dict(vars(follower), room_xy=lambda max_age: self.assertEqual(max_age, 2.) or (1.762, 1.)))
        move.validate(far, params)  # 1.25 m off its 1 m path: it still flies to its target
        outside = mock.Mock(side_effect=ValueError('(2.76, 2.00) is outside the anchor outline'))
        for drone, bad, reason in [
                (follower, params[:2] + [.4] + params[3:], 'at least'),
                (follower, params[:4] + [.3] + params[5:], 'speed'),
                (follower, params[:5], 'params are'),
                (fake_drone(**dict(vars(follower), mode='HOVER')), params, 'in flight'),
                (fake_drone(**dict(vars(follower), peer_xy=lambda max_age: self.assertEqual(max_age, 2.) or (2.5, 2.))), params, 'X order'),
                (fake_drone(**dict(vars(follower), peer_xy=lambda max_age: self.assertEqual(max_age, 2.) or (1.7, 2.))), params, 'side by side'),
                (fake_drone(**dict(vars(follower), check_in_room=outside)), params, 'outside')]:
            with self.subTest(reason=reason):
                with self.assertRaisesRegex(ValueError, reason):
                    move.validate(drone, bad)

    def test_spacing_is_measured_on_the_ground_and_must_allow_move_to(self):
        measure = self.actions['measure_spacing']
        self.assertEqual(measure(fake_drone(mode='DISARMED', peer_distance=lambda: .762)), .762)
        for drone, reason in [(fake_drone(mode='FLYING', peer_distance=lambda: .762), 'ground'),
                              (fake_drone(mode='DISARMED', peer_distance=lambda: .45), 'at least 0.5')]:
            with self.subTest(reason=reason):
                with self.assertRaisesRegex((ValueError, RuntimeError), reason):
                    measure(drone)

    def test_altitude_plan_times_the_leader_change_and_each_drone_checks_its_own(self):
        alt = self.actions['MoveToAltitude']()
        leader = fake_drone(mode='FLYING', target_height=.75)
        params = alt.prepare(leader, [.4])
        self.assertEqual(params[0], .4)
        self.assertAlmostEqual(params[1], .35 / .10 + alt.SETTLE_PAD_S)
        alt.validate(leader, params)
        self.assertEqual(alt.duration(params), params[1])
        alt.validate(fake_drone(mode='FLYING', target_height=.80), params)  # 0.40 m in 3.5 s = 0.114 m/s
        for height in (.2, 1.25):
            alt.validate(leader, alt.prepare(leader, [height]))
        for drone, bad, reason in [
                (fake_drone(mode='FLYING', target_height=.85), params, 'needs'),  # 0.45 m in 3.5 s
                (leader, [0, 20], 'positive'), (leader, [-.1, 20], 'positive'),
                (leader, [.4, 2.9], 'time'), (leader, [.4, 61], 'time'),
                (leader, [float('nan'), 10], 'params'), (leader, [.4], 'params'),
                (fake_drone(mode='HOVER', target_height=.75), params, 'in flight')]:
            with self.subTest(reason=reason, bad=bad):
                with self.assertRaisesRegex(ValueError, reason):
                    alt.validate(drone, bad)
        with self.assertRaisesRegex(ValueError, 'takes'):
            alt.prepare(leader, [.4, 1])


if __name__ == '__main__':
    unittest.main()
