"""Paired action blocks: plan params, shared durations and rejections, without ROS."""
import os
import runpy
import sys
import unittest
from types import ModuleType, SimpleNamespace as NS
from unittest import mock

SCRIPT = os.path.join(os.path.dirname(__file__), '..', 'PALS', 'actions.py')


class ActionsTest(unittest.TestCase):
    def setUp(self):
        self.role = 'drone1'
        coordination = ModuleType('coordination')
        coordination.Action, coordination.register = object, lambda cls: cls
        coordination.LEADER, coordination.identity = 'drone1', lambda: self.role
        with mock.patch.dict(sys.modules, {'coordination': coordination}):
            self.actions = runpy.run_path(SCRIPT)
        self.drone = NS(mode='DISARMED', voltage=16., ALTITUDE_SETTLE_SECONDS=1., MIN_START_V=15.2,
                        takeoff_seconds=lambda height: 1 + (height - .05) / .1,
                        _check_battery=lambda: None, _hold_pose=lambda local=False: None)

    def test_takeoff_plan_adds_a_settle_pad_and_rejects_unsafe_starts(self):
        takeoff = self.actions['Takeoff']()
        params = takeoff.prepare(self.drone, [.5])
        self.assertAlmostEqual(params[1], 1 + 4.5 + 3)
        takeoff.validate(self.drone, params)
        self.assertEqual(takeoff.duration(params), params[1])
        stale = mock.Mock(side_effect=RuntimeError('Fused position is missing/stale'))
        for change, bad, reason in [
                ({}, [1.2, 20], 'height'), ({}, [.5, 6], 'needs'), ({'mode': 'FLYING'}, params, 'disarmed'),
                ({'voltage': 15.}, params, 'battery'), ({'_hold_pose': stale}, params, 'stale')]:
            with self.subTest(reason=reason):
                with self.assertRaisesRegex((ValueError, RuntimeError), reason):
                    takeoff.validate(NS(**dict(vars(self.drone), **change)), bad)

    def test_land_plan_adds_a_pad_and_rejects_unsafe_starts(self):
        land = self.actions['Land']()
        drone = NS(mode='FLYING', landing_seconds=lambda: 4.)
        params = land.prepare(drone, [])
        self.assertEqual(params, [7.])
        land.validate(drone, params)
        self.assertEqual(land.duration(params), 7.)
        for change, bad, reason in [({}, [3.], 'needs'), ({'mode': 'DISARMED'}, params, 'in flight')]:
            with self.subTest(reason=reason):
                with self.assertRaisesRegex(ValueError, reason):
                    land.validate(NS(**dict(vars(drone), **change)), bad)

    def test_move_plan_assigns_sides_by_x_order_and_each_drone_checks_its_own_path(self):
        move = self.actions['MoveTo']()
        move.prepare.__globals__['nominal_separation'] = lambda: .762
        room = []
        leader = NS(mode='FLYING', room_xy=lambda: (1., 2.), peer_xy=lambda: (1.762, 2.),
                    check_in_room=room.append)
        params = move.prepare(leader, [2.381, 2])  # lower X: leader goes 1 m to x - d/2
        self.assertEqual(params[:4], [2.381, 2, .762, -1.])
        self.assertAlmostEqual(params[4], 1 / .05 + 3)
        move.validate(leader, params)
        self.assertEqual([tuple(round(v, 6) for v in p) for p in room[-1]], [(2., 2), (2.762, 2)])
        self.assertEqual(move.duration(params), params[4])
        self.role = 'drone2'
        follower = NS(mode='FLYING', room_xy=lambda: (1.762, 2.), peer_xy=lambda: (1., 2.),
                      check_in_room=room.append)
        move.validate(follower, params)  # same distance on the +D/2 side
        self.assertEqual(tuple(round(v, 6) for v in move._target(params)), (2.762, 2))
        far = NS(**dict(vars(follower), room_xy=lambda: (1.762, 1.)))
        outside = mock.Mock(side_effect=ValueError('(2.76, 2.00) is outside the anchor outline'))
        for drone, bad, reason in [
                (far, params, 'needs'), (follower, params[:2] + [.4] + params[3:], 'at least'),
                (NS(**dict(vars(follower), mode='HOVER')), params, 'in flight'),
                (NS(**dict(vars(follower), peer_xy=lambda: (2.5, 2.))), params, 'X order'),
                (NS(**dict(vars(follower), peer_xy=lambda: (1.7, 2.))), params, 'side by side'),
                (NS(**dict(vars(follower), check_in_room=outside)), params, 'outside')]:
            with self.subTest(reason=reason):
                with self.assertRaisesRegex(ValueError, reason):
                    move.validate(drone, bad)


if __name__ == '__main__':
    unittest.main()
