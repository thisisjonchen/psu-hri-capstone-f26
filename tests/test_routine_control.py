"""Routine hold integration with the real fusion/PID code and mocked ROS transport."""
import copy
import contextlib
import io
import json
import logging
import math
import os
import runpy
import sys
import unittest
from types import ModuleType, SimpleNamespace as NS
from unittest import mock

import test_fusion as fusion_helpers
from test_fusion import quaternion, twist
from test_ros_node import Pose, Stamp


class RosConsoleHandler(logging.StreamHandler):
    pass


class RoutineControlTest(unittest.TestCase):
    def setUp(self):
        self.fusion = fusion_helpers.FusionNodeTest()
        self.fusion.setUp()
        self.addCleanup(self.fusion.doCleanups)
        self.ros = self.fusion.ros
        self.ros.logerr = mock.Mock()
        self.ros.Timer = mock.Mock()
        self.ros.Duration = lambda seconds: seconds
        self.ros.is_shutdown = lambda: False
        sys.modules['pidrone_pkg.msg'].Battery = NS
        sys.modules['geometry_msgs.msg'].Pose = lambda: Pose().pose.pose
        sys.modules['geometry_msgs.msg'].Twist = twist
        sys.modules['std_msgs.msg'].Bool = lambda value: NS(data=value)
        self.nodes = ModuleType('rosnode')
        self.nodes.get_node_names = mock.Mock(return_value=[])
        roslogging = ModuleType('rosgraph.roslogging')
        roslogging.RosStreamHandler = RosConsoleHandler
        patch = mock.patch.dict(sys.modules, {
            'rosnode': self.nodes, 'rosgraph': ModuleType('rosgraph'),
            'rosgraph.roslogging': roslogging})
        patch.start()
        self.addCleanup(patch.stop)
        script = os.path.join(os.path.dirname(__file__), '..', 'src', 'flight', 'drone_controller.py')
        cls = runpy.run_path(script)['Drone']
        self.globals = cls.__init__.__globals__
        self.globals['time'] = NS(time=lambda: self.fusion.now, sleep=lambda _: None)
        self.drone = cls()
        self.drone.mode = 'ARMED'
        self.drone.mode_at = self.drone.height_at = self.fusion.now
        self.drone._fused_received(copy.deepcopy(self.fusion.messages['pidrone/localization/fused'][-1]))
        local = self.fusion.messages['pidrone/localization/odometry'][-1]
        self.drone._local_received(copy.deepcopy(local))

    def test_console_hides_only_empty_handshake_warning_and_preserves_saved_logs(self):
        console_output, saved_output = io.StringIO(), io.StringIO()
        console = RosConsoleHandler(console_output)
        saved = logging.StreamHandler(saved_output)
        rosout = logging.getLogger('rosout')
        error = ('connection from sender terminated before handshake header received. '
                 '0 bytes were received. Please check sender for additional details.')
        prefix = 'Inbound TCP/IP connection failed: '
        partial = error.replace('0 bytes', '12 bytes')
        with mock.patch.object(rosout, 'handlers', [console, saved]), \
                mock.patch.object(rosout, 'propagate', False), \
                mock.patch.object(rosout, 'level', logging.DEBUG):
            type(self.drone)()
            rosout.warning(prefix + '%s', error)
            rosout.warning(prefix + '%s', partial)
            rosout.warning('Control link stale')
            rosout.error(prefix + '%s', error)
        self.assertEqual(console_output.getvalue().splitlines(),
                         [prefix + partial, 'Control link stale', prefix + error])
        self.assertEqual(saved_output.getvalue().splitlines(),
                         [prefix + error, prefix + partial, 'Control link stale', prefix + error])

    def test_hold_uses_local_position_and_heading(self):
        drone = self.drone
        drone.lock_xy()
        self.assertEqual(drone.xy_anchor, (1, 2))
        self.assertFalse(self.fusion.messages['/pidrone/position_control'][-1].data)
        controller = self.fusion.controller()
        controller.position_control_callback(NS(data=True))
        start = drone.local_pose
        for offset, yaw, expected in [(.2, 0, (-.06, 0)),
                                      (1, math.pi / 2, (0, .1)),
                                      (1, math.pi / 4, (-.1 / math.sqrt(2), .1 / math.sqrt(2)))]:
            pose = copy.deepcopy(start)
            pose.pose.pose.position.x += offset
            q = pose.pose.pose.orientation
            q.x, q.y, q.z, q.w = quaternion(yaw=yaw)
            drone._local_received(pose)
            command = drone._xy_hold_command()
            self.assertAlmostEqual(command.linear.x, expected[0])
            self.assertAlmostEqual(command.linear.y, expected[1])
            self.assertEqual(command.linear.z, 0)
            state = copy.deepcopy(controller.current_state)
            state.pose_with_covariance.pose = pose.pose.pose
            controller.current_state_callback(state)
            controller.calc_error()
            self.assertAlmostEqual(controller.pid_error.x, command.linear.x)
            self.assertAlmostEqual(controller.pid_error.y, command.linear.y)
        drone.unlock_xy()
        self.assertIsNone(drone.xy_anchor)
        self.assertEqual(drone._xy_hold_command().linear.x, 0)

    def test_altitude_update_keeps_local_anchor_and_existing_pid_feedback(self):
        drone = self.drone
        drone.lock_xy()
        controller = self.fusion.controller()
        controller.position_control_callback(self.fusion.messages['/pidrone/position_control'][-1])
        pose = copy.deepcopy(drone.local_pose)
        pose.pose.pose.position.x += .2
        pose.pose.pose.position.z = 9  # Room Z does not replace the PID's ToF height.
        drone._local_received(pose)
        command = drone._xy_hold_command()
        controller.desired_twist_callback(command)
        drone._set_altitude(.5)
        controller.desired_pose_callback(self.fusion.messages['/pidrone/desired/pose'][-1])
        controller.desired_twist_callback(drone._xy_hold_command())
        controller.calc_error()
        self.assertEqual(drone.xy_anchor, (1, 2))
        self.assertEqual(controller.desired_position.z, .5)
        self.assertEqual(controller.current_position.z, .5)
        self.assertAlmostEqual(controller.desired_velocity.x, -.06)
        self.assertFalse(controller.position_control)

    def test_relative_move_tracks_local_target_through_heading_change(self):
        drone = self.drone
        drone.mode = 'FLYING'
        drone.height = .5
        drone.battery_at = self.fusion.now
        pose = copy.deepcopy(drone.local_pose)
        q = pose.pose.pose.orientation
        q.x, q.y, q.z, q.w = quaternion(yaw=math.pi/2)
        drone._local_received(pose)
        commands = []
        positions = iter([(1.061, 2), (1, 2.9), (1, 3)])

        def tick(seconds):
            command = self.fusion.messages['/pidrone/desired/twist'][-1]
            commands.append((command.linear.x, command.linear.y))
            self.fusion.now += seconds
            self.fusion.ros_now += seconds
            drone.mode_at = drone.height_at = self.fusion.now
            pose.header.stamp = Stamp(self.fusion.ros_now)
            # Keep the room target after turning, then approach with a sideways error.
            pose.pose.pose.position.x, pose.pose.pose.position.y = next(positions)
            q.x, q.y, q.z, q.w = quaternion(yaw=0)
            drone._local_received(pose)

        self.ros.sleep = tick
        drone.move(x=1, speed_limit=.06)
        self.assertEqual(len(commands), 3)
        self.assertGreater(commands[0][0], 0)
        self.assertAlmostEqual(commands[0][1], 0)
        self.assertLess(commands[1][0], 0)
        self.assertGreater(commands[1][1], .059)
        self.assertAlmostEqual(commands[1][0] / commands[1][1], -.061)
        self.assertAlmostEqual(commands[2][0], 0)
        self.assertGreater(commands[2][1], 0)
        self.assertLess(commands[2][1], commands[1][1])
        self.assertTrue(all(math.hypot(*command) <= .06 for command in commands))
        final = self.fusion.messages['/pidrone/desired/twist'][-1]
        self.assertEqual((final.linear.x, final.linear.y), (0, 0))
        commands[:] = []
        pose.pose.pose.position.x, pose.pose.pose.position.y = 1, 2
        q.x, q.y, q.z, q.w = quaternion(yaw=math.pi/2)
        drone._local_received(pose)
        positions = iter([(1.061, 2), (1, 2.9), (1, 3)])
        drone.move(x=1, speed_limit=None)
        self.assertAlmostEqual(commands[0][0], .5)
        self.assertAlmostEqual(commands[1][0] / commands[1][1], -.061)
        self.assertAlmostEqual(commands[2][1], .05)
        final = self.fusion.messages['/pidrone/desired/twist'][-1]
        self.assertEqual((final.linear.x, final.linear.y), (0, 0))
        self.fusion.ros_now += 1
        with self.assertRaisesRegex(RuntimeError, 'missing/stale'):
            drone.move(y=.2)

        def stationary_tick(seconds):
            self.fusion.now += seconds
            self.fusion.ros_now += seconds
            drone.mode_at = drone.height_at = drone.battery_at = self.fusion.now
            pose.header.stamp = Stamp(self.fusion.ros_now)
            drone._local_received(pose)
        self.ros.sleep = stationary_tick
        stationary_tick(0)
        with self.assertRaisesRegex(RuntimeError, 'No horizontal movement detected: 0.000 m'):
            drone.move_forward(.25, speed_limit=None)
        self.ros.logerr.assert_called_once()
        self.assertIn('No horizontal movement detected', str(self.ros.logerr.call_args.args[1]))
        final = self.fusion.messages['/pidrone/desired/twist'][-1]
        self.assertEqual((final.linear.x, final.linear.y), (0, 0))

    def test_hold_uses_odometry_when_room_pose_is_unavailable(self):
        drone = self.drone
        drone._fused_received(None)
        drone.lock_xy()
        self.assertEqual(drone.xy_frame, 'map')
        pose = copy.deepcopy(drone.local_pose)
        pose.pose.pose.position.x += .2
        drone._local_received(pose)
        self.assertAlmostEqual(math.hypot(drone._xy_hold_command().linear.x,
                                          drone._xy_hold_command().linear.y), .06)
        drone.unlock_xy()
        drone.mode, drone.height, drone.battery_at = 'FLYING', .5, self.fusion.now
        with self.assertRaisesRegex(RuntimeError, 'Fused position is missing/stale'):
            drone.move_to(1, 2.2, 'map')

    def test_room_hold_uses_the_commanded_target_through_a_pose_gap(self):
        drone = self.drone
        pose = copy.deepcopy(drone.fused_pose)
        q = pose.pose.pose.orientation
        q.x, q.y, q.z, q.w = quaternion()
        pose.pose.pose.position.x = 1.05
        drone._fused_received(pose)
        drone.lock_xy(room_target=(1, 2, 'map'))
        self.assertAlmostEqual(drone._xy_hold_command().linear.x, -.015)

        drone._fused_received(None)
        self.assertEqual(drone._xy_hold_command().linear.x, 0.)
        pose.pose.pose.position.x = 1.2
        drone._fused_received(pose)
        self.assertAlmostEqual(drone._xy_hold_command().linear.x, -.06)
        with self.assertRaisesRegex(RuntimeError, 'Hold target frame'):
            drone.lock_xy(room_target=(1, 2, 'other'))
        self.assertEqual(drone.xy_anchor, (1, 2))

    def test_hold_rejects_invalid_or_different_frame_pose(self):
        self.drone.lock_xy()
        for change in ('invalid', 'frame'):
            pose = copy.deepcopy(self.drone.local_pose)
            if change == 'invalid':
                pose.pose.pose.position.x = float('nan')
            else:
                pose.header.frame_id = 'different_room'
            self.drone._local_received(pose)
            with self.assertRaises(RuntimeError):
                self.drone._xy_hold_command()
            self.assertEqual(self.drone.xy_anchor, (1, 2))

    def test_odometry_gap_keeps_anchor_and_mode_through_altitude_changes_then_resumes(self):
        drone = self.drone
        drone.lock_xy()
        controller = self.fusion.controller()
        modes = self.fusion.messages['/pidrone/position_control']
        controller.position_control_callback(modes[-1])
        # A nonzero old error must not become an indefinite movement command.
        pose = copy.deepcopy(drone.local_pose)
        pose.pose.pose.position.x += .2
        drone._local_received(pose)
        self.assertAlmostEqual(drone._xy_hold_command().linear.x, -.06)
        self.fusion.ros_now += .45  # Within the 0.5 s velocity coast limit.
        self.assertAlmostEqual(drone._xy_hold_command().linear.x, -.06)
        self.assertEqual(drone.xy_anchor, (1, 2))
        self.fusion.ros_now += .1
        controller.local_ready_callback(NS(data=False))
        command = drone._xy_hold_command()
        self.assertEqual((command.linear.x, command.linear.y), (0, 0))
        self.assertFalse(modes[-1].data)
        controller.desired_twist_callback(command)
        controller.position_control_callback(modes[-1])
        mode_count = len(modes)

        # Altitude state remains available after UWB expires.
        state = copy.deepcopy(self.fusion.messages['pidrone/state'][-1])
        state.header.stamp = Stamp(self.fusion.ros_now)
        state.pose_with_covariance.pose.position.x += .05
        controller.current_state_callback(state)
        for sample in (pose, None, pose):
            drone._local_received(sample)
            command = drone._xy_hold_command()
            controller.desired_twist_callback(command)
            self.assertEqual(len(modes), mode_count, 'do not switch hold modes')
        drone._set_altitude(.15)
        controller.desired_pose_callback(self.fusion.messages['/pidrone/desired/pose'][-1])
        controller.calc_error()
        self.assertFalse(controller.position_control)
        self.assertAlmostEqual(controller.desired_position.z, .15)
        self.assertEqual(drone.xy_anchor, (1, 2))

        pose.header.stamp = Stamp(self.fusion.ros_now)
        drone._local_received(pose)
        command = drone._xy_hold_command()
        controller.position_control_callback(modes[-1])
        controller.desired_twist_callback(command)
        self.assertAlmostEqual(command.linear.x, -.06)
        self.assertFalse(controller.position_control)
        self.assertEqual(drone.xy_anchor, (1, 2))

    def test_initial_lock_requires_fresh_local_position(self):
        drone = self.drone
        self.fusion.ros_now += .7  # Grace is for an existing hold, not a new lock.
        with self.assertRaisesRegex(RuntimeError, 'missing/stale'):
            drone.lock_xy()
        drone._local_received(None)
        with self.assertRaisesRegex(RuntimeError, 'missing/stale'):
            drone.lock_xy()

    def test_landing_with_stale_local_position_keeps_hold_until_disarm(self):
        drone = self.drone
        drone.lock_xy()
        drone.mode = 'FLYING'
        drone.height, drone.ground_height = .25, .05
        self.fusion.ros_now += 1
        self.globals['Mode'] = lambda name: NS(mode=name)
        controller = self.fusion.controller()
        drone.landing_pub.publish = controller.landing_callback
        def mode_received(msg):
            drone._mode_received(msg)
            controller.current_mode_callback(msg)
        drone.mode_pub.publish = mode_received

        def tick(seconds):
            self.assertEqual(drone.xy_anchor, (1, 2))
            self.assertEqual(controller.altitude.landing_ground, .05)
            self.fusion.now += seconds
            self.fusion.ros_now += seconds
            drone.mode_at = drone.height_at = self.fusion.now
            drone.height = max(.05, drone.height - .02)

        self.ros.sleep = tick
        drone.land(hold_xy=True)
        self.assertEqual(drone.mode, 'DISARMED')
        self.assertIsNone(drone.xy_anchor)
        self.assertIsNone(controller.altitude.landing_ground)
        self.assertEqual([msg.data for msg in self.fusion.messages['/pidrone/position_control']],
                         [False])

        # A routine may disarm higher; an out-of-range request keeps the default threshold.
        def descend(seconds):
            self.fusion.now += seconds
            self.fusion.ros_now += seconds
            drone.mode_at = drone.height_at = self.fusion.now
            drone.height = max(.05, drone.height - .02)
        self.ros.sleep = descend
        for requested, expected in ((.15, .15), (.5, .10)):
            drone.mode, drone.height = 'FLYING', .26
            controller.current_mode = 'FLYING'
            drone.land(disarm_height=requested)
            self.assertEqual(drone.mode, 'DISARMED')
            self.assertTrue(expected - .02 < drone.height <= expected + 1e-9,
                            'disarmed at %.3f m for a %.2f m request' % (drone.height, requested))

        controller.landing_callback(NS(data=.05))
        self.assertIsNone(controller.altitude.landing_ground, 'ignore landing requests while disarmed')
        controller.current_mode = 'FLYING'
        for ground in (float('nan'), -.1, .5):
            controller.landing_callback(NS(data=ground))
            self.assertIsNone(controller.altitude.landing_ground)
        controller.landing_callback(NS(data=.05))
        controller.desired_pose_callback(NS(position=NS(x=0, y=0, z=.2)))
        self.assertIsNone(controller.altitude.landing_ground, 'manual altitude input cancels descent')

        drone.mode = 'FLYING'
        drone.height = .25
        def stuck(seconds):
            self.fusion.now += seconds
            drone.mode_at = drone.height_at = self.fusion.now
        self.ros.sleep = stuck
        with self.assertRaisesRegex(RuntimeError, 'Landing was not confirmed'):
            drone.land()
        self.assertEqual(drone.mode, 'FLYING', 'a landing timeout must not disarm in the air')

    def test_finish_preserves_disarm_and_manual_landing_recovery(self):
        drone = self.drone
        with mock.patch.object(drone, 'land') as land, \
                mock.patch.object(drone, 'disarm') as disarm, \
                mock.patch.object(self.ros, 'sleep', create=True) as sleep:
            for mode in ('DISARMED', 'ARMED', None):
                drone.mode = mode
                drone.finish()
                disarm.assert_called_once_with()
                land.assert_not_called()
                disarm.reset_mock()

            drone.mode = 'FLYING'
            for hold_xy in (False, True):
                drone.finish(hold_xy=hold_xy)
                land.assert_called_once_with(hold_xy=hold_xy, disarm_height=None)
                land.reset_mock()
            drone.finish(hold_xy=True, disarm_height=.15)
            land.assert_called_once_with(hold_xy=True, disarm_height=.15)
            land.reset_mock()
            disarm.assert_not_called()
            sleep.assert_not_called()

            land.side_effect = RuntimeError('range unavailable')

            def manual_recovery(seconds):
                disarm.assert_not_called()
                drone.heartbeat.shutdown.assert_not_called()
                # Stay alive through an intermediate mode until manual disarm.
                drone.mode = 'ARMED' if sleep.call_count == 1 else 'DISARMED'

            sleep.side_effect = manual_recovery
            drone.finish(hold_xy=True)
            land.assert_called_once_with(hold_xy=True, disarm_height=None)
            self.assertEqual(sleep.call_args_list, [mock.call(.5), mock.call(.5)])
            disarm.assert_not_called()
            drone.heartbeat.shutdown.assert_not_called()

    def test_heartbeat_stops_on_ros_shutdown_without_hiding_live_publish_failures(self):
        drone = self.drone
        self.ros.ROSException = type('ROSException', (Exception,), {})
        self.ros.on_shutdown.assert_any_call(drone.heartbeat.shutdown)
        callback = self.ros.Timer.call_args.args[1]
        with mock.patch.object(drone.heartbeat_pub, 'publish') as publish:
            callback(None)
            publish.assert_called_once()
            publish.reset_mock()
            self.ros.is_shutdown = lambda: True
            callback(None)
            publish.assert_not_called()
            self.ros.is_shutdown = lambda: False

            def close_during_publish(message):
                self.ros.is_shutdown = lambda: True
                raise self.ros.ROSException('publish() to a closed topic')

            publish.side_effect = close_during_publish
            callback(None)  # Shutdown raced the check; suppress only that error.
            self.ros.is_shutdown = lambda: False
            publish.side_effect = self.ros.ROSException('live transport failure')
            with self.assertRaisesRegex(self.ros.ROSException, 'live transport failure'):
                callback(None)
        drone.heartbeat.shutdown.assert_not_called()

    def advance_until(self, release_at=None):
        started = self.fusion.now
        self.drone.voltage = 16.
        self.drone.battery_at = self.drone.mode_at = self.drone.height_at = started

        def sleep(seconds):
            self.fusion.now += seconds
            self.drone.battery_at = self.drone.mode_at = self.drone.height_at = self.fusion.now
            if release_at is not None and self.fusion.now - started >= release_at:
                self.drone._start_received(None)
        self.globals['time'] = NS(time=lambda: self.fusion.now, sleep=sleep)

    def test_synchronized_start_posts_ready_and_ignores_an_earlier_start(self):
        drone = self.drone
        drone.mode = 'DISARMED'
        drone._start_received(None)  # From a previous run: must not release this one.
        self.advance_until(release_at=.5)
        drone.wait_for_start()
        ready = self.fusion.messages['/pidrone/routine/ready']
        self.assertTrue(2 <= len(ready) <= 4)  # 5 Hz for 0.5 s

    def test_no_start_or_mode_change_aborts_before_arming(self):
        drone = self.drone
        drone.mode = 'DISARMED'
        self.advance_until()
        with self.assertRaisesRegex(RuntimeError, 'No synchronized start within 30 s'):
            drone.wait_for_start()
        drone.mode = 'ARMED'
        with self.assertRaisesRegex(RuntimeError, 'Mode changed to ARMED'):
            drone.wait_for_start()
        drone.mode, drone.height, drone.ground_height = 'DISARMED', .05, .05
        drone.mode_pub.publish = mock.Mock()
        with self.assertRaisesRegex(RuntimeError, 'No synchronized start'):
            drone.takeoff()
        drone.mode_pub.publish.assert_not_called()
        drone.height_at = self.fusion.now - 2
        with self.assertRaisesRegex(RuntimeError, 'Downward range is missing/stale'):
            drone.wait_for_start()
        drone.mode_pub.publish.assert_not_called()

    def test_takeoff_can_continue_after_one_second_without_changing_altitude_target(self):
        drone = self.drone
        drone.wait_for_start = mock.Mock()
        self.globals['Mode'] = lambda name: NS(mode=name)
        drone.mode_pub.publish = drone._mode_received
        for delay, height, above in ((1.0, None, None), (None, None, None), (None, .6, None),
                                     (None, 1.2, .8)):
            with self.subTest(continue_after=delay, height=height, continue_above=above):
                target = .25 if height is None else height
                drone.mode, drone.height, drone.ground_height = 'DISARMED', .05, .05
                drone.voltage = 16.
                drone.battery_at = drone.mode_at = drone.height_at = self.fusion.now
                heights = iter([.10] * 20 if delay else [.3, .6, .79, .81, .9] if above
                               else [.10, .13, .40] + [target] * 15)  # outside the 0.10 m band
                observed = []
                flying_seconds = [0.]

                def tick(seconds):
                    self.fusion.now += seconds
                    self.fusion.ros_now += seconds
                    drone.battery_at = drone.mode_at = drone.height_at = self.fusion.now
                    pose = copy.deepcopy(drone.local_pose)
                    pose.header.stamp = Stamp(self.fusion.ros_now)
                    drone._local_received(pose)
                    if drone.mode == 'FLYING':
                        flying_seconds[0] += seconds
                        drone.height = next(heights)
                        observed.append(drone.height)

                self.ros.sleep = tick
                drone.takeoff(hold_xy=True, continue_after=delay, height=height, continue_above=above)
                self.assertEqual(drone.target_height, target)
                self.assertEqual(self.fusion.messages['/pidrone/desired/takeoff_height'][-1].data, target)
                self.assertEqual(drone.mode, 'FLYING')
                self.assertEqual(drone.xy_anchor, (1, 2))
                if above is not None:
                    self.assertEqual(drone.height, .81, 'continue at the first height past the threshold')
                elif delay is not None:
                    self.assertAlmostEqual(flying_seconds[0], 1.0)
                    self.assertEqual(drone.height, .10, 'do not wait for the old 0.20 m threshold')
                else:
                    self.assertEqual(drone.height, target)
                    self.assertGreaterEqual(observed.count(target), 11)

    def test_takeoff_allows_climb_and_settling_but_still_times_out(self):
        drone = self.drone
        drone.wait_for_start = mock.Mock()
        self.globals['Mode'] = lambda name: NS(mode=name)
        drone.mode_pub.publish = drone._mode_received
        for target, reaches_at in ((.75, 12.), (.75, None), (.25, None)):
            with self.subTest(target=target, reaches_at=reaches_at):
                timeout = 20.
                drone.mode, drone.height, drone.ground_height = 'DISARMED', .05, .05
                drone.voltage = 16.
                drone.battery_at = drone.mode_at = drone.height_at = self.fusion.now
                flying_seconds = [0.]

                def tick(seconds):
                    self.fusion.now += seconds
                    drone.battery_at = drone.mode_at = drone.height_at = self.fusion.now
                    if drone.mode == 'FLYING':
                        flying_seconds[0] += seconds
                        if reaches_at is not None and flying_seconds[0] >= reaches_at:
                            drone.height = target

                self.ros.sleep = tick
                if reaches_at is None:
                    message = 'did not settle within {:.1f} seconds'.format(timeout)
                    with self.assertRaisesRegex(RuntimeError, message):
                        drone.takeoff(height=target)
                    self.assertGreaterEqual(flying_seconds[0], timeout - 1e-6)
                    self.assertLess(flying_seconds[0], timeout + .11)
                else:
                    drone.takeoff(height=target)
                    self.assertGreaterEqual(flying_seconds[0], reaches_at + 1.)
                    self.assertLess(flying_seconds[0], timeout)
                self.assertEqual(drone.mode, 'FLYING', 'the routine owns landing after timeout')

    def test_takeoff_preflight_rejection_leaves_the_drone_disarmed(self):
        drone = self.drone
        drone.mode, drone.height, drone.ground_height = 'DISARMED', .05, .05
        drone.wait_for_start = mock.Mock()

        def reject():
            drone.wait_for_start.assert_called_once_with(hold_xy=True)
            raise RuntimeError('Continuous UWB unavailable')

        with self.assertRaisesRegex(RuntimeError, 'Continuous UWB unavailable'):
            drone.takeoff(hold_xy=True, before_arm=reject)
        self.assertEqual(self.fusion.messages['/pidrone/desired/mode'], [])
        self.assertEqual(self.fusion.messages['/pidrone/desired/takeoff_height'], [])

    def test_requested_takeoff_height_survives_mode_resets_without_canceling_ramp(self):
        for delivery in ('DISARMED', 'ARMED', 'FLYING'):
            with self.subTest(delivery=delivery):
                controller = self.fusion.controller()
                controller.current_position.z = .05
                for mode in ('DISARMED', 'ARMED', 'FLYING'):
                    controller.current_mode_callback(NS(mode=mode))
                    if mode == delivery:
                        controller.takeoff_height_callback(NS(data=.6))
                self.assertEqual(controller.desired_position.z, .6)
                ramp = controller.altitude.takeoff
                self.assertIsNotNone(ramp)
                for invalid in (0, -1, float('nan'), float('inf')):
                    controller.takeoff_height_callback(NS(data=invalid))
                self.assertEqual(controller.desired_position.z, .6)
                controller.altitude.step(.6, .05, 0, 1, ramp[0] + 1)
                self.assertAlmostEqual(controller.altitude.target, .05 + controller.altitude.takeoff_rate)
                controller.altitude.step(.6, .6, 0, 1, ramp[0] + 6)
                self.assertEqual(controller.altitude.target, .6)
                controller.current_mode_callback(NS(mode='DISARMED'))
                controller.current_mode_callback(NS(mode='ARMED'))
                self.assertEqual(controller.desired_position.z, controller.takeoff_height)

    def test_prototype_moves_after_timed_takeoff_and_lands_on_completion_or_failure(self):
        module = ModuleType('flight.drone_controller')
        module.Drone = mock.Mock()
        drone = module.Drone.return_value
        drone.mode = 'FLYING'
        drone.finish = type(self.drone).finish.__get__(drone)
        self.ros.init_node = mock.Mock()
        script = os.path.join(os.path.dirname(__file__), '..', 'src', 'routines', 'prototype_1.py')
        with mock.patch.dict(sys.modules, {'flight.drone_controller': module}), \
                mock.patch.object(sys, 'argv', [script, '--fly', '--distance', '.3']):
            main = runpy.run_path(script)['main']
            main()
            self.assertEqual([call[0] for call in drone.mock_calls],
                             ['ready', 'takeoff', 'unlock_xy',
                              'move_forward', 'lock_xy', 'land'])
            drone.takeoff.assert_called_once_with(
                hold_xy=True, continue_after=1.0)
            drone.move_forward.assert_called_once_with(.3, speed_limit=.5, timeout=15.)
            drone.reset_mock()
            drone.move_forward.side_effect = RuntimeError('movement failed')
            with self.assertRaisesRegex(RuntimeError, 'movement failed'):
                main()
            drone.land.assert_called_once_with(hold_xy=True, disarm_height=None)

    def test_hover_height_precedes_timed_hold_and_preserves_landing_on_failure(self):
        script = os.path.join(os.path.dirname(__file__), '..', 'src', 'routines', 'hover.py')
        for height, failed in [(None, False), (.5, False), (.5, True)]:
            with self.subTest(height=height, failed=failed):
                drone = mock.Mock(mode='FLYING', takeoff_height=.3)
                drone.finish = type(self.drone).finish.__get__(drone)
                if failed:
                    drone.takeoff.side_effect = RuntimeError('altitude did not settle')
                args = [script, '--fly', '--seconds', '10']
                if height is not None:
                    args += ['--height', str(height)]
                self.ros.init_node = mock.Mock()
                with mock.patch.dict(sys.modules, {'flight.drone_controller': NS(Drone=lambda: drone)}), \
                        mock.patch.object(sys, 'argv', args):
                    main = runpy.run_path(script)['main']
                    if failed:
                        with self.assertRaisesRegex(RuntimeError, 'altitude did not settle'):
                            main()
                        drone.hover.assert_not_called()
                    else:
                        main()
                        drone.hover.assert_called_once_with(10.)
                expected = [mock.call.ready(), mock.call.takeoff(hold_xy=True, height=height)]
                if not failed:
                    expected.append(mock.call.hover(10.))
                expected.append(mock.call.land(hold_xy=True, disarm_height=None))
                self.assertEqual(drone.mock_calls, expected)

    def test_invalid_hover_height_is_rejected_before_initializing_flight(self):
        script = os.path.join(os.path.dirname(__file__), '..', 'src', 'routines', 'hover.py')
        drone = mock.Mock()
        self.ros.init_node = mock.Mock()
        for height in ('0', '-.1', 'nan', 'inf'):
            with self.subTest(height=height), \
                    mock.patch.dict(sys.modules, {'flight.drone_controller': NS(Drone=drone)}), \
                    mock.patch.object(sys, 'argv', [script, '--fly', '--height', height]), \
                    contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as error:
                    runpy.run_path(script)['main']()
                self.assertEqual(error.exception.code, 2)
        self.ros.init_node.assert_not_called()
        drone.assert_not_called()

    def test_square_requires_continuous_uwb_and_stays_within_surveyed_layout(self):
        script = os.path.join(os.path.dirname(__file__), '..', 'src', 'routines', 'square.py')
        targets = [(x, y, 'map') for x, y in ((.5, 2.5), (1.5, 2.5), (1.5, 1.5),
                                             (.5, 1.5), (.5, 2.5), (1., 2.))]
        sys.modules['geometry_msgs.msg'].PoseStamped = lambda: NS(header=NS(), pose=Pose().pose.pose)
        sys.modules['nav_msgs.msg'].Path = lambda: NS(header=NS(), poses=[])
        for continuous, home_x, error in ((True, 1., None), (False, 1., 'requires continuous UWB'),
                                          (True, .45, 'inside the surveyed anchors')):
            with self.subTest(continuous=continuous, home_x=home_x):
                self.ros.Timer.reset_mock()
                drone = mock.Mock(mode='DISARMED')
                drone.room_position.return_value = (home_x, 2., 'map')

                def takeoff(hold_xy, height, before_arm):
                    self.assertTrue(hold_xy)
                    self.assertEqual(height, .75)
                    publish_path = self.ros.Timer.call_args.args[1]
                    publish_path(None)
                    before_arm()
                    drone.mode = 'FLYING'
                    publish_path(None)

                drone.takeoff.side_effect = takeoff
                positions = [NS(x=x, y=y, z=0.) for x, y in ((0, 0), (3, 0), (3, 4), (0, 4))]
                reports = [NS(header=NS(frame_id='map', stamp=Stamp(self.fusion.ros_now)),
                              anchor_ids=ids, positions=points)
                           for ids, points in (('ABC', positions[:3]), ('BCD', positions[1:]))]
                diagnostics = NS(status=[NS(name='fusion_localization', level=0,
                                             values=[NS(key='uwb_airborne_aiding', value=str(continuous))])])
                self.ros.wait_for_message = mock.Mock(side_effect=reports + [diagnostics])
                with mock.patch.dict(sys.modules, {'flight.drone_controller': NS(Drone=lambda: drone)}), \
                        mock.patch.object(sys, 'argv', [script, '--fly']):
                    main = runpy.run_path(script)['main']
                    if error:
                        with self.assertRaisesRegex(RuntimeError, error):
                            main()
                        self.assertEqual(drone.mode, 'DISARMED')
                        drone.move_to.assert_not_called()
                        drone.finish.assert_not_called()
                        self.assertEqual(self.fusion.messages['/pidrone/routine/path'], [])
                        self.ros.Timer.return_value.shutdown.assert_called_once()
                        continue
                    main()
                steps = [call for call in drone.mock_calls if call[0] in ('move_to', 'lock_xy', 'hover', 'finish')]
                expected = []
                for target, seconds in zip(targets, [1.] * 5 + [5.]):
                    expected.extend([mock.call.move_to(*target, speed_limit=.15),
                                     mock.call.lock_xy(room_target=target), mock.call.hover(seconds)])
                self.assertEqual(steps, expected + [mock.call.finish(hold_xy=True)])
                path, = self.fusion.messages['/pidrone/routine/path']
                self.assertEqual(path.header.frame_id, 'map')
                self.assertEqual([(p.pose.position.x, p.pose.position.y, p.header.frame_id)
                                  for p in path.poses], [targets[-1]] + targets)
                self.ros.Timer.return_value.shutdown.assert_called_once()

    def test_paired_out_and_back_uses_parallel_room_lanes_and_holds_xy_during_dip(self):
        script = os.path.join(os.path.dirname(__file__), '..', 'src', 'routines', 'out_and_back.py')
        sys.modules['geometry_msgs.msg'].PoseStamped = lambda: NS(header=NS(), pose=Pose().pose.pose)
        sys.modules['nav_msgs.msg'].Path = lambda: NS(header=NS(), poses=[])
        sys.modules['pidrone_pkg.msg'].PeerState = NS
        header = NS(frame_id='map', stamp=Stamp(self.fusion.ros_now))
        anchors = NS(header=header, anchor_ids=['A', 'B', 'C', 'D'],
                     positions=[NS(x=x, y=y, z=0.) for x, y in ((0, 0), (3, 0), (3, 4), (0, 4))])
        cases = (((1., 2.), (2., 2.), False, True, None), ((2., 2.), (1., 2.), True, True, None),
                 ((1., 2.), (2., 2.), False, False, 'preflight readiness'),
                 ((1., 2.), (1.5, 2.), False, True, 'side by side'),
                 ((1., 2.), (2., 2.2), True, True, 'side by side'),
                 ((1., 2.95), (2., 3.05), False, True, 'fit inside'),
                 ((1., 2.), (2., 2.), False, True, 'Flight mode changed while waiting for the peer heartbeat'),
                 ((1., 2.), (2., 2.), False, True, 'lost peer during outbound'))
        for (x, y), (other_x, other_y), paired, ready, error in cases:
            with self.subTest(home=(x, y), peer=(other_x, other_y), paired=paired):
                drone = mock.Mock(mode='DISARMED', ground_height=.06)
                sync = mock.Mock()
                drone.attach_mock(sync, 'sync')
                drone.room_position.return_value = (x, y, 'map')
                sender, receiver = ('drone2', 'drone1') if x == 1. else ('drone1', 'drone2')
                if paired:
                    self.fusion.params['/pidrone/coordination'] = {
                        'min_distance': .85, 'drone_id': receiver, 'peer_id': sender}
                else:
                    self.fusion.params.pop('/pidrone/coordination', None)
                peer = NS(header=header, drone_id=sender, recipient_id=receiver,
                          pose=NS(pose=NS(position=NS(x=other_x, y=other_y))))
                readiness = NS(header=header, paired=paired, ready=ready, mode='DISARMED', reason='test preflight')
                topics = {'/pidrone/localization/anchors': anchors,
                          '/pidrone/coordination/peer_preview': peer,
                          '/pidrone/coordination/preflight': readiness}
                self.ros.wait_for_message = lambda topic, _type, timeout: topics[topic]

                def subscribe(topic, _type, receive, callback_args, **_):
                    receive(topics[topic], callback_args)
                    return mock.Mock()

                self.ros.Subscriber = subscribe
                def takeoff(hold_xy, height, before_arm, check):
                    self.assertTrue(hold_xy)
                    self.assertEqual(height, .75)
                    before_arm()
                    check()
                    drone.mode = 'ARMED'
                    check()
                    drone.mode = 'FLYING'
                    check()
                    self.ros.Timer.call_args.args[1](None)

                drone.takeoff.side_effect = takeoff
                if error and error.startswith('Flight mode changed'):
                    def disarm_while_waiting():
                        if drone.mode == 'ARMED':
                            drone.mode = 'DISARMED'
                    sync.wait_for_heartbeat.side_effect = disarm_while_waiting
                if error == 'lost peer during outbound':
                    def arrive(stage, *_):
                        if stage == 'outbound':
                            raise RuntimeError(error)
                    sync.arrive.side_effect = arrive
                modules = {'flight.drone_controller': NS(Drone=lambda: drone),
                           'flight.routine_sync': NS(RoutineSync=lambda *_: sync)}
                with mock.patch.dict(sys.modules, modules), \
                        mock.patch.dict(os.environ, ROS_MASTER_URI='http://%s.local:11311' % receiver), \
                        mock.patch.object(sys, 'argv', [script, '--fly', '--run-id', 'test-run']):
                    main = runpy.run_path(script)['main']
                    if error:
                        with self.assertRaisesRegex(RuntimeError, error):
                            main()
                        if error == 'lost peer during outbound':
                            sync.abort.assert_called_once()
                            drone.finish.assert_called_once_with(hold_xy=True)
                            sync.close.assert_called_once()
                            drone.move_to_altitude.assert_not_called()
                        elif error.startswith('Flight mode changed'):
                            self.assertEqual(drone.mode, 'DISARMED')
                            drone.finish.assert_not_called()
                            drone.move_to.assert_not_called()
                        else:
                            drone.takeoff.assert_not_called()
                            drone.finish.assert_not_called()
                        continue
                    main()

                self.assertEqual(sync.wait_for_heartbeat.call_count, 2)
                sync.check.assert_called_once_with()
                home, far = (x, y, 'map'), (x, y + 1., 'map')
                movement = [call for call in drone.mock_calls if call[0] in
                            ('lock_xy', 'unlock_xy', 'move_to', 'move_to_altitude', 'sync.arrive', 'finish')]
                self.assertEqual(movement, [
                    mock.call.sync.arrive('preflight'),
                    mock.call.lock_xy(room_target=home), mock.call.sync.arrive('takeoff', drone.hover),
                    mock.call.unlock_xy(), mock.call.move_to(x, y + 1., 'map', speed_limit=.06, timeout=23.,
                                                            check=sync.check),
                    mock.call.lock_xy(room_target=far), mock.call.sync.arrive('outbound', drone.hover),
                    mock.call.move_to_altitude(.30, check=mock.ANY), mock.call.sync.arrive('dip', drone.hover),
                    mock.call.move_to_altitude(.75, check=mock.ANY), mock.call.sync.arrive('climb', drone.hover),
                    mock.call.unlock_xy(), mock.call.move_to(x, y, 'map', speed_limit=.06, timeout=23.,
                                                            check=sync.check),
                    mock.call.lock_xy(room_target=home), mock.call.sync.arrive('return', drone.hover),
                    mock.call.finish(hold_xy=True),
                ])
                path = self.fusion.messages['/pidrone/routine/path'][-1]
                self.assertEqual(path.header.frame_id, 'map')
                self.assertEqual([(p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in path.poses],
                                 [(x, y, .06), (x, y, .75), (x, y+1., .75), (x, y+1., .30),
                                  (x, y+1., .75), (x, y, .75), (x, y, .06)])

    def test_paired_preflight_waits_for_fresh_peer_without_replacing_its_timestamp(self):
        script = os.path.join(os.path.dirname(__file__), '..', 'src', 'routines', 'out_and_back.py')
        sys.modules['nav_msgs.msg'].Path = NS
        sys.modules['geometry_msgs.msg'].PoseStamped = NS
        sys.modules['pidrone_pkg.msg'].PeerState = NS
        sys.modules['std_msgs.msg'].String = NS
        callbacks = {}
        subscribers = [mock.Mock(), mock.Mock()]

        def subscribe(topic, _type, receive, callback_args, **_):
            callbacks[callback_args] = receive
            return subscribers[len(callbacks) - 1]

        self.ros.Subscriber = subscribe
        with mock.patch.dict(sys.modules, {'flight.drone_controller': NS(Drone=mock.Mock())}):
            wait_for_preflight = runpy.run_path(script)['wait_for_preflight']
        wait_for_preflight.__globals__['monotonic'] = lambda: self.fusion.ros_now
        pauses = []
        stale = NS(header=NS(stamp=Stamp(self.fusion.ros_now - .8)))
        within_preflight_limit = NS(header=NS(stamp=Stamp(self.fusion.ros_now - .45)))

        def sleep(seconds):
            self.fusion.ros_now += seconds
            pauses.append(seconds)
            header = NS(stamp=Stamp(self.fusion.ros_now))
            callbacks['preflight'](NS(header=header, ready=True, mode='DISARMED'), 'preflight')
            callbacks['peer_preview'](stale if len(pauses) < 4 else within_preflight_limit, 'peer_preview')

        self.ros.sleep = sleep
        self.assertIs(wait_for_preflight(.5, .75), within_preflight_limit)
        self.assertEqual(pauses, [.05] * 4)
        for subscriber in subscribers:
            subscriber.unregister.assert_called_once()

    def test_paired_stage_waits_for_fresh_completion_from_the_same_run(self):
        sys.modules['std_msgs.msg'].String = NS
        script = os.path.join(os.path.dirname(__file__), '..', 'src', 'flight', 'routine_sync.py')
        sync_class = runpy.run_path(script)['RoutineSync']
        stages = ('preflight', 'takeoff', 'inspect', 'finish')
        timing = {'state_timeout_s': .5, 'stage_loss_timeout_s': 1.5}
        sync = sync_class('this-run', stages, timing)
        sync.arrive.__func__.__globals__['monotonic'] = lambda: self.fusion.ros_now

        def report(completed, run_id='this-run', aborted=False, age=0.):
            sync.receive(NS(data=json.dumps({'run_id': run_id, 'stamp': self.fusion.ros_now - age,
                                             'completed': completed, 'aborted': aborted})))

        report(2)
        self.fusion.ros_now += .55
        self.assertEqual(sync.check(), -1)
        pauses = []

        def hover(seconds):
            pauses.append(seconds)
            self.fusion.ros_now += seconds
            report(2, run_id='old-run' if len(pauses) == 1 else 'this-run')

        sync.arrive('inspect', hover)
        self.assertEqual(pauses, [.1, .1])
        self.assertEqual(sync.check(), 2)

        def hover_with_slow_peer(seconds):
            self.fusion.ros_now += seconds
            report(2)

        with self.assertRaisesRegex(RuntimeError, 'did not finish paired stage: finish'):
            sync.arrive('finish', hover_with_slow_peer)
        self.fusion.ros_now += 1.
        report(2, aborted=True, age=.7)
        with self.assertRaisesRegex(RuntimeError, 'Peer aborted'):
            sync.check()

        sync = sync_class('this-run', stages, timing)
        report(2)
        self.fusion.ros_now += 1.51
        with self.assertRaisesRegex(RuntimeError, 'Lost paired routine progress.*1.50 s'):
            sync.check()

    def test_paired_takeoff_waits_for_a_fresh_heartbeat_with_a_deadline(self):
        sys.modules['std_msgs.msg'].String = NS
        script = os.path.join(os.path.dirname(__file__), '..', 'src', 'flight', 'routine_sync.py')
        timing = {'state_timeout_s': .5, 'stage_loss_timeout_s': 1.5}
        sync = runpy.run_path(script)['RoutineSync']('this-run', ('preflight',), timing)
        sync.wait_for_heartbeat.__func__.__globals__['monotonic'] = lambda: self.fusion.ros_now

        def report(age):
            sync.receive(NS(data=json.dumps({'run_id': 'this-run', 'stamp': self.fusion.ros_now - age,
                                             'completed': 0, 'aborted': False})))

        def sleep(seconds):
            self.fusion.ros_now += seconds
            report(.7)

        self.ros.sleep = sleep
        report(.7)
        with self.assertRaisesRegex(RuntimeError, 'No fresh peer heartbeat'):
            sync.wait_for_heartbeat()
        report(0.)
        sync.wait_for_heartbeat()

    def test_ready_uses_current_ground_height_and_rejects_legacy_publisher(self):
        self.drone.mode = 'DISARMED'
        self.nodes.get_node_names.return_value = ['/state_estimator', '/fusion']
        with self.assertRaisesRegex(RuntimeError, 'legacy /state_estimator'):
            self.drone.ready()
        self.nodes.get_node_names.return_value = ['/fusion']
        drone = self.drone
        for publisher in (drone.mode_pub, drone.twist_pub, drone.pose_pub, drone.landing_pub, drone.takeoff_pub,
                          drone.position_mode_pub, drone.heartbeat_pub):
            publisher.get_num_connections = lambda: 1
        drone.voltage, drone.battery_at = 16, self.fusion.now
        self.globals['time'].sleep = mock.Mock(side_effect=AssertionError('Unexpected readiness wait'))
        for height in (.065, .04, .063):
            drone.height = height
            drone.ready()
            self.assertEqual(drone.ground_height, height)
        self.globals['time'].sleep.assert_not_called()
        self.assertEqual(self.fusion.messages['/pidrone/desired/mode'], [])

    def test_absolute_waypoint_keeps_room_target_and_checks_reference_during_motion(self):
        drone = self.drone
        drone.mode, drone.height = 'FLYING', .5
        drone.battery_at = self.fusion.now
        pose = copy.deepcopy(drone.fused_pose)
        pose.pose.pose.orientation.x, pose.pose.pose.orientation.y, pose.pose.pose.orientation.z, pose.pose.pose.orientation.w = quaternion(yaw=math.pi / 2)
        drone._fused_received(pose)
        commands = []
        def tick(seconds):
            command = self.fusion.messages['/pidrone/desired/twist'][-1]
            commands.append((command.linear.x, command.linear.y))
            pose.pose.pose.position.y += .1
            drone._fused_received(pose)
        self.ros.sleep = tick
        check = mock.Mock()
        drone.move_to(1, 2.2, 'map', check=check)
        self.assertTrue(all(x > 0 and abs(y) < 1e-8 for x, y in commands))
        self.assertGreaterEqual(check.call_count, 2)
        with self.assertRaisesRegex(RuntimeError, 'Waypoint frame'):
            drone.move_to(1, 2.2, 'other')
        with self.assertRaisesRegex(RuntimeError, 'room changed'):
            drone.move_to(1, 3, 'map', check=mock.Mock(side_effect=RuntimeError('room changed')))
        final = self.fusion.messages['/pidrone/desired/twist'][-1]
        self.assertEqual((final.linear.x, final.linear.y), (0, 0))
        # A stalled mission move (e.g. a slow start, or a caught payload) keeps flying toward
        # its target until its time limit instead of giving up after 3 s; strict moves still stop.
        clock = [self.fusion.now]
        self.globals['time'] = NS(time=lambda: clock[0], sleep=lambda _: None)
        def stalled(seconds):
            clock[0] += seconds
            drone.mode_at = drone.height_at = drone.battery_at = clock[0]
        self.ros.sleep = stalled
        started = clock[0]
        self.assertFalse(drone.move_to(1, 3, 'map', timeout=10., strict=False))
        self.assertGreaterEqual(clock[0] - started, 10.)
        with self.assertRaisesRegex(RuntimeError, 'No horizontal movement'):
            drone.move_to(1, 3, 'map')
        def mode_changed(seconds):
            stalled(seconds)
            drone.mode = 'ARMED'
        self.ros.sleep = mode_changed
        with self.assertRaisesRegex(RuntimeError, 'Flight mode changed'):
            drone.move_to(1, 3, 'map', strict=False)

    def test_payload_mission_follows_coordinator_phases_and_lands_when_silent(self):
        sys.modules['std_msgs.msg'].String = lambda data='': NS(data=data)
        script = os.path.join(os.path.dirname(__file__), '..', 'src', 'routines', 'payload_mission.py')
        mission = runpy.run_path(script)
        parse = mission['parse_command']
        base = dict(drone='drone1', mission='m', seq=1, phase='SWEEP', window_s=20.)
        move = dict(base, action='MOVE', x=1., y=2., frame='map', speed=.03)
        self.assertEqual(parse(json.dumps(move), 'drone1'), move)
        for bad in (dict(move, drone='drone2'), dict(move, speed=.5), dict(move, frame=''),
                    dict(move, action='FLIP'), dict(base, action='ALTITUDE', z=3.), dict(move, window_s=0)):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                parse(json.dumps(bad), 'drone1')

        hold = dict(base, seq=2, phase='VERIFY', action='HOLD')
        land = dict(base, seq=3, phase='LAND', action='LAND')
        state = {'command': move, 'age': 0.}
        link = NS(latest=lambda: (state['command'], state['age']), report=mock.Mock())
        def moving(*args, **kwargs):
            state['command'] = hold  # The coordinator's time limit expires mid-move.
            kwargs['check']()
        def hovering(seconds):
            state['command'] = land
        drone = mock.Mock()
        drone.move_to.side_effect, drone.hover.side_effect = moving, hovering
        mission['follow'](drone, link, 3.)
        self.assertEqual([call[0] for call in drone.mock_calls], ['unlock_xy', 'move_to', 'lock_xy', 'hover'])
        drone.move_to.assert_called_once_with(1., 2., 'map', speed_limit=.03, timeout=20.,
                                              check=mock.ANY, strict=False)
        self.assertEqual([call[0][1] for call in link.report.call_args_list],
                         ['running', 'preempted', 'running', 'done', 'landing'])
        state.update(command=hold, age=5.)
        with self.assertRaisesRegex(RuntimeError, 'silent'):
            mission['follow'](drone, link, 3.)


if __name__ == '__main__':
    unittest.main()
