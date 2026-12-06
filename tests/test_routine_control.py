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

from contracts import drone_mock

import test_fusion as fusion_helpers
from test_fusion import quaternion, twist
from localization.fusion import rotate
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
        msgs = sys.modules['pidrone_pkg.msg']
        msgs.Battery = msgs.PeerState = msgs.AnchorLayout = msgs.TagMap = NS
        msgs.TagTable = lambda: NS(header=NS())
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

    def enable_paths(self):
        self.ros.ROSException = type('ROSException', (Exception,), {})
        sys.modules['geometry_msgs.msg'].PoseStamped = lambda: NS(header=NS(), pose=Pose().pose.pose)
        sys.modules['nav_msgs.msg'].Path = lambda: NS(header=NS(), poses=[])
        script = os.path.join(os.path.dirname(__file__), '..', 'src', 'flight', 'room_course.py')
        self.drone.routine_path = runpy.run_path(script)['RoutinePath'](self.drone)
        self.addCleanup(self.drone.routine_path.shutdown)
        return self.fusion.messages['/pidrone/routine/path']

    def path_points(self, path):
        self.assertEqual(path.header.frame_id, 'map')
        return [(p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in path.poses]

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

    def peer_state(self, drone_id='drone2', xy=(3, 2), tags=(), attached=False):
        frame = self.drone.fused_pose.header.frame_id
        return NS(drone_id=drone_id, header=NS(frame_id=frame),
                  pose=NS(pose=NS(position=NS(x=xy[0], y=xy[1], z=.5))),
                  tags=NS(tag_ids=[t[0] for t in tags], tag_x=[t[1] for t in tags],
                          tag_y=[t[2] for t in tags], tag_observed=[Stamp(t[3]) for t in tags],
                          payload_attached=attached))

    def test_tag_table_keeps_newest_reading_and_leader_places_attached_payload(self):
        drone, now = self.drone, self.ros.get_time()
        frame = drone.fused_pose.header.frame_id
        camera = lambda tag_id, x, observed: drone._tag_map_received(NS(
            header=NS(frame_id=frame), tag_ids=[tag_id], positions=[NS(x=x, y=1, z=0)],
            observed=[Stamp(observed)]))
        camera(0, 9, now - 1)  # mapped before this run
        with self.assertRaisesRegex(RuntimeError, 'not been located'):
            drone.tag_xy(0)
        camera(0, 1., now + 1)
        drone._peer_received(self.peer_state(tags=[(0, 1.5, 1, now + 2), (1, 4, 5, now + 1)]))
        self.assertEqual((drone.tag_xy(0), drone.tag_xy(1)), ((1.5, 1), (4, 5)))
        camera(0, 1.2, now + 1.5)
        self.assertEqual(drone.tag_xy(0), (1.5, 1), 'an older reading never replaces a newer one')
        drone._peer_received(NS(**dict(vars(self.peer_state(tags=[(1, 0, 0, now + 9)])), header=NS(frame_id='other'))))
        self.assertEqual(drone.tags[1][:2], (4, 5), 'another frame is ignored')
        drone._peer_received(self.peer_state())

        # Leader: attaching places the payload at the pair's midpoint; sightings cannot move it.
        midpoint = ((drone.room_xy()[0] + 3) / 2, (drone.room_xy()[1] + 2) / 2)
        drone.set_payload_attached()
        self.assertEqual(drone.tag_xy(0), midpoint)
        camera(0, 7, now + 50)
        drone._peer_received(self.peer_state(tags=[(0, 8, 8, now + 60)]))
        self.assertEqual(drone.tag_xy(0), midpoint)
        drone._publish_tags(None)
        table = self.fusion.messages['/pidrone/coordination/tags'][-1]
        self.assertEqual((table.tag_ids, table.tag_x[0], table.payload_attached), ([0, 1], midpoint[0], True))
        drone._mode_received(NS(mode='DISARMED'))
        self.assertFalse(drone.payload_attached or drone.carrying, 'landing releases the payload')

        # Follower: adopts the leader's flag and payload position, ignores its own payload sightings.
        drone._peer_received(self.peer_state('drone1', tags=[(0, 2, 2, now + 70)], attached=True))
        camera(0, 6, now + 80)
        self.assertEqual((drone.payload_attached, drone.tag_xy(0)), (True, (2, 2)))
        with mock.patch.object(drone, 'record') as record:
            drone.set_tag(1, 2.5, 3)
            first = drone.tags[1][2]
            self.fusion.ros_now += .1
            drone.set_tag(1, 2.5, 3)  # the same placement again (simulated tags repeat at 10 Hz)
            self.assertGreater(drone.tags[1][2], first, 'a repeat still refreshes the sighting time')
            drone.set_tag(1, 2.6, 3)
        self.assertEqual(drone.tag_xy(1), (2.6, 3))
        self.assertEqual([(c[1]['x'], c[1]['y']) for c in record.call_args_list], [(2.5, 3), (2.6, 3)],
                         'only new placements are logged')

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
        # The positions below test the approach slowdown, which needs a tolerance under 0.12 m
        # (move_gain 0.5 x 0.12 m reaches the 0.06 m/s limit); routines fly with a looser one.
        drone.move_tolerance = .06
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
        self.fusion.ros_now += drone.SENSOR_LOSS_SECONDS + .5  # A new lock rides out a gap only up to SENSOR_LOSS_SECONDS.
        with self.assertRaisesRegex(RuntimeError, 'missing/stale'):
            drone.lock_xy()
        drone._local_received(None)
        with self.assertRaisesRegex(RuntimeError, 'missing/stale'):
            drone.lock_xy()

    def test_landing_with_stale_local_position_keeps_hold_until_disarm(self):
        drone = self.drone
        paths = self.enable_paths()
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
        self.assertAlmostEqual(drone.landing_seconds(), .05 / .15 + .1 / .1 + 1)
        drone.land(hold_xy=True)
        self.assertEqual(self.path_points(paths[-1]), [(1., 2., .25), (1., 2., .05)])
        count = len(paths)
        drone.routine_path.publish(None)
        self.assertEqual(len(paths), count, 'disarmed drones stop announcing their route')
        self.assertEqual(drone.mode, 'DISARMED')
        self.assertIsNone(drone.xy_anchor)
        self.assertIsNone(controller.altitude.landing_ground)
        self.assertEqual([msg.data for msg in self.fusion.messages['/pidrone/position_control']],
                         [False])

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

        # Stalled 8 cm above the floor: touchdown after 1 s without a new lowest height.
        drone.height = .13
        check = mock.Mock()
        started = self.fusion.now
        drone.land(check=check)
        self.assertEqual(drone.mode, 'DISARMED')
        self.assertAlmostEqual(self.fusion.now - started, 1.0, delta=.11)
        self.assertTrue(check.called)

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
                land.assert_called_once_with(hold_xy=hold_xy)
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
            land.assert_called_once_with(hold_xy=True)
            self.assertEqual(sleep.call_args_list, [mock.call(.5), mock.call(.5)])
            disarm.assert_not_called()
            drone.heartbeat.shutdown.assert_not_called()

    def test_heartbeat_stops_on_ros_shutdown_without_hiding_live_publish_failures(self):
        drone = self.drone
        self.ros.ROSException = type('ROSException', (Exception,), {})
        self.ros.on_shutdown.assert_any_call(drone.heartbeat.shutdown)
        callback = self.ros.Timer.call_args_list[0].args[1]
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

    def test_peer_distance_averages_the_horizontal_distance_for_one_second(self):
        drone, clock = self.drone, [0.]
        self.globals['time'] = NS(time=lambda: clock[0], sleep=lambda s: clock.__setitem__(0, clock[0] + s))
        drone.room_xy = lambda: (1., 2.)
        readings = []
        drone.peer_xy = lambda: readings.append(clock[0]) or (1.6 + .02 * (len(readings) % 2), 2.8)
        self.assertAlmostEqual(drone.peer_distance(), 1., delta=.01)  # 0.6-0.62 m in X, 0.8 m in Y
        self.assertGreaterEqual(len(readings), 10)
        self.assertAlmostEqual(readings[-1], 1., delta=.11)
        drone.peer_xy = mock.Mock(side_effect=RuntimeError('Peer position is missing/stale'))
        with self.assertRaisesRegex(RuntimeError, 'stale'):
            drone.peer_distance()

    def test_paired_blocks_plan_and_check_against_the_real_drone(self):
        """The action blocks on the real Drone, not a double: a renamed attribute fails here."""
        sys.modules['pidrone_pkg.msg'].Plan = sys.modules['pidrone_pkg.msg'].PlanStatus = NS
        sys.modules['std_msgs.msg'].Float64 = NS
        script = os.path.join(os.path.dirname(__file__), '..', 'src', 'flight', 'actions.py')
        with mock.patch.dict(sys.modules), \
                mock.patch.dict(os.environ, {'ROS_MASTER_URI': 'http://drone1.local:11311'}):
            actions = runpy.run_path(script)
        drone, now = self.drone, self.fusion.now
        x, y = drone.room_xy()
        drone._anchors_received(NS(header=NS(frame_id=drone.fused_pose.header.frame_id), anchor_ids=['1', '2', '3', '4'],
                                   positions=[NS(x=x + dx, y=y + dy) for dx, dy in ((-3, -3), (3, -3), (3, 3), (-3, 3))]))
        drone._peer_received(self.peer_state(xy=(x + .762, y)))
        drone.mode, drone.height, drone.ground_height, drone.voltage = 'DISARMED', .05, .05, 16.
        snapshot = json.loads(json.dumps(drone.snapshot()))  # the --log snapshot of the real Drone
        self.assertEqual((snapshot['peer']['id'], round(snapshot['peer']['x'] - snapshot['room']['x'], 3)),
                         ('drone2', .762))
        drone.battery_at = drone.mode_at = drone.height_at = now
        drone.PEER_DISTANCE_SECONDS = 0  # one sample: time does not advance here
        self.assertAlmostEqual(actions['measure_spacing'](drone), .762)
        # Preflight checks both endpoints, not only a midpoint inside the room.
        actions['check_targets'](drone, [(x, y), (x + 1., y + 1.)], 1.618)
        with self.assertRaisesRegex(ValueError, 'outside the anchor outline'):
            actions['check_targets'](drone, [(x + 2.5, y)], 1.618)

        takeoff = actions['Takeoff']()
        params = takeoff.prepare(drone, [.75])
        takeoff.validate(drone, params)
        for bad, change, reason in [([.75, drone.takeoff_seconds(.75) + .5], {}, 'needs'),
                                    (params, {'voltage': 15.}, 'battery')]:
            with self.subTest(reason=reason):
                for name, value in change.items():
                    setattr(drone, name, value)
                with self.assertRaisesRegex(ValueError, reason):
                    takeoff.validate(drone, bad)
        drone.voltage = 16.

        drone.mode, drone.height, drone.target_height = 'FLYING', .75, .75
        with mock.patch.dict(os.environ, {'ROS_MASTER_URI': 'http://drone1.local:11311'}):
            for block, request in (('MoveTo', [x + .381, y + .5, .762, .05]), ('MoveToAltitude', [.4]), ('Land', [])):
                with self.subTest(block=block):
                    action = actions[block]()
                    params = action.prepare(drone, request)
                    action.validate(drone, params)
                    self.assertGreater(action.duration(params), 0)

    def test_solo_takeoff_refuses_while_the_peer_is_connected(self):
        drone = self.drone
        drone.mode, drone.height, drone.ground_height, drone.voltage = 'DISARMED', .05, .05, 16.
        drone.battery_at = drone.mode_at = drone.height_at = self.fusion.now
        drone.mode_pub.publish = mock.Mock()
        drone._peer_received(self.peer_state())
        with self.assertRaisesRegex(RuntimeError, 'Both drones are connected'):
            drone.takeoff()
        drone.peer_at = self.fusion.now - 2  # peer disconnected
        drone.height_at = self.fusion.now - drone.SENSOR_LOSS_SECONDS - .5
        with self.assertRaisesRegex(RuntimeError, 'Downward range is missing/stale'):
            drone.takeoff()
        drone.mode_pub.publish.assert_not_called()

    def test_takeoff_can_continue_after_one_second_without_changing_altitude_target(self):
        drone = self.drone
        self.globals['Mode'] = lambda name: NS(mode=name)
        drone.mode_pub.publish = drone._mode_received
        for delay, height in ((1.0, None), (None, None), (None, .6)):
            with self.subTest(continue_after=delay, height=height):
                target = .25 if height is None else height
                drone.mode, drone.height, drone.ground_height = 'DISARMED', .05, .05
                drone.voltage = 16.
                drone.battery_at = drone.mode_at = drone.height_at = self.fusion.now
                heights = iter([.10] * 20 if delay else [.19, .21, .32] + [target] * 15)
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
                drone.takeoff(hold_xy=True, continue_after=delay, height=height)
                self.assertEqual(drone.target_height, target)
                self.assertEqual(self.fusion.messages['/pidrone/desired/takeoff_height'][-1].data, target)
                self.assertEqual(drone.mode, 'FLYING')
                self.assertEqual(drone.xy_anchor, (1, 2))
                if delay is not None:
                    self.assertAlmostEqual(flying_seconds[0], 1.0)
                    self.assertEqual(drone.height, .10, 'do not wait for the old 0.20 m threshold')
                else:
                    self.assertEqual(drone.height, target)
                    settled = [h for h in observed if abs(h - target) <= drone.altitude_tolerance]
                    self.assertGreaterEqual(len(settled), 11, 'hold the height band for the settle time')

    def test_takeoff_allows_climb_and_settling_but_still_times_out(self):
        drone = self.drone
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
        def reject():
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

    def test_timed_takeoff_flies_after_arming_and_logs_a_miss_at_the_plan_end(self):
        drone = self.drone
        paths = self.enable_paths()
        self.globals['Mode'] = lambda name: NS(mode=name)
        outside = .5 - drone.altitude_tolerance - .05  # just outside the height band
        # (height reached, seconds after start it is reached, error)
        for final, reached, error in ((.5, 4, None), (.5, 0, None), (outside, 4, 'not settled')):
            with self.subTest(final=final, reached=reached):
                drone.mode, drone.height, drone.ground_height, drone.voltage = 'DISARMED', .05, .05, 16.
                drone.xy_anchor, drone.target_height = None, .25
                drone.battery_at = drone.mode_at = drone.height_at = self.fusion.now
                start, events = self.fusion.now, {}

                def mode(msg):
                    events.setdefault(msg.mode, self.fusion.now)
                    drone._mode_received(msg)

                def tick(seconds):
                    self.fusion.now += seconds
                    self.fusion.ros_now += seconds
                    drone.battery_at = drone.mode_at = drone.height_at = self.fusion.now
                    for pose, receive in ((drone.fused_pose, drone._fused_received),
                                          (drone.local_pose, drone._local_received)):
                        pose = copy.deepcopy(pose)
                        pose.header.stamp = Stamp(self.fusion.ros_now)
                        receive(pose)
                    if drone.mode == 'FLYING':
                        drone.height = final if self.fusion.now > start + reached else .2
                    drone.routine_path.publish(None)

                drone.mode_pub.publish = mode
                drone.takeoff_pub.publish = lambda msg: events.setdefault('height', (self.fusion.now, msg.data))
                self.ros.sleep = tick
                check = mock.Mock()
                if error:
                    # Not settled by the plan end: logged, and the routine continues.
                    with mock.patch.object(drone, 'record') as record:
                        drone.takeoff_at(.5, start, start + 8.5, check)
                    self.assertGreaterEqual(self.fusion.now, start + 8.5)
                    self.assertEqual(record.call_args[0][0], 'missed')
                    self.assertIn(error, record.call_args[1]['message'])
                    continue
                self.assertAlmostEqual(drone.takeoff_seconds(.5), 1 + .45 / drone.takeoff_rate)
                drone.takeoff_at(.5, start, start + 8.5, check)
                self.assertEqual(self.path_points(paths[-1]), [(1., 2., .05), (1., 2., .5)])
                self.assertEqual(events['ARMED'], start)
                self.assertAlmostEqual(events['FLYING'], start + 1)
                when, height = events['height']
                self.assertLessEqual(when, events['ARMED'], 'height reaches the PID before arming')
                self.assertEqual(height, .5)
                ramped = start + drone.takeoff_seconds(.5)
                # Done once settled for altitude_settle after the ramp, well before the plan end.
                done = max(ramped, start + reached + drone.altitude_settle)
                self.assertAlmostEqual(self.fusion.now, done, delta=.25)  # 0.1 s control cycles
                self.assertLess(self.fusion.now, start + 8.5 - 1)
                self.assertEqual(drone.xy_anchor, (1, 2))
                self.assertTrue(check.called)

    def test_timed_altitude_eases_target_holds_xy_and_logs_a_miss_at_the_plan_end(self):
        drone = self.drone
        for h0, height, stuck, error in ((.75, .4, False, None), (.4, .75, False, None),
                                         (.75, .4, True, 'not settled')):
            with self.subTest(h0=h0, height=height, stuck=stuck):
                drone.mode, drone.height, drone.target_height, drone.voltage = 'FLYING', h0, h0, 16.
                drone.xy_anchor, drone.xy_frame = (1.02, 1.98), 'map'  # existing local hold point
                drone.battery_at = drone.mode_at = drone.height_at = self.fusion.now
                start = self.fusion.now
                arrive, end = start + abs(height - h0) / .10, start + abs(height - h0) / .10 + 3
                targets, twists = [], []

                def tick(seconds):
                    # Altitude loop stand-in: climb rate = 0.8/s * error, capped +0.3/-0.2 m/s.
                    if not stuck:
                        rate = max(-.2, min(.3, .8 * (drone.target_height - drone.height)))
                        drone.height += rate * seconds
                    self.fusion.now += seconds
                    self.fusion.ros_now += seconds
                    drone.battery_at = drone.mode_at = drone.height_at = self.fusion.now
                    for pose, receive in ((drone.fused_pose, drone._fused_received),
                                          (drone.local_pose, drone._local_received)):
                        pose = copy.deepcopy(pose)
                        pose.header.stamp = Stamp(self.fusion.ros_now)
                        receive(pose)

                commanded = [h0]
                drone.pose_pub.publish = lambda msg: commanded.append(commanded[-1] + msg.position.z)
                drone.twist_pub.publish = twists.append
                self.ros.sleep = tick
                check = mock.Mock()
                if error:
                    # Not settled by the plan end: logged, and the routine continues.
                    with mock.patch.object(drone, 'record') as record:
                        drone.move_to_altitude_at(height, start, arrive, end, check)
                    self.assertGreaterEqual(self.fusion.now, end)
                    self.assertEqual(record.call_args[0][0], 'missed')
                    self.assertIn(error, record.call_args[1]['message'])
                    continue
                drone.move_to_altitude_at(height, start, arrive, end, check)
                self.assertAlmostEqual(commanded[-1], height)
                steps = [b - a for a, b in zip(commanded, commanded[1:])]
                self.assertTrue(all(step * (height - h0) >= -1e-12 for step in steps), 'target never reverses')
                peak = math.pi / 2 * abs(height - h0) / (arrive - start)  # eased path peak speed
                self.assertLessEqual(max(abs(step) for step in steps), peak * .1 + 1e-9)
                self.assertLess(peak, .2, 'inside the controller descent limit')
                self.assertLess(abs(drone.height - height), .05)
                self.assertAlmostEqual(self.fusion.now, end)
                self.assertEqual(drone.xy_anchor, (1.02, 1.98), 'keeps the existing hold point')
                self.assertTrue(twists and check.called)
        drone.mode = 'HOVER'
        with self.assertRaisesRegex(RuntimeError, 'mode changed'):
            drone.move_to_altitude_at(.4, self.fusion.now, self.fusion.now + 3, self.fusion.now + 6, mock.Mock())

    def test_prototype_moves_after_timed_takeoff_and_lands_on_completion_or_failure(self):
        module = ModuleType('flight.drone_controller')
        module.Drone = mock.Mock(return_value=drone_mock())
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
            drone.land.assert_called_once_with(hold_xy=True)

    def test_hover_height_precedes_timed_hold_and_preserves_landing_on_failure(self):
        script = os.path.join(os.path.dirname(__file__), '..', 'src', 'routines', 'hover.py')
        for height, failed in [(None, False), (.5, False), (.5, True)]:
            with self.subTest(height=height, failed=failed):
                drone = drone_mock(mode='FLYING', takeoff_height=.3)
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
                expected.append(mock.call.land(hold_xy=True))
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
                drone = drone_mock(mode='DISARMED')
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
        # No battery reading yet: ready() waits for one (it must not compare a missing voltage).
        drone.height, drone.voltage, drone.battery_at = .05, None, 0
        def battery_arrives(seconds):
            drone.voltage, drone.battery_at = 16, self.fusion.now
        self.globals['time'].sleep = mock.Mock(side_effect=battery_arrives)
        drone.ready()
        self.assertEqual(self.globals['time'].sleep.call_count, 1, 'waited once, for the battery reading')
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
        # A stalled waypoint (e.g. a caught payload) ends quietly only when not strict.
        clock = [self.fusion.now]
        self.globals['time'] = NS(time=lambda: clock[0], sleep=lambda _: None)
        def stalled(seconds):
            clock[0] += seconds
            drone.mode_at = drone.height_at = drone.battery_at = clock[0]
        self.ros.sleep = stalled
        self.assertFalse(drone.move_to(1, 3, 'map', strict=False))
        with self.assertRaisesRegex(RuntimeError, 'No horizontal movement'):
            drone.move_to(1, 3, 'map')
        def mode_changed(seconds):
            stalled(seconds)
            drone.mode = 'ARMED'
        self.ros.sleep = mode_changed
        with self.assertRaisesRegex(RuntimeError, 'Flight mode changed'):
            drone.move_to(1, 3, 'map', strict=False)

    def test_paired_move_flies_straight_at_the_cap_and_fails_if_off_target_at_deadline(self):
        drone = self.drone
        paths = self.enable_paths()
        drone.mode, drone.height, drone.voltage = 'FLYING', .5, 16.
        drone.target_height = .5
        drone._anchors_received(NS(header=NS(frame_id='map'), anchor_ids=['1', '2', '3', '4'],
                                   positions=[NS(x=x, y=y) for x, y in ((0, 0), (4, 0), (4, 6), (0, 6))]))
        drone.check_in_room([(1.4, 2)])
        with self.assertRaisesRegex(ValueError, 'outside the anchor outline'):
            drone.check_in_room([(4.5, 2)])
        self.assertEqual(drone.room_center(), (2., 3.))
        poses = [(copy.deepcopy(drone.fused_pose), drone._fused_received),
                 (copy.deepcopy(drone.local_pose), drone._local_received)]
        speeds, moving = [], [True]

        def tick(seconds):
            command = (self.fusion.messages.get('/pidrone/desired/twist') or [twist()])[-1]
            speeds.append(math.hypot(command.linear.x, command.linear.y))
            vx, vy = rotate((command.linear.x, command.linear.y), math.pi / 2) if moving[0] else (0, 0)
            if poses:
                v = poses[1][0].twist.twist.linear
                v.x, v.y = (command.linear.x, command.linear.y) if moving[0] else (0, 0)
            self.fusion.now += seconds
            self.fusion.ros_now += seconds
            drone.battery_at = drone.mode_at = drone.height_at = self.fusion.now
            for pose, receive in poses:
                pose.pose.pose.position.x += vx * seconds
                pose.pose.pose.position.y += vy * seconds
                pose.header.stamp = Stamp(self.fusion.ros_now)
                receive(pose)

        for pose, receive in poses:
            q = pose.pose.pose.orientation
            q.x, q.y, q.z, q.w = quaternion(yaw=math.pi / 2)  # body commands rotate into the room
        tick(0)
        self.ros.sleep = tick
        x0 = drone.fused_pose.pose.pose.position.x
        check, start = mock.Mock(), self.fusion.now
        drone.move_to_at(x0 + .4, 2, .2, start + 30, check)  # 0.4 m at a 0.20 m/s cap
        self.assertEqual(self.path_points(paths[-1]), [(x0, 2., .5), (x0 + .4, 2., .5)])
        preview = paths[-1]
        drone.routine_path.publish(None)
        self.assertEqual(paths[-1].header.stamp.to_sec(), preview.header.stamp.to_sec(),
                         'refresh the same plan without changing its creation time')
        p = drone.fused_pose.pose.pose.position
        self.assertLessEqual(max(abs(p.x - (x0 + .4)), abs(p.y - 2)), drone.MOVE_ARRIVE_M + 1e-9)
        self.assertLess(self.fusion.now - start, 8, 'done on arrival, long before the 30 s deadline')
        self.assertAlmostEqual(speeds[1], .2, msg='straight at the cap from the start (gain 0.5 x 0.4 m)')
        self.assertLessEqual(max(speeds), .2 + 1e-9)
        self.assertEqual(drone.xy_anchor, (x0 + .4, 2))
        self.assertFalse(drone.xy_local)
        self.assertTrue(check.called)
        # Not moving: inside move_tolerance but never within MOVE_ARRIVE_M passes at the deadline.
        moving[0], start = False, self.fusion.now
        here = drone.fused_pose.pose.pose.position.x
        # A display transport failure must not abort the actual move.
        with mock.patch.object(drone.routine_path.publisher, 'publish', side_effect=self.ros.ROSException('closed')):
            drone.move_to_at(here + drone.MOVE_ARRIVE_M + .04, 2, .2, start + 3, check)
        self.assertEqual(self.path_points(drone.routine_path.path)[-1],
                         (here + drone.MOVE_ARRIVE_M + .04, 2., .5))
        self.assertGreaterEqual(self.fusion.now, start + 3, 'held to the deadline')
        self.assertEqual(drone.xy_anchor, (here + drone.MOVE_ARRIVE_M + .04, 2))
        # Not moving and far off: stop and hold before raising for the routine's recovery.
        start = self.fusion.now
        with self.assertRaisesRegex(RuntimeError, 'Move did not settle within 0.15 m'):
            drone.move_to_at(here + .4, 2, .2, start + 3, check)
        self.assertGreaterEqual(self.fusion.now, start + 3)
        self.assertAlmostEqual(drone.xy_anchor[0], here)
        self.assertEqual(drone.mode, 'FLYING', 'the routine owns recovery, not an automatic disarm')
        final = self.fusion.messages['/pidrone/desired/twist'][-1]
        self.assertEqual((final.linear.x, final.linear.y), (0, 0))
        # A room position gap stops the drone and waits; it fails only past SENSOR_LOSS_SECONDS.
        moving[0], start = True, self.fusion.now
        poses_backup = list(poses)
        del poses[:]  # no new poses arrive
        with self.assertRaisesRegex(RuntimeError, 'missing/stale'):
            drone.move_to_at(here + .4, 2, .2, start + 30, check)
        self.assertGreater(self.fusion.now - start, drone.SENSOR_LOSS_SECONDS - .2)
        self.assertLess(self.fusion.now - start, drone.SENSOR_LOSS_SECONDS + .5)
        poses.extend(poses_backup)

    def test_paired_arrival_waits_for_slow_fresh_observations_then_holds_the_destination(self):
        drone = self.drone
        drone.mode, drone.height, drone.voltage = 'FLYING', .5, 16.
        room, local = copy.deepcopy(drone.fused_pose), copy.deepcopy(drone.local_pose)
        for pose in (room, local):
            pose.pose.pose.position.x = 1.04
            q = pose.pose.pose.orientation
            q.x, q.y, q.z, q.w = quaternion(pitch=math.pi / 6, yaw=math.pi / 2)
        start = self.fusion.now

        def tick(seconds):
            self.fusion.now += seconds
            self.fusion.ros_now += seconds
            drone.mode_at = drone.height_at = self.fusion.now
            elapsed = self.fusion.now - start
            room.header.stamp = Stamp(self.fusion.ros_now)
            drone._fused_received(room)
            if not .9 <= elapsed < 1.6:
                local.header.stamp = Stamp(self.fusion.ros_now)
                v = local.twist.twist.linear
                # Initially both body components are under the speed threshold, but
                # the combined horizontal speed is too high. Then only climb remains:
                # a tilted drone has body-X velocity even with zero room-XY velocity.
                v.x, v.y, v.z = ((.04, .04, 0) if elapsed < .6 else (-.1, 0, math.sqrt(3) * .1))
                drone._local_received(local)

        tick(0)
        self.ros.sleep = tick
        drone.move_to_at(1, 2, .2, start + 5, mock.Mock())
        elapsed = self.fusion.now - start
        self.assertGreaterEqual(elapsed, 2.1 - 1e-8, 'the velocity gap resets the brief earlier settle')
        self.assertLess(elapsed, 2.4, 'vertical motion does not prevent a horizontal arrival')
        self.assertEqual(drone.xy_anchor, (1, 2), 'hold the destination, not the 4 cm arrival offset')
        self.assertFalse(drone.xy_local)
        command = drone._xy_hold_command()
        self.assertAlmostEqual(command.linear.x, 0)
        self.assertGreater(command.linear.y, 0, 'the hold still corrects toward the room destination')

    def test_paired_deadline_does_not_accept_fast_invalid_or_stale_velocity(self):
        drone = self.drone
        for velocity in ('fast', 'invalid', 'stale_local', 'stale_room'):
            with self.subTest(velocity=velocity):
                drone.mode, drone.height, drone.voltage = 'FLYING', .5, 16.
                room, local = copy.deepcopy(drone.fused_pose), copy.deepcopy(drone.local_pose)
                for pose in (room, local):
                    pose.pose.pose.position.x, pose.pose.pose.position.y = 1.1, 2
                    q = pose.pose.pose.orientation
                    q.x, q.y, q.z, q.w = quaternion()
                v = local.twist.twist.linear
                v.x, v.y, v.z = (.1 if velocity == 'fast' else float('nan') if velocity == 'invalid' else 0), 0, 0
                start = self.fusion.now

                def tick(seconds):
                    self.fusion.now += seconds
                    self.fusion.ros_now += seconds
                    drone.mode_at = drone.height_at = self.fusion.now
                    room.header.stamp = Stamp(self.fusion.ros_now - (1 if velocity == 'stale_room' else 0))
                    local.header.stamp = Stamp(self.fusion.ros_now - (1 if velocity == 'stale_local' else 0))
                    drone._fused_received(room)
                    drone._local_received(local)

                tick(0)
                self.ros.sleep = tick
                with self.assertRaisesRegex(RuntimeError, 'Move did not settle'):
                    drone.move_to_at(1, 2, .2, start + 2, mock.Mock())
                self.assertAlmostEqual(self.fusion.now - start, 2)
                self.assertEqual(drone.mode, 'FLYING', 'failure leaves recovery to the routine')
                self.assertEqual(drone.xy_anchor, (1.1, 2), 'failed moves keep the existing local recovery hold')
                final = self.fusion.messages['/pidrone/desired/twist'][-1]
                self.assertEqual((final.linear.x, final.linear.y), (0, 0))

    def test_pick_up_follows_one_timeline_lower_sweep_climb_without_waiting(self):
        drone = self.drone
        paths = self.enable_paths()
        drone.mode, drone.height, drone.target_height, drone.voltage = 'FLYING', .75, .75, 16.
        poses = [(copy.deepcopy(drone.fused_pose), drone._fused_received),
                 (copy.deepcopy(drone.local_pose), drone._local_received)]
        for pose, receive in poses:
            q = pose.pose.pose.orientation
            q.x, q.y, q.z, q.w = quaternion(yaw=math.pi / 2)  # body commands rotate into the room
        heights, speeds, failure = [], [], [None]

        def tick(seconds):
            twist_msgs = self.fusion.messages.get('/pidrone/desired/twist') or [twist()]
            command = twist_msgs[-1]
            speeds.append((self.fusion.now, math.hypot(command.linear.x, command.linear.y)))
            vx, vy = rotate((command.linear.x, command.linear.y), math.pi / 2)
            if failure[0] == 'sweep':
                vx, vy = 0., 0.
            self.fusion.now += seconds
            self.fusion.ros_now += seconds
            drone.battery_at = drone.mode_at = drone.height_at = self.fusion.now
            if failure[0] == 'lower':
                drone.height = .75
            elif failure[0] == 'climb':
                drone.height = min(drone.height, drone.target_height)
            else:
                drone.height = drone.target_height  # the altitude loop tracks the ramp
            heights.append((self.fusion.now, drone.target_height))
            for pose, receive in poses:
                pose.pose.pose.position.x += vx * seconds
                pose.pose.pose.position.y += vy * seconds
                pose.header.stamp = Stamp(self.fusion.ros_now)
                receive(pose)

        tick(0)
        self.ros.sleep = tick
        p0 = drone.fused_pose.pose.pose.position
        x0, y0 = p0.x, p0.y
        start = self.fusion.now
        lower, sweep, climb, pause = .35 / .15, 1.0 / .2, .35 / .15, .5
        lowered = start + lower
        swept = lowered + pause + sweep
        climbed = swept + pause + climb
        times, end = (start, lowered, lowered + pause, swept, swept + pause, climbed), climbed + pause
        check = mock.Mock()
        with mock.patch.object(drone, 'record') as record:
            drone.pick_up_at((x0, y0 + 1.0), .4, .75, times, end, check)
        self.assertEqual(self.path_points(paths[0]),
                         [(x0, y0, .75), (x0, y0, .4), (x0, y0 + 1., .4), (x0, y0 + 1., .75)])
        self.assertEqual(self.path_points(paths[1])[-2:], [(x0, y0 + 1., .4), (x0, y0 + 1., .75)])
        self.assertEqual([p[2] for p in self.path_points(paths[2])], [.4, .75])
        self.assertAlmostEqual(self.fusion.now, end, delta=.15, msg='ends on the shared clock, not on arrival')
        self.assertTrue(check.called)
        self.assertEqual([c for c in record.call_args_list if c[0][0] == 'missed'], [], 'on schedule: nothing missed')
        p = drone.fused_pose.pose.pose.position
        self.assertLess(math.hypot(p.x - x0, p.y - (y0 + 1.0)), drone.move_tolerance)
        self.assertIsNotNone(drone.xy_anchor, 'holds X/Y after the sweep')
        # Height: constant-rate ramp down to 0.4 by `lowered`, held through the sweep, up to 0.75 by `climbed`.
        at = lambda t: min(heights, key=lambda h: abs(h[0] - t))[1]
        self.assertAlmostEqual(at(start + lower / 2), .75 - .175, delta=.03)
        self.assertAlmostEqual(at(lowered + .2), .4, delta=1e-6)
        self.assertAlmostEqual(at((lowered + swept) / 2), .4, delta=1e-6)
        self.assertAlmostEqual(at(swept + pause + climb / 2), .4 + .175, delta=.03)
        self.assertAlmostEqual(at(end - .1), .75, delta=1e-6)
        steps = [abs(b[1] - a[1]) / max(b[0] - a[0], 1e-9) for a, b in zip(heights, heights[1:]) if b[0] > a[0]]
        self.assertLessEqual(max(steps), .15 + 1e-6, 'never faster than the 0.15 m/s ramp')
        # No planar motion before the sweep starts; the sweep runs near 0.2 m/s and never over the cap.
        self.assertTrue(all(v < 1e-9 for t, v in speeds if t < lowered + pause - .05))
        self.assertTrue(all(v <= drone.PICKUP_MAX_SPEED + 1e-9 for t, v in speeds))
        mid = [v for t, v in speeds if lowered + pause + 1 < t < swept - 1]
        self.assertAlmostEqual(sum(mid) / len(mid), .2, delta=.03)

        # Failure at each boundary prevents a successful return or a later phase.
        for phase, boundary in (('lower', 2), ('sweep', 3), ('climb', None)):
            with self.subTest(phase=phase):
                failure[0] = phase
                drone.height, drone.target_height = .75, .75
                p = drone.fused_pose.pose.pose.position
                target = (p.x, p.y + 1.)
                shift = self.fusion.now - times[0]
                shifted = tuple(t + shift for t in times)
                end2 = shifted[5] + pause
                with self.assertRaisesRegex(RuntimeError, 'Pick-up ' + phase):
                    drone.pick_up_at(target, .4, .75, shifted, end2, check)
                self.assertAlmostEqual(self.fusion.now, shifted[boundary] if boundary is not None else end2,
                                       delta=.15)
                self.assertEqual(drone.mode, 'FLYING', 'failure leaves recovery to the routine')
                self.assertIsNotNone(drone.xy_anchor)
                if phase == 'sweep':
                    self.assertAlmostEqual(drone.target_height, .4, msg='a failed sweep never starts the climb')
                    command = self.fusion.messages['/pidrone/desired/twist'][-1]
                    self.assertEqual((command.linear.x, command.linear.y), (0., 0.))

if __name__ == '__main__':
    unittest.main()
