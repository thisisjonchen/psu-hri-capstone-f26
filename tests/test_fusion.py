"""Behavioral checks for fusion, coordinate axes and controller integration."""
import math
import os
import runpy
import sys
import unittest
from types import ModuleType, SimpleNamespace as NS
from unittest import mock

import numpy as np

import test_ros_node as ros_doubles
from test_ros_node import Pose, Stamp, Layout


def quaternion(roll=0, pitch=0, yaw=0):
    cr, sr, cp, sp, cy, sy = (math.cos(roll/2), math.sin(roll/2), math.cos(pitch/2),
                             math.sin(pitch/2), math.cos(yaw/2), math.sin(yaw/2))
    return (sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy)


def multiply(a, b):
    x, y, z, w = a
    X, Y, Z, W = b
    return (w*X+x*W+y*Z-z*Y, w*Y-x*Z+y*W+z*X,
            w*Z+x*Y-y*X+z*W, w*W-x*X-y*Y-z*Z)


def euler(q):
    x, y, z, w = q
    return (math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
            math.asin(max(-1, min(1, 2*(w*y-z*x)))), math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))


def vector(x=0., y=0., z=0.):
    return NS(x=x, y=y, z=z)


def twist():
    return NS(linear=vector(), angular=vector())


def state():
    return NS(header=NS(frame_id='', stamp=Stamp(0)), pose_with_covariance=Pose().pose,
              twist_with_covariance=NS(twist=twist(), covariance=[0.] * 36))


class FusionNodeTest(unittest.TestCase):
    def setUp(self):
        # Reuse the existing transport doubles; execute the real node/controller.
        ros_doubles.NodeTest.setUp(self)
        self.ros.get_time = lambda: self.ros_now
        self.ros.loginfo = self.ros.logwarn = mock.Mock()
        self.ros.loginfo_throttle = self.ros.logdebug_throttle = mock.Mock()
        self.ros.init_node = mock.Mock()
        self.ros.set_param = self.params.__setitem__
        tf = ModuleType('tf')
        tf.transformations = NS(euler_from_quaternion=euler, quaternion_from_euler=quaternion,
                                quaternion_multiply=multiply)
        tf.TransformBroadcaster = lambda: NS(sendTransform=mock.Mock())
        sys.modules['tf'] = tf
        self.addCleanup(lambda: sys.modules.pop('tf', None))
        for name in ('std_msgs', 'nav_msgs'):
            sys.modules[name] = ModuleType(name)
            sys.modules[name + '.msg'] = ModuleType(name + '.msg')
            self.addCleanup(lambda name=name: (sys.modules.pop(name, None), sys.modules.pop(name+'.msg', None)))
        for name in ('Bool', 'UInt32', 'Float32', 'Empty'):
            setattr(sys.modules['std_msgs.msg'], name, NS)
        sys.modules['nav_msgs.msg'].Odometry = lambda: NS(header=NS(), child_frame_id='')
        sys.modules['pidrone_pkg.msg'].State = state
        sys.modules['pidrone_pkg.msg'].FlightReadiness = lambda: NS(
            header=NS(stamp=Stamp(0), frame_id=''), mode='', ready=False, reason='')
        sys.modules['pidrone_pkg.msg'].Mode = sys.modules['pidrone_pkg.msg'].RC = NS
        sys.modules['geometry_msgs.msg'].TwistStamped = NS
        sys.modules['geometry_msgs.msg'].PoseStamped = NS
        sys.modules['geometry_msgs.msg'].Pose = sys.modules['geometry_msgs.msg'].Twist = NS
        sys.modules['geometry_msgs.msg'].Point = sys.modules['geometry_msgs.msg'].Vector3 = vector
        script = os.path.join(os.path.dirname(__file__), '..', 'src', 'localization', 'fusion_node')
        self.ros.Subscriber.reset_mock()
        self.node = runpy.run_path(script)['FusionLocalizationNode']()
        self.node.step.__globals__['monotonic'] = lambda: self.now
        self.refresh()
        self.report_anchors()
        self.node.step()

    def refresh(self, yaw=math.pi/2, height=.5, velocity=(0, 0, 0), omega=(0, 0, 0),
                position=(1, 2), roll=0, pitch=0, ready=True):
        self.node.range_callback(NS(range=height, min_range=.01, max_range=4,
                                   header=NS(stamp=Stamp(self.ros_now))))
        msg = self.ekf_message(yaw, height, velocity, omega, position, roll, pitch)
        self.node.update_ekf(msg)
        self.node.ekf_ready_callback(NS(data=ready))

    def ekf_message(self, yaw=math.pi/2, height=.5, velocity=(0, 0, 0), omega=(0, 0, 0),
                    position=(1, 2), roll=0, pitch=0):
        msg = state()
        msg.header = NS(frame_id='map', stamp=Stamp(self.ros_now))
        msg.child_frame_id = 'pidrone_body'
        msg.pose, msg.twist = msg.pose_with_covariance, msg.twist_with_covariance
        q = multiply(quaternion(roll, pitch, yaw), quaternion(yaw=-math.pi/2))
        msg.pose.pose.orientation = NS(**dict(zip('xyzw', q)))
        msg.pose.pose.position = NS(x=position[0], y=position[1], z=height)
        msg.twist.twist.linear = NS(**dict(zip('xyz', velocity)))
        msg.twist.twist.angular = NS(**dict(zip('xyz', omega)))
        return msg


    def tick(self, seconds=1/60.0, **kwargs):
        self.now += seconds
        self.ros_now += seconds
        self.refresh(**kwargs)

    def test_ekf_motion_and_readiness_without_anchors(self):
        self.node = type(self.node)()
        self.tick(height=.05)
        self.node.step()
        self.assertTrue(self.messages['pidrone/localization/local_ready'][-1].data)
        self.assertFalse(self.messages['pidrone/localization/ready'][-1].data)
        self.assertEqual(self.messages['pidrone/localization/fused'], [])
        self.tick(yaw=math.pi/2, velocity=(.1, .2, .03))
        self.node.step()
        msg = self.messages['pidrone/state'][-1]
        self.assertEqual(msg.header.frame_id, 'map')
        self.assertEqual(self.messages['pidrone/localization/odometry'][-1].header.frame_id, 'map')
        self.assertFalse(self.messages['pidrone/localization/ready'][-1].data)
        self.assertEqual(self.messages['pidrone/localization/fused'], [])
        self.assertEqual(self.node.broadcaster.sendTransform.call_args[0][-1], 'map')
        self.assertAlmostEqual(msg.twist_with_covariance.twist.linear.x, .1)
        self.assertAlmostEqual(msg.twist_with_covariance.twist.linear.y, .2)
        self.assertAlmostEqual(msg.twist_with_covariance.twist.linear.z, .03)
        self.assertAlmostEqual(msg.pose_with_covariance.pose.position.x, 1, delta=.005)
        self.assertTrue(self.messages['pidrone/localization/local_ready'][-1].data)
        before = msg.pose_with_covariance.pose.position.x
        self.tick(ready=False, position=(.4, 2))
        self.node.step()
        self.assertFalse(self.messages['pidrone/localization/local_ready'][-1].data)
        after = self.messages['pidrone/state'][-1].pose_with_covariance.pose.position.x
        self.assertAlmostEqual(after, before, delta=self.node.max_correction_speed/60. + 1e-12)
        count = len(self.messages['pidrone/state'])
        self.ros_now += .2
        self.node.step()
        self.assertEqual(len(self.messages['pidrone/state']), count)
        self.assertFalse(self.messages['pidrone/localization/local_ready'][-1].data)


    def test_dashboard_copies_are_10hz_after_the_full_rate_topics_with_matching_stamps(self):
        order = []
        for name, pub in (('state', self.node.state_pub), ('odom', self.node.odom_pub),
                          ('pose', self.node.pose_pub)):
            pub.publish = lambda msg, name=name, publish=pub.publish: (order.append(name), publish(msg))
        for name, pub in self.node.slow_pubs.items():
            pub.publish = lambda msg, name=name, publish=pub.publish: (order.append(name + '_10hz'), publish(msg))
        for _ in range(120):  # 2 s of EKF updates at 60 Hz
            self.tick()
            self.node.step()
        full = dict((name, len(self.messages[topic])) for name, topic in (
            ('state', 'pidrone/state'), ('odom', 'pidrone/localization/odometry'), ('pose', 'pidrone/localization/fused')))
        slow = dict((name, self.messages[topic]) for name, topic in self.node.step.__globals__['SLOW_TOPICS'].items())
        self.assertGreaterEqual(full['state'], 100, 'full rate is unchanged')
        self.assertGreater(full['pose'], 0, 'the room pose is ready in this setup')
        for name in ('state', 'odom', 'pose'):
            with self.subTest(topic=name):
                stamps = [m.header.stamp.to_sec() for m in slow[name]]
                self.assertTrue(18 <= len(stamps) <= 21, '%d copies in 2 s' % len(stamps))
                self.assertTrue(all(b - a >= .1 - 1e-9 for a, b in zip(stamps, stamps[1:])), 'at most 10 Hz')
        self.assertEqual([m.header.stamp.to_sec() for m in slow['odom']],
                         [m.header.stamp.to_sec() for m in slow['pose']], 'pose and odometry copies pair up')
        # Within each update, every full-rate publish comes before any copy.
        update = []
        for name in order + ['state']:
            if name == 'state' and update:
                copies = [i for i, n in enumerate(update) if n.endswith('_10hz')]
                self.assertTrue(not copies or all(not n.endswith('_10hz') for n in update[:copies[0]]))
                self.assertTrue(not copies or all(n.endswith('_10hz') for n in update[copies[0]:]), update)
                update = []
            update.append(name)

    def test_copies_follow_readiness(self):
        self.node = type(self.node)()  # no anchors: local odometry only, no room pose
        for _ in range(30):
            self.tick(height=.05)
            self.node.step()
        topics = self.node.step.__globals__['SLOW_TOPICS']
        self.assertGreater(len(self.messages[topics['odom']]), 0)
        self.assertEqual(self.messages[topics['pose']], [], 'no room-pose copy before the room pose is ready')
        self.assertEqual(self.messages['pidrone/localization/fused'], [])

    def report_anchors(self, shift=0, count=4):
        msg = Layout()
        msg.header.frame_id, msg.header.stamp = 'map', Stamp(self.ros_now)
        msg.anchor_ids = ['0001', '0002', '0003', '0004'][:count]
        msg.positions = [NS(x=x+shift, y=y, z=2) for x, y in [(0, 0), (3, 0), (3, 6), (0, 6)][:count]]
        self.node.anchors_callback(msg)
        return msg


    def test_ekf_body_velocity_and_covariance_are_leveled_for_the_controller(self):
        from localization.rotations import quaternion_matrix
        self.ros_now += .1
        msg = self.ekf_message(yaw=.7, roll=.2, pitch=-.1, velocity=(.1, .2, .3))
        msg.twist.covariance = np.diag([1., 2., 3., 4., 5., 6.]).ravel().tolist()
        self.node.range_callback(NS(range=.5, min_range=.01, max_range=4,
                                   header=NS(stamp=Stamp(self.ros_now-.16))))
        self.node.ekf_ready_callback(NS(data=True))
        self.node.ekf_callback(msg)
        q = msg.pose.pose.orientation
        angles = euler((q.x, q.y, q.z, q.w))
        level = quaternion_matrix(quaternion(yaw=-angles[2]))
        rotation = level.dot(quaternion_matrix((q.x, q.y, q.z, q.w)))
        expected = rotation.dot([.1, .2, .3])
        output = self.messages['pidrone/state'][-1]
        v = output.twist_with_covariance.twist.linear
        np.testing.assert_allclose([v.x, v.y, v.z], expected)
        transform = np.eye(6)
        transform[:3, :3] = rotation
        expected_cov = transform.dot(np.diag([1., 2., 3., 4., 5., 6.])).dot(transform.T)
        np.testing.assert_allclose(np.asarray(output.twist_with_covariance.covariance).reshape(6, 6), expected_cov)
        self.assertAlmostEqual(output.header.stamp.to_sec(), self.ros_now-.16)
        odometry = self.messages['pidrone/localization/odometry'][-1]
        self.assertEqual(odometry.twist, msg.twist)
        self.assertEqual(odometry.pose.pose.orientation, msg.pose.pose.orientation)
        self.assertEqual(odometry.pose.pose.position, output.pose_with_covariance.pose.position)
        self.assertEqual(odometry.header.stamp.to_sec(), msg.header.stamp.to_sec())
        count = len(self.messages['pidrone/state'])
        self.node.step()
        self.assertEqual(len(self.messages['pidrone/state']), count)


    def test_ekf_reaches_controller_and_invalid_outputs_do_not_renew_it(self):
        self.tick(yaw=math.pi/2, velocity=(.1, .2, 0))
        self.node.step()
        controller = self.controller()
        output = controller.step()
        self.assertLess(output[0], 1500)
        self.assertLess(output[1], 1500)
        accepted = self.node.ekf_odom
        self.ros_now += .05
        for change in ('stale', 'future', 'frame', 'body', 'nan', 'quaternion', 'covariance'):
            msg = self.ekf_message()
            if change == 'stale': msg.header.stamp = Stamp(self.ros_now-1)
            elif change == 'future': msg.header.stamp = Stamp(self.ros_now+.1)
            elif change == 'frame': msg.header.frame_id = 'odom'
            elif change == 'body': msg.child_frame_id = 'wrong_body'
            elif change == 'nan': msg.twist.twist.linear.x = float('nan')
            elif change == 'quaternion': msg.pose.pose.orientation.w = 2
            elif change == 'covariance': msg.twist.covariance[0] = float('nan')
            self.node.ekf_callback(msg)
            self.assertIs(self.node.ekf_odom, accepted)
        self.node.ekf_callback(accepted)
        self.assertIs(self.node.ekf_odom, accepted)
        self.node.ekf_ready_callback(NS(data=False))
        self.node.step()
        controller.local_ready_callback(self.messages['pidrone/localization/local_ready'][-1])
        self.assertFalse(controller.local_ready())
        self.assertEqual(controller.step()[:2], [1500, 1500])


    def test_climb_rate_reaches_controller_and_throttle_uses_climb_and_tilt(self):
        for i in range(60):  # ToF rises at 0.1 m/s; IMU reports no acceleration.
            self.tick(height=.5 + .1*i/60.0, velocity=(0, 0, .1))
            self.node.step()
        state_msg = self.messages['pidrone/state'][-1]
        self.assertAlmostEqual(state_msg.twist_with_covariance.twist.linear.z, .1, delta=.02)
        controller = self.controller()
        controller.desired_position.z = controller.current_position.z
        climbing = controller.step()[3]
        controller.current_velocity.z = 0
        level = controller.step()[3]
        self.assertLess(climbing, level, 'brake the measured climb')
        controller.current_state.pose_with_covariance.pose.orientation = NS(
            **dict(zip('xyzw', quaternion(roll=math.radians(20)))))
        controller.current_state_callback(controller.current_state)
        controller.current_velocity.z = 0
        self.assertGreater(controller.step()[3], level, 'angle boost while leaning')

    def test_tof_remains_z_and_room_pose_matches_controller_pose(self):
        state_msg = self.messages['pidrone/state'][-1]
        fused = self.messages['pidrone/localization/fused'][-1]
        self.assertEqual(state_msg.header.frame_id, 'map')
        self.assertEqual(state_msg.pose_with_covariance.pose.position.z, .5)
        self.assertEqual(fused.pose.pose.position.z, .5)
        self.assertEqual(fused.pose.pose.position.x, state_msg.pose_with_covariance.pose.position.x)
        self.assertTrue(self.messages['pidrone/localization/ready'][-1].data)
        self.node.floor_z = .7
        self.tick()
        self.node.step()
        self.assertAlmostEqual(self.messages['pidrone/state'][-1].pose_with_covariance.pose.position.z, .5)
        self.assertAlmostEqual(self.messages['pidrone/localization/fused'][-1].pose.pose.position.z, 1.2)
        self.assertAlmostEqual(self.node.broadcaster.sendTransform.call_args[0][0][2], 1.2)

    def test_xy_corrections_are_rate_limited_but_motion_and_velocity_pass_through(self):
        speed = self.node.max_correction_speed
        self.tick(position=(1.3, 2))  # A 0.3 m EKF correction from UWB.
        self.node.step()
        x = self.messages['pidrone/state'][-1].pose_with_covariance.pose.position.x
        self.assertAlmostEqual(x, 1 + speed/60.0)
        self.assertGreater(self.messages['pidrone/localization/fused'][-1].pose.covariance[0], .25**2)
        for _ in range(59):
            self.tick(position=(1.3, 2))
            self.node.step()
        state_msg = self.messages['pidrone/state'][-1]
        self.assertAlmostEqual(state_msg.pose_with_covariance.pose.position.x, 1 + speed, places=6)
        self.assertEqual(self.messages['pidrone/localization/odometry'][-1].pose.pose.position.x,
                         state_msg.pose_with_covariance.pose.position.x)
        # Motion is followed at once; only the remaining gap closes at the limit.
        before = state_msg.pose_with_covariance.pose.position.x
        self.tick(yaw=0, position=(1.3 + .5/60.0, 2), velocity=(0, .5, 0))  # Forward is +X at yaw 0.
        self.node.step()
        state_msg = self.messages['pidrone/state'][-1]
        self.assertAlmostEqual(state_msg.pose_with_covariance.pose.position.x - before, (.5 + speed)/60.0)
        self.assertAlmostEqual(state_msg.twist_with_covariance.twist.linear.y, .5)
        # A readiness gap must not publish the raw XY correction or reset the limiter.
        before = state_msg.pose_with_covariance.pose.position.x
        for ready in (False, True):
            self.tick(ready=ready, position=(1.3, 2))
            self.node.step()
            x = self.messages['pidrone/state'][-1].pose_with_covariance.pose.position.x
            self.assertAlmostEqual(x - before, speed/60.)
            before = x

    def test_ekf_keeps_its_origin_but_withholds_state_when_tof_is_missing(self):
        topics = [call.args[0] for call in self.ros.Subscriber.call_args_list]
        self.assertIn('pidrone/ekf/odometry', topics)
        self.assertNotIn('pidrone/picamera/twist', topics)
        self.assertNotIn('pidrone/imu', topics)
        generation = self.node.generation
        odometry = self.node.ekf_odom
        count = len(self.messages['pidrone/state'])
        self.node.range_stamp = None
        self.node.step()
        self.assertFalse(self.messages['pidrone/localization/local_ready'][-1].data)
        self.assertFalse(self.messages['pidrone/localization/ready'][-1].data)
        self.assertEqual(len(self.messages['pidrone/state']), count)
        self.assertIs(self.node.ekf_odom, odometry)
        self.assertEqual(self.node.generation, generation)
        self.tick()
        self.node.step()
        self.assertTrue(self.messages['pidrone/localization/local_ready'][-1].data)
        self.assertEqual(len(self.messages['pidrone/state']), count+1)


    def test_stale_tof_or_odometry_stops_controller_state(self):
        for missing in ('odometry', 'range'):
            with self.subTest(missing=missing):
                self.tick()
                self.node.step()
                controller = self.controller()
                for _ in range(7):
                    self.ros_now += .1
                    self.now += .1
                    if missing != 'range':
                        self.node.range_callback(NS(range=.5, min_range=.01, max_range=4,
                                                    header=NS(stamp=Stamp(self.ros_now))))
                    if missing != 'odometry':
                        self.node.update_ekf(self.ekf_message())
                    self.node.ekf_ready_callback(NS(data=True))
                    self.node.step()
                controller.current_state_callback(self.messages['pidrone/state'][-1])
                controller.local_ready_callback(self.messages['pidrone/localization/local_ready'][-1])
                self.assertIsNotNone(controller.altitude_state_issue(self.ros_now))
                self.assertFalse(controller.local_ready())
                controller.desired_velocity.x = .1
                self.assertEqual(controller.step()[:2], [1500, 1500])

    def test_airborne_uwb_aiding_can_only_be_changed_while_disarmed(self):
        forwarded = self.messages['pidrone/ekf/uwb']
        ranges = self.messages['pidrone/ekf/uwb_ranges']

        def report_fix():
            self.now += .1
            self.ros_now += .1
            layout = self.report_anchors()
            self.node.uwb_ranges_callback(NS(header=layout.header, anchor_ids=layout.anchor_ids,
                                             positions=layout.positions, distances=[2.] * 4))
            fix = Pose()
            fix.header.frame_id, fix.header.stamp = 'map', Stamp(self.ros_now)
            self.node.uwb_callback(fix)

        self.node.mode_callback(NS(mode='FLYING'))
        self.node.uwb_airborne_aiding_callback(NS(data=False))
        report_fix()
        self.assertEqual(len(forwarded), 1)
        self.assertEqual(len(ranges), 1)

        self.node.mode_callback(NS(mode='DISARMED'))
        self.node.uwb_airborne_aiding_callback(NS(data=False))
        report_fix()
        self.assertEqual(len(forwarded), 2)
        self.assertEqual(len(ranges), 2)

        for mode in ('ARMED', 'FLYING'):
            self.node.mode_callback(NS(mode=mode))
            self.node.uwb_airborne_aiding_callback(NS(data=True))
            report_fix()
            self.assertEqual(len(forwarded), 2)
            self.assertEqual(len(ranges), 2)

        self.node.mode_callback(NS(mode='DISARMED'))
        self.now += 1.
        self.node.uwb_airborne_aiding_callback(NS(data=True))
        report_fix()
        self.assertEqual(len(forwarded), 2)

        self.node.mode_callback(NS(mode='DISARMED'))
        self.node.uwb_airborne_aiding_callback(NS(data=True))
        self.node.mode_callback(NS(mode='FLYING'))
        report_fix()
        self.assertEqual(len(forwarded), 3)
        self.assertEqual(len(ranges), 3)

    def test_layout_change_and_clock_reset_invalidate_xy(self):
        forwarded = self.messages['pidrone/ekf/uwb']
        fix = Pose()
        fix.header.frame_id, fix.header.stamp = 'map', Stamp(self.ros_now)
        self.node.uwb_callback(fix)
        self.assertEqual(len(forwarded), 1)

        self.ros_now += .1
        fix.header.stamp = Stamp(self.ros_now)
        self.node.uwb_callback(fix)
        self.node.uwb_callback(fix)
        self.assertEqual(len(forwarded), 1)
        self.report_anchors(shift=.015)
        self.assertEqual(len(forwarded), 2)
        self.assertEqual(forwarded[-1].header.stamp.to_nsec(), fix.header.stamp.to_nsec())

        generation = self.node.generation
        self.ros_now += .1
        fix.header.stamp = Stamp(self.ros_now)
        self.node.uwb_callback(fix)
        self.report_anchors(shift=.03)
        self.assertGreater(self.node.generation, generation)
        self.assertTrue(self.node.layout_changed)
        self.assertEqual(len(forwarded), 2)
        self.ros_now += .1
        self.report_anchors()
        fix.header.stamp = Stamp(self.ros_now)
        self.node.uwb_callback(fix)
        self.assertEqual(len(forwarded), 2)
        self.refresh()
        self.node.step()
        self.assertFalse(self.messages['pidrone/localization/ready'][-1].data)
        self.assertTrue(self.messages['pidrone/localization/local_ready'][-1].data)
        self.ros_now = 50
        self.node.step()
        self.assertTrue(self.node.ekf_reference_lost)
        self.assertFalse(self.messages['pidrone/localization/local_ready'][-1].data)
        self.assertIsNone(self.node.range_stamp)

    def test_partial_anchor_reports_keep_surveyed_geometry(self):
        self.node = type(self.node)()
        forwarded = self.messages['pidrone/ekf/uwb']
        ranges = self.messages['pidrone/ekf/uwb_ranges']

        def report_partial(shift=0):
            layout = self.report_anchors(shift=shift, count=3)
            self.node.uwb_ranges_callback(NS(header=layout.header, anchor_ids=layout.anchor_ids,
                                             positions=layout.positions, distances=[2.] * 3))
            return layout.header.stamp

        fix = Pose()
        fix.header.frame_id = 'map'
        fix.header.stamp = report_partial()
        self.node.uwb_callback(fix)
        self.assertEqual(forwarded, [])
        self.assertEqual(ranges, [])

        self.tick()
        self.report_anchors()
        self.tick()
        fix.header.stamp = report_partial()
        self.node.uwb_callback(fix)
        self.assertEqual(len(forwarded), 1)
        self.assertEqual(len(ranges), 1)

        self.tick()
        fix.header.stamp = report_partial(shift=.03)
        self.node.uwb_callback(fix)
        self.assertEqual(len(forwarded), 1)
        self.assertEqual(len(ranges), 1)
        self.assertEqual(len(self.node.layout), 4)
        self.node.step()
        self.assertTrue(self.messages['pidrone/localization/ready'][-1].data)

    def test_range_velocity_conflict_pauses_xy_but_keeps_altitude_and_recovers(self):
        controller = self.controller()
        fault_topic = 'pidrone/localization/horizontal_velocity_fault'
        self.node.mode_callback(NS(mode='FLYING'))
        layout = self.report_anchors()
        ids = layout.anchor_ids[::-1]
        positions = layout.positions[::-1]
        tag = np.array([1., 3., .5])
        controller.velocity.integral = [.12, -.08]

        def sample(speed, count=4, bad_link=False):
            tag[1] += speed * .1
            self.tick(.1, velocity=(0, .12, 0))
            distances = [np.linalg.norm(tag - [a.x, a.y, a.z]) for a in positions[:count]]
            if bad_link:
                distances[0] += 1.
            self.node.uwb_ranges_callback(NS(header=NS(frame_id='map', stamp=Stamp(self.ros_now)),
                                             anchor_ids=ids[:count], positions=positions[:count],
                                             distances=distances))
            self.node.step()
            return self.messages['pidrone/localization/local_ready'][-1].data

        for i in range(24):
            self.assertTrue(sample(.12, bad_link=i == 12))
        self.assertFalse(self.messages[fault_topic][-1].data)
        controller.current_state_callback(self.messages['pidrone/state'][-1])
        controller.local_ready_callback(self.messages['pidrone/localization/local_ready'][-1])
        previous_command = controller.step()[:2]
        self.assertNotEqual(previous_command, [1500., 1500.])
        for _ in range(20):
            self.assertTrue(sample(-.55, count=3))
        for _ in range(22):
            ready = sample(-.55)
        self.assertFalse(ready)
        odom_count = len(self.messages['pidrone/localization/odometry'])
        for _ in range(18):
            self.assertFalse(sample(.12, count=3))
        self.assertEqual(len(self.messages['pidrone/localization/odometry']), odom_count)
        self.assertFalse(self.messages['pidrone/localization/ready'][-1].data)
        self.assertIn('UWB', self.messages['pidrone/localization/fusion_status'][-1].status[0].message)
        controller.current_state_callback(self.messages['pidrone/state'][-1])
        fault = self.messages[fault_topic][-1]
        self.assertTrue(fault.data)
        controller.horizontal_velocity_fault_callback(fault)
        self.assertIsNone(controller.altitude_state_issue(self.ros_now))
        self.assertEqual(controller.current_position.z, .5)
        self.assertFalse(controller.calc_error())
        self.assertEqual((controller.pid_error.x, controller.pid_error.y), (0., 0.))
        self.assertEqual(controller.step()[:2], previous_command)
        controller.local_ready_callback(self.messages['pidrone/localization/local_ready'][-1])
        for i in range(3):
            self.assertFalse(sample(.12, count=3))
            controller.current_state_callback(self.messages['pidrone/state'][-1])
            command = controller.step()[:2]
            if i == 0:
                self.assertTrue(all(min(a, 1500.) < b < max(a, 1500.)
                                    for a, b in zip(previous_command, command)))
        self.assertEqual(command, [1500., 1500.])
        self.assertEqual(controller.velocity.integral, [.12, -.08])
        for _ in range(22):
            ready = sample(.12)
        self.assertTrue(ready)
        self.assertGreater(len(self.messages['pidrone/localization/odometry']), odom_count)
        fault = self.messages[fault_topic][-1]
        self.assertFalse(fault.data)
        controller.horizontal_velocity_fault_callback(fault)
        controller.current_state_callback(self.messages['pidrone/state'][-1])
        self.assertEqual(controller.step()[:2], [1500., 1500.])
        controller.local_ready_callback(self.messages['pidrone/localization/local_ready'][-1])
        self.assertEqual(controller.step()[:2], [1500., 1500.])
        for _ in range(3):
            sample(.12)
            controller.current_state_callback(self.messages['pidrone/state'][-1])
            command = controller.step()[:2]
        self.assertNotEqual(command, [1500., 1500.])

    def test_velocity_check_compensates_height_and_tag_rotation_at_radio_stamp(self):
        from localization.uwb_velocity import UwbVelocityCheck
        # Both opposite edges rise in +X. Pure climb therefore changes both range differences.
        ids = ['nw', 'se', 'ne', 'sw']
        anchors = np.array([[0., 2., 0.], [2., 0., 1.5], [2.2, 2., 1.5], [0., 0., 0.]])
        check = UwbVelocityCheck(dict(zip(ids, anchors)), .15)

        def tag_offset(s):
            return np.array([.15 * math.sin(s), .15 * math.cos(s), 0.])

        for i in range(65):
            t = i * .1
            radio_stamp = t - .05
            # Deliver each range before its bracketing odometry sample.
            position = np.array([1., 1., .25 + .6 * radio_stamp]) + tag_offset(radio_stamp)
            if t >= 3.:
                position[0] -= .65 * (radio_stamp - 3.)
            distances = np.linalg.norm(anchors - position, axis=1)
            check.add_ranges(radio_stamp, ids, distances)
            check.add_odometry(t, np.zeros(3), .25 + .6*t, tag_offset(t))
            if t < 3.:
                self.assertFalse(check.unreliable)
        self.assertTrue(check.unreliable)

    def controller(self):
        script = os.path.join(os.path.dirname(__file__), '..', 'src', 'flight', 'pid_controller.py')
        controller = runpy.run_path(script)['PIDController']()
        controller.position_control_pub = NS(publish=mock.Mock())
        controller.local_ready_callback(NS(data=True))
        controller.room_ready_callback(NS(data=True))
        controller.current_mode = 'FLYING'
        controller.current_state_callback(self.messages['pidrone/state'][-1])
        controller.room_pose_callback(self.messages['pidrone/localization/fused'][-1])
        controller.room_anchors_callback(self.report_anchors())
        return controller

    def test_preflight_uses_fresh_local_state_without_room_readiness(self):
        controller = self.controller()
        controller.current_mode_callback(NS(mode='DISARMED'))
        controller.room_ready_callback(NS(data=False))
        report = controller.flight_readiness()
        self.assertTrue(report.ready)
        self.assertFalse(hasattr(report, 'paired'), 'the paired field was removed')
        self.assertEqual(report.header.stamp.to_sec(), self.ros_now)
        self.ros_now += .51
        self.assertEqual(controller.flight_readiness().reason, 'local_estimate_unavailable')

    def test_room_navigation_pauses_on_sensor_loss_and_cancels_on_manual_input(self):
        controller = self.controller()
        target = NS(header=NS(frame_id='map', stamp=Stamp(self.ros_now)),
                    pose=NS(position=NS(x=1.2, y=2, z=999)))
        controller.room_target_callback(target)
        controller.calc_error()
        self.assertAlmostEqual(controller.desired_velocity.x, .06)
        controller.desired_pose_callback(NS(position=vector(z=float('nan'))))
        invalid_twist = twist()
        invalid_twist.angular.z = float('inf')
        controller.desired_twist_callback(invalid_twist)
        np.testing.assert_array_equal(controller.room_target, (1.2, 2))
        target.pose.position.x = 2
        controller.room_target_callback(target)
        controller.calc_error()
        self.assertAlmostEqual(controller.desired_velocity.x, .1)
        self.assertAlmostEqual(controller.desired_velocity.y, 0, places=10)
        self.assertEqual(controller.desired_position.z, .25)
        controller.room_ready_callback(NS(data=False))
        controller.calc_error()
        np.testing.assert_array_equal(controller.room_target, (2, 2))
        self.assertEqual((controller.desired_velocity.x, controller.desired_velocity.y), (0, 0))
        self.assertTrue(controller.position_control)
        controller.room_ready_callback(NS(data=True))
        controller.calc_error()
        self.assertAlmostEqual(controller.desired_velocity.x, .1)
        # Missing readiness heartbeats do not defeat a still-current estimate.
        self.ros_now += .35
        controller.calc_error()
        self.assertAlmostEqual(controller.desired_velocity.x, .1)
        self.ros_now += .2
        controller.calc_error()
        self.assertEqual((controller.pid_error.x, controller.pid_error.y), (0, 0))
        np.testing.assert_array_equal(controller.room_target, (2, 2))
        controller.desired_twist_callback(twist())
        self.assertIsNone(controller.room_target)
        controller.local_ready_callback(NS(data=False))
        controller.calc_error()
        self.assertFalse(controller.position_control)
        self.assertEqual((controller.pid_error.x, controller.pid_error.y), (0, 0))

    def test_room_commands_reject_wrong_frame_outside_or_invalid_outline_and_disarmed_mode(self):
        controller = self.controller()
        target = NS(header=NS(frame_id='odom', stamp=Stamp(self.ros_now)), pose=NS(position=NS(x=2, y=2)))
        controller.room_target_callback(target)
        self.assertIsNone(controller.room_target)
        target.header.frame_id = 'map'
        target.pose.position.x = 20
        controller.room_target_callback(target)
        self.assertIsNone(controller.room_target)
        target.pose.position.x, target.pose.position.y = .5, 3
        anchors = self.report_anchors()
        anchors.positions[1] = vector(.5, 2., 2.)  # One anchor lies inside the triangle.
        controller.room_anchors_callback(anchors)
        controller.room_target_callback(target)
        self.assertIsNone(controller.room_target)
        controller.room_anchors_callback(self.report_anchors())
        controller.current_mode = 'DISARMED'
        controller.room_target_callback(target)
        self.assertIsNone(controller.room_target)

    def test_local_hold_keeps_velocity_damping_when_altitude_changes(self):
        controller = self.controller()
        current = state()
        current.header.stamp = Stamp(self.ros_now)
        current.pose_with_covariance.pose.orientation.w = 1
        current.pose_with_covariance.pose.position.z = .5
        controller.current_state_callback(current)
        controller.position_control_callback(NS(data=True))
        altitude = NS(position=NS(x=0, y=0, z=.1))
        controller.desired_pose_callback(altitude)
        current.pose_with_covariance.pose.position.y = .1
        current.twist_with_covariance.twist.linear.y = .2
        current.twist_with_covariance.twist.linear.z = .03
        controller.current_state_callback(current)
        command = controller.step()
        self.assertAlmostEqual(controller.pid_error.y, -.23, msg='routine hold gain plus velocity damping')
        self.assertLess(command[1], 1490)
        # 0.15 m above the 0.35 m target and climbing: the cascade reduces throttle.
        self.assertAlmostEqual(controller.altitude.target, .35)
        self.assertLess(command[3], controller.altitude.hover_throttle)

    def test_takeoff_height_survives_the_flying_reset_and_a_relative_target_cancels_the_ramp(self):
        controller = self.controller()
        current = state()
        current.header.stamp = Stamp(self.ros_now)
        current.pose_with_covariance.pose.orientation.w = 1
        current.pose_with_covariance.pose.position.z = .05
        controller.current_state_callback(current)
        controller.takeoff_height_callback(NS(data=.75))  # sent before arming
        controller.current_mode = 'ARMED'
        controller.current_mode_callback(NS(mode='FLYING'))
        self.assertAlmostEqual(controller.desired_position.z, .75, msg='the FLYING reset keeps the takeoff height')
        self.ros_now += 1
        controller.step()
        self.assertAlmostEqual(controller.altitude.target, .05 + controller.altitude.takeoff_rate,
                               msg='climbs on the takeoff ramp toward the takeoff height')
        controller.desired_pose_callback(NS(position=NS(x=0, y=0, z=-.25)))
        self.assertIsNone(controller.altitude.takeoff, 'a relative target cancels the ramp')
        controller.step()
        self.assertAlmostEqual(controller.altitude.target, .5)

    def test_manual_velocity_expires_before_output_and_reset_clears_yaw(self):
        controller = self.controller()
        command = twist()
        command.linear.x, command.angular.z = .5, 20
        controller.desired_twist_callback(command)
        # No earlier PID cycle: expiry must start at command receipt.
        self.ros_now += .3
        output = controller.step()
        self.assertEqual(output[:3], [1500, 1500, 1500])
        command.linear.x, command.linear.z = 0, .1
        controller.desired_twist_callback(command)  # No division by zero for vertical-only input.
        controller.reset()
        self.assertEqual(controller.desired_yaw_velocity, 0)
        self.assertIsNone(controller.velocity_deadline)
        self.assertIsNone(controller.yaw_deadline)

    def test_position_mode_switch_clears_motion_and_preserves_repeated_hold(self):
        controller = self.controller()
        command = twist()
        command.linear.x, command.linear.y = .1, -.1
        controller.desired_twist_callback(command)
        controller.velocity.integral = [.1, -.1]
        controller.position_control_callback(NS(data=True))
        controller.calc_error()
        self.assertEqual((controller.pid_error.x, controller.pid_error.y), (0., 0.))
        self.assertIsNone(controller.velocity_deadline)
        self.assertEqual(controller.velocity.integral, [.1, -.1])
        current = controller.current_state
        current.pose_with_covariance.pose.position.x += .2
        controller.current_state_callback(current)
        controller.position_control_callback(NS(data=True))
        controller.calc_error()
        self.assertAlmostEqual(controller.pid_error.x, -.06)
        controller.position_control_callback(NS(data=False))
        controller.calc_error()
        self.assertEqual((controller.pid_error.x, controller.pid_error.y), (0., 0.))
        self.assertIsNone(controller.velocity_deadline)
        controller.room_target_callback(NS(header=NS(frame_id='map', stamp=Stamp(self.ros_now)),
                                          pose=NS(position=NS(x=1.4, y=2.))))
        self.assertIsNotNone(controller.room_target)
        # A velocity command takes over directly from the map waypoint.
        controller.desired_twist_callback(command)
        controller.calc_error()
        self.assertIsNone(controller.room_target)
        self.assertFalse(controller.position_control)
        self.assertEqual((controller.pid_error.x, controller.pid_error.y), (.1, -.1))
        controller.desired_twist_callback(twist())
        controller.calc_error()
        self.assertEqual((controller.pid_error.x, controller.pid_error.y), (0., 0.))

    def test_yaw_expires_while_following_room_target(self):
        controller = self.controller()
        command = twist()
        command.angular.z = 20
        controller.desired_twist_callback(command)
        controller.room_target_callback(NS(header=NS(frame_id='map', stamp=Stamp(self.ros_now)),
                                          pose=NS(position=NS(x=1.2, y=2.))))
        self.assertEqual(controller.step()[2], 1520)
        self.ros_now += .3
        self.refresh()
        self.node.step()
        controller.current_state_callback(self.messages['pidrone/state'][-1])
        controller.room_pose_callback(self.messages['pidrone/localization/fused'][-1])
        self.assertEqual(controller.step()[2], 1500)
        self.assertIsNone(controller.yaw_deadline)
        np.testing.assert_array_equal(controller.room_target, (1.2, 2.))
        self.assertGreater(controller.desired_velocity.x, 0)

    def test_xy_learns_a_constant_push_from_local_flow_without_uwb(self):
        controller = self.controller()
        controller.room_ready_callback(NS(data=False))  # No UWB anchors.
        current = controller.current_state
        velocity = current.twist_with_covariance.twist.linear
        velocity.x, velocity.y = .08, -.08  # Steady drift right and backward, as seen in flight.
        for _ in range(300):
            current.header.stamp = Stamp(self.ros_now)
            controller.current_state_callback(current)
            controller.step()
            self.ros_now += 1 / 60.0
        self.assertLess(controller.velocity.integral[0], -.05, 'learn to push left')
        self.assertGreater(controller.velocity.integral[1], .05, 'learn to push forward')
        learned = list(controller.velocity.integral)
        # Estimate lost (e.g. below flow height while landing): keep cancelling the push
        # with the learned trim, but do not learn from stale data.
        controller.local_ready_callback(NS(data=False))
        for _ in range(60):
            current.header.stamp = Stamp(self.ros_now)
            controller.current_state_callback(current)
            output = controller.step()
            self.ros_now += 1 / 60.0
        self.assertEqual(controller.velocity.integral, learned)
        self.assertLess(output[0], 1500, 'still leaning left against the push')
        self.assertGreater(output[1], 1500, 'still leaning forward against the push')
        controller.current_mode_callback(NS(mode='ARMED'))  # Next flight starts fresh.
        self.assertEqual(controller.velocity.integral, [0.0, 0.0])

    def test_xy_output_limits(self):
        controller = self.controller()
        controller.current_state.twist_with_covariance.twist.linear.x = -10.
        controller.current_state.twist_with_covariance.twist.linear.y = 10.
        controller.current_state_callback(controller.current_state)
        roll, pitch = controller.step()[:2]
        limit = 500 * 5.0 / 60.0
        self.assertAlmostEqual(roll, 1500 + limit)
        self.assertAlmostEqual(pitch, 1500 - limit)

if __name__ == '__main__':
    unittest.main()
