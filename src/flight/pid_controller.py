#!/usr/bin/env python

import tf
import sys
import os
import rospy
import signal
import functools
import math
import threading
import numpy as np
from flight.altitude_controller import AltitudeController
from flight.settings import load_coordination_settings, load_flight_settings, load_position_settings
from flight.velocity_controller import VelocityController
from geometry_msgs.msg import Point, Vector3, Pose, Twist, PoseStamped, PoseWithCovarianceStamped
from pidrone_pkg.msg import AnchorLayout, FlightReadiness, Mode, RC, State
from std_msgs.msg import Empty, Bool, UInt32, Float32
from localization.fusion import anchor_outline, inside_outline, rotate, target_velocity
from flight.distance_guard import DistanceGuard, fresh, uncertainty, automatic_coordination
from localization import monotonic

def synchronized(method):
    """Keep ROS callbacks from changing a target halfway through a PID step."""
    @functools.wraps(method)
    def call(self, *args, **kwargs):
        with self.lock:
            return method(self, *args, **kwargs)
    return call


class PIDController(object):
    ''' Controls the flight of the drone by running a PID controller on the
    error calculated by the desired and current velocity and position of the drone
    '''

    def __init__(self, flight_settings=None, coordination_settings=None):
        self.lock = threading.RLock()
        self.current_mode = 'DISARMED'
        self.desired_mode = 'DISARMED'
        flight = load_flight_settings() if flight_settings is None else flight_settings
        self.takeoff_height = float(rospy.get_param('/pidrone/altitude/takeoff_height', flight['takeoff_height_m']))
        self.requested_takeoff_height = None
        altitude = rospy.get_param('/pidrone/altitude/controller', flight['altitude'])
        self.altitude = AltitudeController(flight_settings=flight, **altitude)
        self.measurement_timeout = float(rospy.get_param('/pidrone/altitude/measurement_timeout',
                                                         flight['measurement_timeout_s']))

        self.position_control = False

        self.current_position = Point()
        self.desired_position = Point(z=self.takeoff_height)
        self.current_velocity = Vector3()
        self.desired_velocity = Vector3()

        self.desired_velocity_travel_distance = 0.1  # m before a manual command expires
        self.velocity_deadline = self.yaw_deadline = None

        velocity = rospy.get_param('/pidrone/velocity/controller', flight['velocity'])
        self.velocity = VelocityController(flight_settings=flight, **velocity)

        self.pid_error = Vector3()  # Horizontal velocity error, m/s.

        settings = load_position_settings()
        self.hold_gain = settings['hold_gain']
        self.hold_speed_limit = settings['hold_speed_limit_m_s']
        self.position_release_distance = settings['release_distance_m']
        self.room_prediction_timeout = settings['room_prediction_timeout_s']

        self.desired_yaw_velocity = 0

        self.roll = self.pitch = self.yaw = 0.0

        self.current_state = State()

        self.cmdpub = None

        self.local_estimate_ready = self.room_estimate_ready = False
        self.horizontal_velocity_fault = False
        self.room_pose = self.room_target = self.room_anchors = None
        self.room_generation = None
        coordination = load_coordination_settings() if coordination_settings is None else coordination_settings
        self.state_timeout = coordination['state_timeout_s']
        self.selection_timeout = coordination['selection_timeout_s']
        self.coordination_config = rospy.get_param('/pidrone/coordination', None)
        self.distance_guard = None
        self.peer_state = self.peer_received = None
        self.peer_preview = self.peer_preview_received = None
        self.coordination_status_pub = None
        self.preflight_pub = None
        self.coordination_published = None
        self.coordination_published_at = None
        self.coordination_status = 'disabled'
        self.coordination_error = ''
        self.coordination_enabled = False
        self.coordination_active = False
        self.coordination_selection = self.coordination_selection_received = None
        if self.coordination_config is not None:
            try:
                config = self.coordination_config
                if not isinstance(config, dict):
                    raise ValueError('Coordination must be a parameter dictionary')
                own, peer = config['drone_id'], config['peer_id']
                if (not all(isinstance(v, (str, type(u''))) and v for v in (own, peer)) or own == peer):
                    raise ValueError('Use two distinct drone identities')
                speed_limit = min(.15, self.hold_speed_limit)
                # The first ID alphabetically leads; the follower needs extra speed.
                if own < peer:
                    speed_limit *= 2. / 3.
                self.distance_guard = DistanceGuard(float(config['min_distance']),
                    float(config['max_distance']), float(config['nominal_separation_m']),
                    self.hold_gain, speed_limit, follow_peer=own > peer)
                self.coordination_status = 'waiting_for_peer'
            except (KeyError, TypeError, ValueError) as error:
                # If the guard is enabled, block horizontal motion, not altitude control.
                self.coordination_error = 'invalid_configuration'
                rospy.logwarn('Distance control configuration: %s', error)

    @synchronized
    def coordination_enabled_callback(self, msg):
        # An explicit operator override lasts until changed while disarmed.
        if self.current_mode == 'DISARMED':
            self.coordination_enabled = bool(msg.data)
            self.coordination_active = self.coordination_enabled

    @synchronized
    def coordination_selection_callback(self, msg):
        # Keep the flight setup through connection losses after arming.
        if self.current_mode == 'DISARMED':
            self.coordination_selection = msg.data
            self.coordination_selection_received = monotonic()

    def accept_peer(self, msg, previous):
        config = self.coordination_config
        if (self.distance_guard is None or msg.drone_id != config['peer_id']
                or msg.recipient_id != config['drone_id']):
            return False
        stamp = msg.header.stamp.to_sec()
        if not fresh(stamp, rospy.get_time(), self.state_timeout):
            return False
        # Repeated packets must not extend the freshness timeout.
        return previous is None or stamp > previous.header.stamp.to_sec()

    @synchronized
    def peer_preview_callback(self, msg):
        # Use this stream only before takeoff.
        if self.current_mode in ('DISARMED', 'ARMED') and self.accept_peer(msg, self.peer_preview):
            self.peer_preview, self.peer_preview_received = msg, monotonic()

    @synchronized
    def peer_state_callback(self, msg):
        if not self.accept_peer(msg, self.peer_state):
            return
        self.peer_state, self.peer_received = msg, monotonic()
        if self.current_mode == 'FLYING' and self.coordination_enabled:
            # Once a peer joins, keep paired protection until disarm.
            self.coordination_active = True

    def peer_margin(self, peer, received):
        """Validate both positions and return their combined uncertainty."""
        pose = self.room_pose
        if self.coordination_error:
            return None, self.coordination_error
        if not self.room_ready(allow_prediction=False):
            return None, 'local_position_unavailable'
        if (peer is None or not fresh(peer.header.stamp.to_sec(), rospy.get_time(), self.state_timeout) or
                not 0 <= monotonic() - received <= self.state_timeout):
            return None, 'peer_state_stale'
        if peer.header.frame_id != pose.header.frame_id or peer.recipient_generation != self.room_generation:
            return None, 'reference_mismatch'
        try:
            margin = uncertainty(pose.pose.covariance) + uncertainty(peer.pose.covariance)
        except (ValueError, TypeError, IndexError, OverflowError):
            return None, 'invalid_covariance'
        return margin, ''

    def flight_readiness(self):
        report = FlightReadiness()
        report.mode = self.current_mode
        report.paired = self.coordination_enabled and self.coordination_active
        if self.current_mode not in ('DISARMED', 'ARMED'):
            report.reason = 'already_flying'
            return report
        if self.current_mode == 'DISARMED':
            received = self.coordination_selection_received
            if received is None or not 0 <= monotonic() - received <= self.selection_timeout:
                report.reason = 'flight_setup_unavailable'
                return report
            report.paired = self.coordination_enabled and bool(self.coordination_selection)
        if self.coordination_enabled and (self.coordination_error or self.distance_guard is None):
            report.reason = self.coordination_error or 'guard_unavailable'
            return report
        if not self.local_ready():
            report.reason = 'local_estimate_unavailable'
            return report
        report.header = self.current_state.header
        if report.paired:
            peer = self.peer_preview
            margin, report.reason = self.peer_margin(peer, self.peer_preview_received)
            if margin is None:
                return report
            p, other = self.room_pose.pose.pose.position, peer.pose.pose.position
            try:
                report.reason = self.distance_guard.preflight((p.x, p.y), (other.x, other.y), margin)
            except (ValueError, TypeError, OverflowError):
                report.reason = 'invalid_state'
            if report.reason:
                return report
            report.header = min((self.current_state.header, self.room_pose.header, peer.header),
                                key=lambda header: header.stamp.to_sec())
        report.ready, report.reason = True, 'ready'
        return report

    def coordinated_velocity(self, requested):
        """Filter the final body XY request after all route/hold corrections."""
        peer, pose = self.peer_state, self.room_pose
        margin, error = self.peer_margin(peer, self.peer_received)
        if error:
            return (0, 0), error
        p, q = pose.pose.pose.position, pose.pose.pose.orientation
        angle = tf.transformations.euler_from_quaternion((q.x, q.y, q.z, q.w))[2]
        world, status = self.distance_guard.filter(
            (p.x, p.y), (peer.pose.pose.position.x, peer.pose.pose.position.y),
            (peer.velocity.x, peer.velocity.y), rotate(requested, angle), margin)
        return rotate(world, -angle), status

    def local_ready(self):
        return (self.local_estimate_ready and not self.horizontal_velocity_fault
                and self.altitude_state_issue(rospy.get_time()) is None)

    def altitude_state_issue(self, now):
        stamp = self.current_state.header.stamp.to_sec()
        if stamp <= 0:
            return 'no state received'
        age = now - stamp
        if not 0 <= age <= self.measurement_timeout:
            return 'state age %.3f s outside [0, %.3f] s' % (age, self.measurement_timeout)
        if not np.isfinite(self.current_position.z):
            return 'nonfinite height'
        return None

    def room_ready(self, allow_prediction=True):
        timeout = self.room_prediction_timeout if allow_prediction else self.measurement_timeout
        return (self.local_ready() and self.room_estimate_ready
                and self.room_pose is not None
                and 0 <= rospy.get_time() - self.room_pose.header.stamp.to_sec() <= timeout)

    @synchronized
    def local_ready_callback(self, msg):
        self.local_estimate_ready = msg.data

    @synchronized
    def horizontal_velocity_fault_callback(self, msg):
        self.horizontal_velocity_fault = bool(msg.data)

    @synchronized
    def room_ready_callback(self, msg):
        self.room_estimate_ready = msg.data

    @synchronized
    def room_pose_callback(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if (msg.header.frame_id and np.all(np.isfinite([p.x, p.y, p.z, q.x, q.y, q.z, q.w]))
                and q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w > 1e-12):
            self.room_pose = msg

    @synchronized
    def room_anchors_callback(self, msg):
        self.room_anchors = msg

    @synchronized
    def room_generation_callback(self, msg):
        if self.room_generation is not None and self.room_generation != msg.data:
            self.cancel_room_target()
            self.peer_state = self.peer_received = None
            self.peer_preview = self.peer_preview_received = None
        self.room_generation = msg.data

    @synchronized
    def cancel_room_target(self, _msg=None):
        if self.room_target is not None:
            self.room_target = None
            self.desired_velocity.x = self.desired_velocity.y = 0
            self.desired_position.x, self.desired_position.y = self.current_position.x, self.current_position.y

    @synchronized
    def room_target_callback(self, msg):
        if (not self.room_ready(allow_prediction=False) or self.current_mode != 'FLYING'
                or msg.header.frame_id != self.room_pose.header.frame_id
                or not 0 <= rospy.get_time() - msg.header.stamp.to_sec() <= 0.5
                or not np.all(np.isfinite([msg.pose.position.x, msg.pose.position.y]))):
            rospy.logwarn('Ignoring room target: flight mode, frames or localization unavailable')
            return
        anchors = self.room_anchors
        if (anchors is None or anchors.header.frame_id != msg.header.frame_id
                or not 0 <= rospy.get_time() - anchors.header.stamp.to_sec() <= 0.5):
            return
        outline = anchor_outline(anchors.anchor_ids, [(p.x, p.y, p.z) for p in anchors.positions])
        if outline is None:
            return
        point = np.array([msg.pose.position.x, msg.pose.position.y])
        if not inside_outline(point, outline):
            rospy.logwarn('Ignoring room target outside anchor outline')
            return
        self.room_target = point
        self.desired_velocity.x = self.desired_velocity.y = 0
        self.position_control = True
        self.position_control_pub.publish(True)

    @synchronized
    def current_state_callback(self, state):
        self.current_state = state
        pose = state.pose_with_covariance.pose
        self.current_position = pose.position
        self.current_velocity = state.twist_with_covariance.twist.linear
        q = pose.orientation
        self.roll, self.pitch, self.yaw = tf.transformations.euler_from_quaternion((q.x, q.y, q.z, q.w))

    @synchronized
    def desired_pose_callback(self, msg):
        """Apply a relative pose command."""
        desired_z = self.desired_position.z + msg.position.z
        if not np.all(np.isfinite((msg.position.x, msg.position.y, desired_z))) or desired_z < 0:
            rospy.logwarn('Ignoring invalid relative pose target')
            return
        self.cancel_room_target()
        self.altitude.cancel_takeoff()
        self.altitude.cancel_landing()
        if msg.position.x or msg.position.y or not self.position_control:
            # A relative altitude-only command must not move an active X/Y hold
            # point to the drone's latest (possibly drifting) position.
            offset = rotate((msg.position.x, msg.position.y), self.yaw)
            self.desired_position.x = self.current_position.x + offset[0]
            self.desired_position.y = self.current_position.y + offset[1]
        self.desired_position.z = desired_z

    @synchronized
    def takeoff_height_callback(self, msg):
        """Set an absolute takeoff destination without canceling the climb ramp."""
        if not np.isfinite(msg.data) or msg.data <= 0:
            rospy.logwarn('Ignoring invalid takeoff height: %s', msg.data)
            return
        self.requested_takeoff_height = msg.data
        self.desired_position.z = msg.data

    @synchronized
    def landing_callback(self, msg):
        """Descend using the floor height measured before this flight."""
        if self.current_mode != 'FLYING':
            rospy.logwarn('Ignoring landing request outside flight mode')
            return
        try:
            self.altitude.start_landing(msg.data)
        except ValueError as error:
            rospy.logwarn('Ignoring landing request: %s', error)
            return
        self.desired_position.z = msg.data

    @synchronized
    def desired_twist_callback(self, msg):
        if not np.all(np.isfinite((msg.linear.x, msg.linear.y, msg.angular.z))):
            rospy.logwarn('Ignoring invalid velocity target')
            return
        self.cancel_room_target()
        if self.position_control:
            self.position_control = False
            self.position_control_pub.publish(False)
        self.desired_velocity.x = msg.linear.x
        self.desired_velocity.y = msg.linear.y
        self.desired_yaw_velocity = msg.angular.z
        now = rospy.get_time()
        speed = math.hypot(msg.linear.x, msg.linear.y)
        self.velocity_deadline = now + self.desired_velocity_travel_distance / speed if speed else None
        self.yaw_deadline = now + 0.25 if self.desired_yaw_velocity else None

    @synchronized
    def current_mode_callback(self, msg):
        previous = self.current_mode
        if previous == 'DISARMED' and msg.mode in ('ARMED', 'FLYING'):
            received = self.coordination_selection_received
            fresh_selection = received is not None and 0 <= monotonic() - received <= self.selection_timeout
            # An enabled guard defaults to paired protection if the selection is invalid.
            self.coordination_active = self.coordination_enabled and (
                bool(self.coordination_selection) if fresh_selection and not self.coordination_error else True)
        if msg.mode == 'DISARMED' and previous != 'DISARMED':
            self.requested_takeoff_height = None
            self.coordination_selection = self.coordination_selection_received = None
            self.coordination_active = self.coordination_enabled
        self.current_mode = msg.mode
        if previous != msg.mode:
            self.cancel_room_target()
            self.peer_state = self.peer_received = None
            self.peer_preview = self.peer_preview_received = None
            self.altitude.cancel_takeoff()
            self.altitude.cancel_landing()
            rospy.loginfo('PID mode %s -> %s', previous, msg.mode)
            if msg.mode in ('ARMED', 'FLYING'):
                self.reset()
                if msg.mode == 'FLYING':
                    self.altitude.start_takeoff(self.current_position.z, rospy.get_time())
                if msg.mode == 'ARMED' and hasattr(self, 'position_control_pub'):
                    self.position_control_pub.publish(False)

    @synchronized
    def desired_mode_callback(self, msg):
        self.desired_mode = msg.mode

    @synchronized
    def position_control_callback(self, msg):
        if bool(msg.data) != self.position_control:
            self.desired_velocity.x = self.desired_velocity.y = 0
            self.velocity_deadline = None
        if not msg.data:
            self.cancel_room_target()
        if msg.data and not self.position_control:
            self.desired_position.x, self.desired_position.y = self.current_position.x, self.current_position.y
        self.position_control = msg.data

    @synchronized
    def reset_callback(self, empty):
        """Reset the XY target to the current position and stop XY motion."""
        self.cancel_room_target()
        self.altitude.cancel_landing()
        self.desired_position.x, self.desired_position.y = self.current_position.x, self.current_position.y
        self.desired_velocity.x = self.desired_velocity.y = 0

    @synchronized
    def step(self):
        """Compute roll, pitch, yaw, and throttle commands."""
        self.expire_velocity_command()
        xy_ready = self.calc_error()

        # Learn trim from fresh EKF velocity using the spacing-adjusted request.
        now = rospy.get_time()
        command = self.velocity.step((self.pid_error.x, self.pid_error.y), now, xy_ready,
                                     velocity_fault=self.horizontal_velocity_fault)
        command.append(1500 + self.desired_yaw_velocity)
        tilt_cos = np.cos(self.roll) * np.cos(self.pitch)
        command.append(self.altitude.step(self.desired_position.z, self.current_position.z,
                                          self.current_velocity.z, tilt_cos, now))
        return command

    def expire_velocity_command(self):
        """Expire manual commands before computing the current PID output."""
        now = rospy.get_time()
        if self.velocity_deadline is not None and now >= self.velocity_deadline:
            self.desired_velocity.x = self.desired_velocity.y = 0
            self.velocity_deadline = None
        if self.yaw_deadline is not None and now >= self.yaw_deadline:
            self.desired_yaw_velocity = 0
            self.yaw_deadline = None

    @synchronized
    def calc_error(self):
        """Apply horizontal position and spacing corrections to the velocity error."""
        xy_ready = self.local_ready()
        if not xy_ready or (self.room_target is not None and not self.room_ready()):
            # Pause motion during a gap while preserving the hold target and learned trim.
            self.desired_velocity.x = self.desired_velocity.y = 0
        elif self.room_target is not None:
            p, q = self.room_pose.pose.pose.position, self.room_pose.pose.pose.orientation
            yaw = tf.transformations.euler_from_quaternion((q.x, q.y, q.z, q.w))[2]
            self.desired_velocity.x, self.desired_velocity.y = target_velocity(
                self.room_target, (p.x, p.y), yaw, self.hold_gain, self.hold_speed_limit)

        if xy_ready:
            self.pid_error.x = self.desired_velocity.x - self.current_velocity.x
            self.pid_error.y = self.desired_velocity.y - self.current_velocity.y
        else:
            self.pid_error.x = self.pid_error.y = 0
        if xy_ready and self.position_control and self.room_target is None:
            target = (self.desired_position.x, self.desired_position.y)
            position = (self.current_position.x, self.current_position.y)
            distance = math.hypot(target[0] - position[0], target[1] - position[1])
            if distance >= self.position_release_distance:
                self.position_control = False
                self.position_control_pub.publish(False)
            else:
                right, forward = target_velocity(target, position, self.yaw, self.hold_gain, self.hold_speed_limit)
                self.pid_error.x += right
                self.pid_error.y += forward
        if not self.coordination_enabled:
            self.coordination_status = 'disabled'
        elif self.coordination_config is not None and self.coordination_active and self.current_mode == 'FLYING':
            # Include room targets and local position corrections.
            # Do not overwrite the route's requested velocity or its stored target.
            requested = (self.current_velocity.x + self.pid_error.x,
                         self.current_velocity.y + self.pid_error.y)
            command, self.coordination_status = self.coordinated_velocity(requested)
            for axis, value in zip(('x', 'y'), command):
                measured = getattr(self.current_velocity, axis)
                setattr(self.pid_error, axis, value - measured if xy_ready and np.isfinite(measured) else 0)
        elif self.coordination_config is not None:
            self.coordination_status = 'inactive' if self.coordination_active else 'solo'
        report = self.flight_readiness() if self.preflight_pub is not None else None
        status = (self.coordination_status, self.current_mode,
                  (report.ready, report.reason, report.paired) if report is not None else None)
        now = monotonic()
        if (status != self.coordination_published or self.coordination_published_at is None
                or now - self.coordination_published_at >= 0.1):
            if self.coordination_status_pub is not None:
                self.coordination_status_pub.publish(self.coordination_status)
            if report is not None:
                self.preflight_pub.publish(report)
            self.coordination_published, self.coordination_published_at = status, now
        return xy_ready

    def reset(self):
        """Reset targets, command deadlines and PID state for a flight mode change."""
        height = self.takeoff_height if self.requested_takeoff_height is None else self.requested_takeoff_height
        self.desired_position = Point(self.current_position.x, self.current_position.y, height)
        rospy.loginfo("PID reset target=%s m source=%s", self.desired_position.z, __file__)
        self.desired_velocity = Vector3()
        self.desired_yaw_velocity = 0
        self.velocity_deadline = self.yaw_deadline = None
        self.velocity.reset()
        self.altitude.reset()

    def ctrl_c_handler(self, signal, frame):
        """ Gracefully handles ctrl-c """
        print('Caught ctrl-c\n Stopping Controller')
        sys.exit()

    def publish_cmd(self, cmd):
        """Publish the controls to /pidrone/fly_commands """
        msg = RC()
        msg.roll = cmd[0]
        msg.pitch = cmd[1]
        msg.yaw = cmd[2]
        msg.throttle = cmd[3]
        self.cmdpub.publish(msg)


def main():
    node_name = os.path.splitext(os.path.basename(__file__))[0]
    rospy.init_node(node_name)

    coordination = load_coordination_settings()
    if not rospy.has_param('/pidrone/coordination'):
        try:
            config = automatic_coordination(coordination, os.environ.get('ROS_MASTER_URI', ''))
        except ValueError as error:
            # Keep the PID running; an enabled guard will block horizontal motion.
            rospy.logwarn('Automatic coordination configuration: %s', error)
            config = {}
        rospy.set_param('/pidrone/coordination', config)
    flight = load_flight_settings()
    for controller in ('altitude', 'velocity'):
        namespace = '/pidrone/{}/controller'.format(controller)
        if not rospy.has_param(namespace):
            rospy.set_param(namespace, flight[controller])

    pid_controller = PIDController(flight, coordination)

    pid_controller.cmdpub = rospy.Publisher('/pidrone/fly_commands', RC, queue_size=1, tcp_nodelay=True)
    pid_controller.position_control_pub = rospy.Publisher('/pidrone/position_control', Bool, queue_size=1)
    pid_controller.heartbeat_pub = rospy.Publisher('/pidrone/heartbeat/pid_controller', Empty, queue_size=1)

    rospy.Subscriber('/pidrone/state', State, pid_controller.current_state_callback,
                     queue_size=1, tcp_nodelay=True)
    rospy.Subscriber('/pidrone/desired/pose', Pose, pid_controller.desired_pose_callback)
    rospy.Subscriber('/pidrone/desired/land', Float32, pid_controller.landing_callback, queue_size=1)
    rospy.Subscriber('/pidrone/desired/takeoff_height', Float32, pid_controller.takeoff_height_callback, queue_size=1)
    rospy.Subscriber('/pidrone/desired/twist', Twist, pid_controller.desired_twist_callback)
    rospy.Subscriber('/pidrone/mode', Mode, pid_controller.current_mode_callback)
    rospy.Subscriber('/pidrone/desired/mode', Mode, pid_controller.desired_mode_callback)
    rospy.Subscriber('/pidrone/position_control', Bool, pid_controller.position_control_callback)
    rospy.Subscriber('/pidrone/reset_transform', Empty, pid_controller.reset_callback)
    from pidrone_pkg.msg import PeerState
    from std_msgs.msg import String
    pid_controller.coordination_status_pub = rospy.Publisher('/pidrone/coordination/status', String, queue_size=1)
    pid_controller.preflight_pub = rospy.Publisher('/pidrone/coordination/preflight', FlightReadiness, queue_size=1)
    rospy.Subscriber('/pidrone/coordination/enabled', Bool, pid_controller.coordination_enabled_callback, queue_size=1)
    rospy.Subscriber('/pidrone/coordination/paired', Bool, pid_controller.coordination_selection_callback, queue_size=1)
    rospy.Subscriber('/pidrone/coordination/peer', PeerState, pid_controller.peer_state_callback, queue_size=1)
    rospy.Subscriber('/pidrone/coordination/peer_preview', PeerState, pid_controller.peer_preview_callback, queue_size=1)
    rospy.Subscriber('/pidrone/localization/local_ready', Bool, pid_controller.local_ready_callback, queue_size=1)
    rospy.Subscriber('/pidrone/localization/horizontal_velocity_fault', Bool,
                     pid_controller.horizontal_velocity_fault_callback, queue_size=1)
    rospy.Subscriber('/pidrone/localization/ready', Bool, pid_controller.room_ready_callback, queue_size=1)
    rospy.Subscriber('/pidrone/localization/fused', PoseWithCovarianceStamped, pid_controller.room_pose_callback, queue_size=1)
    rospy.Subscriber('/pidrone/localization/anchors', AnchorLayout, pid_controller.room_anchors_callback, queue_size=1)
    rospy.Subscriber('/pidrone/localization/generation', UInt32, pid_controller.room_generation_callback, queue_size=1)
    rospy.Subscriber('/pidrone/desired/room_target', PoseStamped, pid_controller.room_target_callback, queue_size=1)
    rospy.Subscriber('/pidrone/desired/cancel_room_target', Empty, pid_controller.cancel_room_target, queue_size=1)

    signal.signal(signal.SIGINT, pid_controller.ctrl_c_handler)
    loop_rate = rospy.Rate(60)
    print('PID Controller Started')
    while not rospy.is_shutdown():
        # Validate and use the same state under the callback lock.
        with pid_controller.lock:
            issue = pid_controller.altitude_state_issue(rospy.get_time())
            if issue is None:
                pid_controller.heartbeat_pub.publish(Empty())
                fly_command = pid_controller.step()
                if pid_controller.current_mode == 'FLYING' and pid_controller.desired_mode == 'FLYING':
                    pid_controller.publish_cmd(fly_command)
                    rospy.logdebug_throttle(1, 'Altitude target=%s estimated=%.3f m climb=%.3f m/s throttle=%.1f' % (
                        pid_controller.altitude.target, pid_controller.current_position.z,
                        pid_controller.current_velocity.z, fly_command[3]))
        if issue is not None:
            # The FC's existing watchdog handles the missing PID heartbeat.
            rospy.logwarn_throttle(1, 'Altitude unavailable on /pidrone/state: %s. '
                                   'See /pidrone/localization/fusion_status and /pidrone/ekf/status' % issue)
        loop_rate.sleep()


if __name__ == '__main__':
    main()
