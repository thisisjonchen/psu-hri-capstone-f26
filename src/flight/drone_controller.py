#!/usr/bin/env python

import logging
import math
import time

import numpy as np
import rosnode
import rospy
import tf
from rosgraph.roslogging import RosStreamHandler
from geometry_msgs.msg import Pose, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from pidrone_pkg.msg import AnchorLayout, Battery, Mode, PeerState, TagMap, TagTable
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Empty, Float32
from flight.settings import load_flight_settings, load_position_settings
from localization.fusion import anchor_outline, inside_outline, rotate, target_velocity
from localization.rotations import quaternion_matrix


def eased(now, start, span):
    """Fraction along an eased path s = (1 - cos(pi u)) / 2 at now, and its rate (1/s)."""
    u = min(1.0, max(0.0, (now - start) / span)) if span > 0 else 1.0
    rate = math.pi / 2 * math.sin(math.pi * u) / span if 0 < u < 1 else 0.0
    return (1 - math.cos(math.pi * u)) / 2, rate


class _RoutineConsoleFilter(logging.Filter):
    def filter(self, record):
        return not (record.name == 'rosout' and record.levelno == logging.WARNING and
                    record.getMessage() ==
                    'Inbound TCP/IP connection failed: connection from sender terminated '
                    'before handshake header received. 0 bytes were received. '
                    'Please check sender for additional details.')


class MovementShortfall(RuntimeError):
    """A move ended without reaching its target; flight checks still passed."""


class Drone(object):

    # Control Variables
    ARM_SECONDS = 1.0 # Motors idle this long after arming before flying
    TAKEOFF_TIMEOUT_SECONDS = 20.0 # Longest climb and settle after FLYING, solo or paired
    TOUCHDOWN_HEIGHT_M = 0.10 # Below this far above the ground, a stalled descent is touchdown
    TOUCHDOWN_PROGRESS_M = 0.01 # A new lowest height must be this much lower to count as descending
    TOUCHDOWN_STALL_SECONDS = 1.0 # Disarm after this long without descending below the threshold
    PEER_ATTACHED_SECONDS = 1.0 # Peer telemetry this recent means both drones are connected
    PLAN_POSE_SECONDS = 3.0 # Oldest own or peer position for planning, accepting and starting a paired plan
    SENSOR_LOSS_SECONDS = 3.0 # Flight continues through mode, range or position gaps up to this long
    MOVE_ARRIVE_M = 0.06 # Paired arrival position window on each heading-level body axis
    MOVE_SETTLE_SPEED = 0.05 # Maximum horizontal speed (m/s) for a settled paired arrival
    MOVE_SETTLE_SECONDS = 0.5 # Continuous fresh, near-target, low-speed observations before arrival
    PICKUP_MAX_SPEED = 0.25 # Planar command cap during the timed pick-up sweep (setpoint speed plus correction)
    PEER_DISTANCE_SECONDS = 1.0 # Average the distance to the peer over this long
    YAW_GAIN = 2.0 # RC microseconds of yaw stick per degree of heading error
    YAW_COMMAND_LIMIT = 50.0 # Same stick deflection as the dashboard yaw keys
    YAW_SETTLE_SECONDS = 0.5 # How long heading must stay within tolerance

    # AprilTags (apriltag_detection_drone zones)
    PAYLOAD_TAG_ID = 0
    DROP_OFF_TAG_ID = 1
    LEADER_ID = 'drone1' # coordination.LEADER; its payload state is authoritative

    def __init__(self):
        # Routines initialize rospy first. Quiet this exact console warning while
        # retaining it in the node's log file and on /rosout for diagnosis.
        for handler in logging.getLogger('rosout').handlers:
            if isinstance(handler, RosStreamHandler):
                handler.addFilter(_RoutineConsoleFilter())
        flight = load_flight_settings()
        self.estimate_timeout = float(rospy.get_param('/pidrone/altitude/measurement_timeout',
                                                      flight['measurement_timeout_s']))
        self.takeoff_height = float(rospy.get_param('/pidrone/altitude/takeoff_height', flight['takeoff_height_m']))
        # The PID publishes the altitude settings it flies with; timed plans use the same rates.
        altitude = dict(rospy.get_param('/pidrone/altitude/controller', flight['altitude']))
        self.takeoff_rate = float(altitude['takeoff_rate'])
        self.landing_rate = float(altitude['landing_rate'])
        self.landing_final_rate = float(altitude['landing_final_rate'])
        self.landing_slow_height = float(altitude['landing_slow_height_m'])
        settings = load_position_settings()
        self.xy_hold_gain = settings['hold_gain']
        self.xy_speed_limit = settings['hold_speed_limit_m_s']
        self.room_prediction_timeout = settings['room_prediction_timeout_s']
        self.move_gain = settings['move_gain']
        self.move_tolerance = settings['move_tolerance_m']
        self.altitude_tolerance = settings['altitude_tolerance_m']
        self.altitude_settle = settings['altitude_settle_s']
        self.max_floor_height = flight['max_floor_height_m']
        self.min_start_v = flight['min_start_v']
        self.low_flight_v = flight['low_flight_v']
        self.land_disarm_clearance = flight['land_disarm_clearance_m']
        self.log = None  # run_log.RunLog when the routine runs with --log
        self.routine_path = None  # optional room_course.RoutinePath for stage previews
        self.mode = None
        self.mode_at = 0
        self.height = None
        self.height_at = 0
        self.ground_height = None
        self.target_height = self.takeoff_height
        self.xy_anchor = None
        self.xy_frame = None
        self.xy_local = True
        self.fused_pose = None
        self.local_pose = None
        self.voltage = None
        self.battery_at = 0
        self.low_voltage_at = None
        self.mode_pub = rospy.Publisher('/pidrone/desired/mode', Mode, queue_size=1)
        self.twist_pub = rospy.Publisher('/pidrone/desired/twist', Twist, queue_size=1)
        self.pose_pub = rospy.Publisher('/pidrone/desired/pose', Pose, queue_size=1)
        self.landing_pub = rospy.Publisher('/pidrone/desired/land', Float32, queue_size=1)
        self.takeoff_pub = rospy.Publisher('/pidrone/desired/takeoff_height', Float32, queue_size=1)
        self.position_mode_pub = rospy.Publisher('/pidrone/position_control', Bool, queue_size=1)
        self.heartbeat_pub = rospy.Publisher(
            '/pidrone/heartbeat/web_interface', Empty, queue_size=1)
        # The dashboard's peer relay streams the other drone's pose while both are connected.
        self.peer = self.peer_at = None
        rospy.Subscriber('/pidrone/coordination/peer', PeerState, self._peer_received, queue_size=1)
        # Tag table for this run only: tag id -> (x, y, observed seconds); newest reading wins.
        self.started = rospy.get_time()
        self.tags = {}
        self.payload_attached = False
        self.carrying = False  # this drone's routine attached the payload (leader)
        self.tags_pub = rospy.Publisher('/pidrone/coordination/tags', TagTable, queue_size=1)
        rospy.Subscriber('/pidrone/apriltag/map', TagMap, self._tag_map_received, queue_size=1)
        self.anchors = None
        rospy.Subscriber('/pidrone/localization/anchors', AnchorLayout, self._anchors_received, queue_size=1)
        rospy.Subscriber('/pidrone/mode', Mode, self._mode_received)
        rospy.Subscriber('/pidrone/range', Range, self._range_received)
        rospy.Subscriber('/pidrone/localization/fused', PoseWithCovarianceStamped,
                         self._fused_received, queue_size=1)
        rospy.Subscriber('/pidrone/localization/odometry', Odometry,
                         self._local_received, queue_size=1)
        rospy.Subscriber('/pidrone/battery', Battery, self._battery_received)
        self.heartbeat = rospy.Timer(
            rospy.Duration(0.5), self._heartbeat)
        rospy.on_shutdown(self.heartbeat.shutdown)
        self.tag_timer = rospy.Timer(rospy.Duration(0.1), self._publish_tags)
        rospy.on_shutdown(self.tag_timer.shutdown)

    def _heartbeat(self, event):
        if rospy.is_shutdown():
            return
        try:
            self.heartbeat_pub.publish(Empty())
        except rospy.ROSException:
            # Shutdown can close the publisher after the check above. Do not
            # obscure the original routine error with a timer-thread traceback.
            if not rospy.is_shutdown():
                raise

    def _peer_received(self, msg):
        self.peer, self.peer_at = msg, time.time()
        table, leader = msg.tags, msg.drone_id == self.LEADER_ID
        if leader:
            self.payload_attached = table.payload_attached
        if not self._tag_frame(msg.header.frame_id):
            return
        for entry in zip(table.tag_ids, table.tag_x, table.tag_y, table.tag_observed):
            self._merge_tag(entry[0], entry[1], entry[2], entry[3].to_sec(), leader, 'peer')

    def _tag_map_received(self, msg):
        if not self._tag_frame(msg.header.frame_id):
            return
        for tag_id, p, observed in zip(msg.tag_ids, msg.positions, msg.observed):
            if observed.to_sec() >= self.started:
                self._merge_tag(tag_id, p.x, p.y, observed.to_sec(), False, 'camera')

    def _tag_frame(self, frame):
        return self.fused_pose is not None and frame == self.fused_pose.header.frame_id

    def _merge_tag(self, tag_id, x, y, observed, authoritative, source):
        if any(math.isnan(v) or math.isinf(v) for v in (x, y, observed)):
            return
        if tag_id == self.PAYLOAD_TAG_ID and self.payload_attached:
            # While attached, only the leader places the payload, regardless of clock skew.
            if authoritative:
                self.tags[tag_id] = (x, y, observed)
            return
        old = self.tags.get(tag_id)
        if old is None or observed > old[2]:
            self.tags[tag_id] = (x, y, observed)
            self.record('tag', id=tag_id, x=x, y=y, observed=observed, source=source)

    def _publish_tags(self, event):
        if rospy.is_shutdown():
            return
        if self.carrying:
            try:
                (ax, ay), (bx, by) = self.room_xy(), self.peer_xy()
                self._merge_tag(self.PAYLOAD_TAG_ID, (ax + bx) / 2, (ay + by) / 2, rospy.get_time(), True,
                                'carried')
            except RuntimeError as error:
                rospy.logwarn_throttle(5, 'Payload position not updated: %s', error)
        msg = TagTable()
        msg.header.stamp = rospy.Time.from_sec(rospy.get_time())
        msg.header.frame_id = self.fused_pose.header.frame_id if self.fused_pose else ''
        entries = sorted(self.tags.items())
        msg.tag_ids = [tag_id for tag_id, _ in entries]
        msg.tag_x = [entry[0] for _, entry in entries]
        msg.tag_y = [entry[1] for _, entry in entries]
        msg.tag_observed = [rospy.Time.from_sec(entry[2]) for _, entry in entries]
        msg.payload_attached = self.payload_attached
        try:
            self.tags_pub.publish(msg)
        except rospy.ROSException:
            if not rospy.is_shutdown():
                raise

    def tag_xy(self, tag_id):
        """Newest room position of a tag seen by either drone (or set) during this run."""
        if tag_id not in self.tags:
            raise RuntimeError('Tag {} has not been located in this run'.format(tag_id))
        return self.tags[tag_id][:2]

    def set_tag(self, tag_id, x, y):
        """Place a tag by hand; it counts as the newest reading and reaches the peer."""
        if any(math.isnan(v) or math.isinf(v) for v in (x, y)):
            raise ValueError('Tag position must be finite')
        moved = self.tags.get(tag_id, (None, None))[:2] != (x, y)
        self.tags[tag_id] = (x, y, rospy.get_time())
        if moved:  # repeats of the same placement (simulated tags, 10 Hz) are not logged
            self.record('tag', id=tag_id, x=x, y=y, observed=self.tags[tag_id][2], source='set')

    def set_payload_attached(self, attached=True):
        """Leader only: the payload follows the pair's midpoint until set False or disarm."""
        self.payload_attached = self.carrying = bool(attached)
        self.record('payload_attached', attached=self.payload_attached)
        if attached:
            (ax, ay), (bx, by) = self.room_xy(), self.peer_xy()
            self.set_tag(self.PAYLOAD_TAG_ID, (ax + bx) / 2, (ay + by) / 2)

    def record(self, kind, **fields):
        """Add an event to the routine's --log file, if it has one."""
        if self.log is not None:
            self.log.write(kind, **fields)

    def snapshot(self):
        """This drone's state for the --log snapshot; never raises on missing data."""
        now = time.time()
        state = dict(mode=self.mode, height=self.height, height_age=now - self.height_at if self.height_at else None,
                     target_height=self.target_height, ground_height=self.ground_height, voltage=self.voltage,
                     xy_anchor=self.xy_anchor, xy_local=self.xy_local, payload_attached=self.payload_attached,
                     carrying=self.carrying, tags=dict(self.tags))
        for name, msg in (('room', self.fused_pose), ('local', self.local_pose)):
            if msg is not None:
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                state[name] = dict(x=p.x, y=p.y, z=p.z, frame=msg.header.frame_id,
                                   yaw=math.degrees(tf.transformations.euler_from_quaternion((q.x, q.y, q.z, q.w))[2]),
                                   age=rospy.get_time() - msg.header.stamp.to_sec())
        if self.peer is not None:
            p = self.peer.pose.pose.position
            state['peer'] = dict(id=self.peer.drone_id, x=p.x, y=p.y, z=p.z, age=now - self.peer_at)
        return state

    def _anchors_received(self, msg):
        if len(msg.positions) == 4:  # partial reports do not replace the layout
            self.anchors = msg

    def _mode_received(self, msg):
        if msg.mode != self.mode:
            self.record('mode', mode=msg.mode, previous=self.mode)
        self.mode = msg.mode
        self.mode_at = time.time()
        if msg.mode == 'DISARMED':
            self.payload_attached = self.carrying = False  # released at landing

    def _range_received(self, msg):
        if msg.min_range <= msg.range <= msg.max_range:
            self.height = msg.range
            self.height_at = time.time()

    def _fused_received(self, msg):
        self.fused_pose = msg

    def _local_received(self, msg):
        self.local_pose = msg

    def _hold_pose(self, required=True, allow_prediction=False, local=False, max_age=None):
        """Local odometry (IMU/flow, no UWB) or the fused room pose (UWB)."""
        msg = self.local_pose if local else self.fused_pose
        timeout = self.room_prediction_timeout if allow_prediction and not local else self.estimate_timeout
        if max_age is not None:
            timeout = max_age
        if (msg is None or not msg.header.frame_id or
                not 0 <= rospy.get_time() - msg.header.stamp.to_sec() <= timeout):
            if not required:
                return None
            raise RuntimeError(('Local' if local else 'Fused') + ' position is missing/stale')
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = (p.x, p.y, q.x, q.y, q.z, q.w)
        if (any(math.isnan(v) or math.isinf(v) for v in values) or
                q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w < 1e-12):
            raise RuntimeError('Fused position is invalid')
        return msg

    def room_xy(self, max_age=None):
        p = self._hold_pose(max_age=max_age).pose.pose.position
        return p.x, p.y

    def peer_xy(self, max_age=None):
        """The other drone's room position from the peer relay."""
        frame = self._hold_pose(max_age=max_age).header.frame_id
        limit = self.PEER_ATTACHED_SECONDS if max_age is None else max_age
        if self.peer is None or time.time() - self.peer_at > limit:
            raise RuntimeError('Peer position is missing/stale')
        if self.peer.header.frame_id != frame:
            raise RuntimeError('Peer position is in a different frame')
        p = self.peer.pose.pose.position
        return p.x, p.y

    def peer_distance(self):
        """Horizontal distance to the peer drone (m), averaged over PEER_DISTANCE_SECONDS."""
        samples, end = [], time.time() + self.PEER_DISTANCE_SECONDS
        while True:
            (ax, ay), (bx, by) = self.room_xy(), self.peer_xy()
            samples.append(math.hypot(bx - ax, by - ay))
            if time.time() >= end:
                return sum(samples) / len(samples)
            time.sleep(0.1)

    def _outline(self):
        anchors, frame = self.anchors, self._hold_pose().header.frame_id
        outline = None
        if anchors is not None and anchors.header.frame_id == frame:
            outline = anchor_outline(anchors.anchor_ids, [(p.x, p.y) for p in anchors.positions])
        if outline is None:
            raise RuntimeError('Anchor layout is missing or invalid')
        return outline

    def room_center(self):
        """Room (x, y) at the center of the four-anchor outline."""
        x, y = self._outline().mean(axis=0)
        return float(x), float(y)

    def check_in_room(self, points):
        """Raise unless every room point lies inside the four-anchor outline."""
        outline = self._outline()
        for point in points:
            if not inside_outline(np.asarray(point, dtype=float), outline):
                raise ValueError('({:.2f}, {:.2f}) is outside the anchor outline'.format(*point))

    def _battery_received(self, msg):
        voltage = msg.vbat
        if not math.isnan(voltage) and 8.0 <= voltage <= 20.0:
            now = time.time()
            self.voltage = voltage
            self.battery_at = now
            if voltage < self.low_flight_v:
                self.low_voltage_at = self.low_voltage_at or now
            else:
                self.low_voltage_at = None

    def _check_battery(self, require_fresh=False):
        """Raise on a low reading. Missing telemetry raises only with require_fresh (on the
        ground, before arming); in flight, missing telemetry alone does not land the drone."""
        if require_fresh and (self.voltage is None or time.time() - self.battery_at > 1.0):
            raise RuntimeError('Battery telemetry is missing/stale')
        if (self.low_voltage_at is not None and
                time.time() - self.low_voltage_at >= 1.5):
            raise RuntimeError('Battery voltage is low ({:.1f} V)'.format(
                self.voltage))

    def _missed(self, message):
        """A paired step ended short of its target: log it and let the routine continue."""
        rospy.logwarn('%s; continuing', message)
        self.record('missed', message=message)

    def _check_sensors(self):
        now = time.time()
        if now - self.mode_at > self.SENSOR_LOSS_SECONDS:
            raise RuntimeError('Flight controller mode is missing/stale')
        if now - self.height_at > self.SENSOR_LOSS_SECONDS:
            raise RuntimeError('Downward range is missing/stale')

    def _check_flight(self, operation, check_battery=True):
        if self.mode != 'FLYING':
            raise RuntimeError('Flight mode changed during ' + operation)
        self._check_sensors()
        if check_battery:
            self._check_battery()

    @staticmethod
    def _limit_planar_speed(command, maximum):
        speed = math.hypot(command.linear.x, command.linear.y)
        if speed > maximum:
            command.linear.x *= maximum / speed
            command.linear.y *= maximum / speed
        return min(speed, maximum)

    def _set_altitude(self, height):
        """Publish a relative pose command for an uncapped absolute height."""
        if math.isnan(height) or math.isinf(height) or height < 0:
            raise ValueError('Target altitude must be finite and nonnegative')
        pose = Pose()
        pose.position.z = height - self.target_height
        self.pose_pub.publish(pose)
        self.target_height = height

    def _settled_since(self, target, since, now):
        if abs(self.height - target) > self.altitude_tolerance:
            return None
        return now if since is None else since

    def ready(self):
        """Wait for the boot-started flight nodes; routines do not launch nodes."""
        if '/state_estimator' in rosnode.get_node_names():
            raise RuntimeError('Stop the legacy /state_estimator first; only fusion should publish /pidrone/state')
        deadline = time.time() + 90.0 # 90 second timeout for all ROS nodes to get ready
        publishers = (self.mode_pub, self.twist_pub, self.pose_pub, self.landing_pub, self.takeoff_pub,
                      self.position_mode_pub, self.heartbeat_pub)
        reason = 'Waiting for flight nodes'
        reported_reason = None
        last_report = 0
        while time.time() < deadline:
            if rospy.is_shutdown():
                raise RuntimeError('ROS shut down while waiting for readiness')
            try:
                if self.mode != 'DISARMED':
                    raise RuntimeError('Waiting for DISARMED mode (received: {})'.format(self.mode))
                self._check_sensors()
                missing = [pub.name for pub in publishers if not pub.get_num_connections()]
                if missing:
                    raise RuntimeError('Waiting for subscribers: ' + ', '.join(missing))
                self._check_battery(require_fresh=True)
                if self.height > self.max_floor_height:
                    raise RuntimeError('Waiting for ground height <= {:.2f} m (received: {:.3f})'.format(
                        self.max_floor_height, self.height))
                if self.voltage < self.min_start_v:
                    raise ValueError('Battery voltage is too low to start ({:.1f} V)'.format(self.voltage))
                self.ground_height = self.height
                rospy.loginfo('Flight nodes ready; ground height %.3f m', self.ground_height)
                return
            except RuntimeError as error:
                reason = str(error)
            if reason != reported_reason or time.time() - last_report >= 5.0:
                rospy.loginfo('%s', reason)
                reported_reason = reason
                last_report = time.time()
            time.sleep(0.1)
        raise RuntimeError('Readiness timed out: ' + reason)

    def _set_mode(self, name, timeout=5.0):
        deadline = time.time() + timeout
        while time.time() < deadline:
            self.mode_pub.publish(Mode(name))
            if self.mode == name:
                return
            rospy.sleep(0.1)
        raise RuntimeError('Mode {} was not confirmed'.format(name))

    def room_position(self):
        """Return the latest fresh room X/Y position and frame."""
        msg = self._hold_pose()
        p = msg.pose.pose.position
        return p.x, p.y, msg.header.frame_id

    def lock_xy(self, room_target=None):
        """Hold the current local position or a fixed (x, y, frame) room target."""
        if self.mode not in ('ARMED', 'FLYING'):
            raise RuntimeError('Arm before locking X/Y')
        self._check_sensors()
        local = room_target is None
        if local:
            msg = self._hold_pose(local=True, max_age=self.SENSOR_LOSS_SECONDS)
            p = msg.pose.pose.position
            x, y, frame = p.x, p.y, msg.header.frame_id
        else:
            x, y, frame = room_target
            if not np.all(np.isfinite((x, y))):
                raise ValueError('Room hold coordinates must be finite')
            if frame != self._hold_pose().header.frame_id:
                raise RuntimeError('Hold target frame does not match fused position')
        self.xy_anchor = (x, y)
        self.xy_frame = frame
        self.xy_local = local
        # This routine supplies the position-to-velocity correction; do not add
        # the PID's separate local-position correction on top of it.
        self.position_mode_pub.publish(Bool(False))
        rospy.loginfo('%s X/Y hold enabled at %.3f, %.3f', 'Local' if local else 'Room', x, y)

    def unlock_xy(self):
        self.xy_anchor = None
        self.xy_frame = None
        self.twist_pub.publish(Twist())

    def _xy_hold_command(self):
        command = Twist()
        if self.xy_anchor is None:
            return command
        msg = self._hold_pose(required=False, local=self.xy_local)
        if msg is None:
            # Preserve the anchor; stop requesting motion until odometry resumes.
            return command
        if msg.header.frame_id != self.xy_frame:
            raise RuntimeError('Position frame changed during X/Y hold')
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        # Pose orientation expresses the controller's right/forward axes in
        # the pose frame. Use the same conversion as room navigation.
        yaw = tf.transformations.euler_from_quaternion((q.x, q.y, q.z, q.w))[2]
        command.linear.x, command.linear.y = target_velocity(
            self.xy_anchor, (p.x, p.y), yaw, self.xy_hold_gain, self.xy_speed_limit)
        rospy.logdebug_throttle(1,
            'XY hold: error=(%.3f, %.3f) m body_command=(%.3f, %.3f) m/s' % (
                self.xy_anchor[0] - p.x, self.xy_anchor[1] - p.y,
                command.linear.x, command.linear.y))
        return command

    def hover(self, seconds=1.0):
        """Publish the active XY hold command while hovering."""
        self.twist_pub.publish(self._xy_hold_command())
        deadline = time.time() + seconds
        while time.time() < deadline:
            self._check_flight('hover')
            self.twist_pub.publish(self._xy_hold_command())
            rospy.sleep(max(0.0, min(0.1, deadline - time.time())))

    def disarm(self):
        self._set_mode('DISARMED')
        self.unlock_xy()

    def _check_ground_start(self):
        """Arming checks: still where ready() measured the ground, battery OK."""
        if self.ground_height is None or self.mode != 'DISARMED':
            raise RuntimeError('Call ready() while the drone is disarmed before takeoff')
        self._check_sensors()
        self._check_battery(require_fresh=True)
        if abs(self.height - self.ground_height) > 0.02:
            raise RuntimeError('Drone is no longer at the measured ground height')
        if self.voltage < self.min_start_v:
            raise RuntimeError('Battery voltage is too low to start ({:.1f} V)'.format(
                self.voltage))

    def takeoff_seconds(self, height):
        """Time from arming until the takeoff ramp reaches height."""
        if self.ground_height is None:
            raise RuntimeError('Call ready() before planning a takeoff')
        return self.ARM_SECONDS + max(0.0, height - self.ground_height) / self.takeoff_rate

    def landing_seconds(self):
        """Descent from the current height at the landing rates, plus the stall window."""
        if self.ground_height is None:
            raise RuntimeError('Ground height was not measured before takeoff')
        above = max(0.0, self.height - self.ground_height)
        slow = self.landing_slow_height
        final = max(0.0, min(above, slow) - self.land_disarm_clearance)
        return (max(0.0, above - slow) / self.landing_rate
                + final / self.landing_final_rate + self.TOUCHDOWN_STALL_SECONDS)

    def _show_path(self, target_xy=None, heights=()):
        """Preview a vertical move, XY move, or lower/sweep/climb using current room XY.

        For an XY move, heights are the departure and arrival heights. The
        preview uses existing telemetry and never changes a flight target.
        """
        if self.routine_path is None or self.fused_pose is None:
            return
        pose = self.fused_pose
        p = pose.pose.pose.position
        points = [(p.x, p.y, self.height)]
        if target_xy is None:
            points.extend((p.x, p.y, height) for height in heights)
        else:
            height = self.target_height if not heights else heights[0]
            if heights:
                points.append((p.x, p.y, height))
            x, y = target_xy
            points.append((x, y, height))
            points.extend((x, y, height) for height in heights[1:])
        self.routine_path.set(pose.header.frame_id, points)

    def takeoff_at(self, height, start, end, check):
        """Timed takeoff for paired plans: arm at start, fly at start + ARM_SECONDS
        holding X/Y, ramp to height at takeoff_rate, and return once the ramp is done and the
        height has been within altitude_tolerance_m for the last altitude_settle_s; raise if
        that has not happened by end. check() is called every cycle. Like takeoff(),
        the height goes to the PID before arming, so its mode resets keep it as the ramp end."""
        self._check_ground_start()
        self._hold_pose(max_age=self.PLAN_POSE_SECONDS)              # EKF room estimate ready
        self._hold_pose(local=True, max_age=self.PLAN_POSE_SECONDS)  # EKF local estimate ready
        self._show_path(heights=(height,))
        fly_at = start + self.ARM_SECONDS
        ramped = start + self.takeoff_seconds(height)
        self.takeoff_pub.publish(Float32(data=height))
        self._set_mode('ARMED', timeout=fly_at - time.time())
        self.target_height = height
        self.twist_pub.publish(Twist())
        while time.time() < fly_at:
            check()
            self._check_sensors()
            self._check_battery()
            rospy.sleep(min(0.05, fly_at - time.time()))
        self.lock_xy()
        self._set_mode('FLYING')
        settled_since = None
        while True:
            check()
            self._check_flight('takeoff')
            self.twist_pub.publish(self._xy_hold_command())
            now = time.time()
            settled_since = self._settled_since(height, settled_since, now)
            settled = settled_since is not None and now - settled_since >= self.altitude_settle
            if (settled and now >= ramped) or now >= end:
                break
            rospy.sleep(min(0.1, end - now))
        if not settled:
            self._missed('Takeoff was not settled within {:.2f} m of {:.2f} m by the plan end; at {:.2f} m'.format(
                self.altitude_tolerance, height, self.height))
        else:
            rospy.loginfo('Timed takeoff settled at %.2f m', self.height)

    def move_to_at(self, x, y, speed, end, check):
        """Fly at (x, y) with move_gain x error capped at speed. Arrive after fresh
        observations stay within MOVE_ARRIVE_M on each body axis and below
        MOVE_SETTLE_SPEED for MOVE_SETTLE_SECONDS, then hold the room target.
        At the deadline, accept move_tolerance only after altitude_settle seconds
        at low speed; otherwise lock X/Y where it is and raise.
        While the room position is missing it
        stops and waits, and raises only once it has been missing SENSOR_LOSS_SECONDS.
        check() is called every cycle."""
        frame = self._hold_pose(max_age=self.PLAN_POSE_SECONDS).header.frame_id
        self._show_path(target_xy=(x, y))
        self.unlock_xy()
        arrived_since = settled_since = None
        arrived = settled = False
        try:
            while True:
                check()
                self._check_flight('movement')
                msg = self._hold_pose(required=False, allow_prediction=True)
                if msg is None:
                    # Position gap: stop and wait for it to return.
                    arrived_since = settled_since = None
                    arrived = settled = False
                    self._hold_pose(max_age=self.SENSOR_LOSS_SECONDS)
                    self.twist_pub.publish(Twist())
                    if time.time() >= end:
                        break
                    rospy.sleep(0.1)
                    continue
                if msg.header.frame_id != frame:
                    raise RuntimeError('Position frame changed during movement')
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                yaw = tf.transformations.euler_from_quaternion((q.x, q.y, q.z, q.w))[2]
                now = time.time()
                ex, ey = rotate((x - p.x, y - p.y), -yaw)
                local = self._hold_pose(required=False, local=True)
                slow, observed = False, None
                if local is not None and local.header.frame_id == frame:
                    observed = min(msg.header.stamp.to_sec(), local.header.stamp.to_sec())
                    q, v = local.pose.pose.orientation, local.twist.twist.linear
                    # Odometry twist is in the tilted body frame; settling uses room XY.
                    velocity = quaternion_matrix((q.x, q.y, q.z, q.w)).dot((v.x, v.y, v.z))
                    slow = (0 <= rospy.get_time() - observed <= self.estimate_timeout and
                            np.all(np.isfinite(velocity)) and
                            math.hypot(velocity[0], velocity[1]) <= self.MOVE_SETTLE_SPEED)
                near = slow and max(abs(ex), abs(ey)) <= self.MOVE_ARRIVE_M
                close = slow and math.hypot(x - p.x, y - p.y) <= self.move_tolerance
                arrived_since = (observed if arrived_since is None else arrived_since) if near else None
                settled_since = (observed if settled_since is None else settled_since) if close else None
                # Measurement time prevents repeated cached samples from completing a dwell.
                arrived = arrived_since is not None and observed - arrived_since >= self.MOVE_SETTLE_SECONDS
                settled = settled_since is not None and observed - settled_since >= self.altitude_settle
                if arrived or now >= end:
                    break
                command = Twist()
                command.linear.x, command.linear.y = target_velocity((x, y), (p.x, p.y), yaw, self.move_gain, speed)
                self._limit_planar_speed(command, speed)
                self.twist_pub.publish(command)
                rospy.sleep(min(0.1, end - now))
        except Exception:
            self.twist_pub.publish(Twist())
            raise
        self.twist_pub.publish(Twist())
        p = self.fused_pose.pose.pose.position
        if arrived or settled:
            self.lock_xy(room_target=(x, y, frame))
            rospy.loginfo('Move reached %.3f, %.3f (target %.3f, %.3f)', p.x, p.y, x, y)
        else:
            self.lock_xy()
            raise RuntimeError('Move did not settle within {:.2f} m of ({:.2f}, {:.2f}); at ({:.2f}, {:.2f})'.format(
                self.move_tolerance, x, y, p.x, p.y))

    def _ramp_altitude(self, h0, height, start, seconds, now):
        """Height target on a constant-rate ramp from h0 to height over seconds from start."""
        u = min(1.0, max(0.0, (now - start) / seconds)) if seconds > 0 else 1.0
        self._set_altitude(h0 + (height - h0) * u)

    def pick_up_at(self, target, low, high, times, end, check):
        """Timed paired pick-up on one shared clock, with no waiting between phases:
        lower to `low` holding X/Y, sweep in a straight line to the room point `target`,
        then climb to `high` holding X/Y, and hold until `end`. `times` is (lower start,
        lowered, sweep start, swept, climb start, climbed); the gaps between them are the
        pauses. The height ramps at a constant rate and the sweep follows a setpoint moving
        at a constant speed, so both drones stay side by side. A drone off its timed path at
        a phase boundary raises so the handshake reports failure before the next phase.
        check() is called every cycle."""
        lower_at, lowered, sweep_at, swept, climb_at, climbed = times
        h0 = self.target_height
        if self.xy_anchor is None:
            self.lock_xy()

        self._show_path(target_xy=target, heights=(low, high))

        def wait_until(deadline, height_target):
            while True:
                check()
                self._check_flight('pick-up')
                now = time.time()
                if now >= deadline:
                    return
                self._ramp_altitude(*height_target(now))
                self.twist_pub.publish(self._xy_hold_command())
                rospy.sleep(min(0.1, deadline - now))

        def check_height(phase, height):
            if abs(self.height - height) > self.altitude_tolerance:
                raise RuntimeError('Pick-up {}: at {:.2f} m, not within {:.2f} m of {:.2f} m'.format(
                    phase, self.height, self.altitude_tolerance, height))

        # Lower (and pause), holding X/Y.
        wait_until(sweep_at, lambda now: (h0, low, lower_at, lowered - lower_at, now))
        check_height('lower', low)
        # Sweep: a setpoint moves from here to target at constant speed; fly at it with
        # the setpoint's velocity plus move_gain x the remaining error.
        p0 = self._hold_pose(max_age=self.SENSOR_LOSS_SECONDS).pose.pose.position
        start_xy, target = np.array((p0.x, p0.y)), np.asarray(target, dtype=float)
        self._show_path(target_xy=target, heights=(low, high))
        span = max(swept - sweep_at, 1e-6)
        feed = (target - start_xy) / span
        self.unlock_xy()
        try:
            while True:
                check()
                self._check_flight('pick-up sweep')
                now = time.time()
                if now >= swept:
                    break
                msg = self._hold_pose(required=False, allow_prediction=True)
                if msg is None:
                    self._hold_pose(max_age=self.SENSOR_LOSS_SECONDS)  # raises once the gap is too long
                    self.twist_pub.publish(Twist())
                    rospy.sleep(0.1)
                    continue
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                yaw = tf.transformations.euler_from_quaternion((q.x, q.y, q.z, q.w))[2]
                u = min(1.0, max(0.0, (now - sweep_at) / span))
                setpoint = start_xy + (target - start_xy) * u
                world = (feed if u < 1.0 else 0.0) + self.move_gain * (setpoint - (p.x, p.y))
                command = Twist()
                command.linear.x, command.linear.y = rotate(world, -yaw)
                self._limit_planar_speed(command, self.PICKUP_MAX_SPEED)
                self.twist_pub.publish(command)
                rospy.sleep(min(0.1, swept - now))
        except Exception:
            self.twist_pub.publish(Twist())
            raise
        self.twist_pub.publish(Twist())
        self.lock_xy()
        p = self.fused_pose.pose.pose.position
        if math.hypot(target[0] - p.x, target[1] - p.y) > self.move_tolerance:
            raise RuntimeError('Pick-up sweep ended at ({:.2f}, {:.2f}), not within {:.2f} m of ({:.2f}, {:.2f})'.format(
                p.x, p.y, self.move_tolerance, target[0], target[1]))
        # Pause, then climb, then hold until the end, holding X/Y.
        self._show_path(heights=(high,))
        wait_until(end, lambda now: (low, high, climb_at, climbed - climb_at, now))
        check_height('climb', high)
        rospy.loginfo('Pick-up done at %.2f m', self.height)

    def move_to_altitude_at(self, height, start, arrive, end, check):
        """Timed height change for paired plans: from start, ease the height target from
        the current target to height, arriving at `arrive`, holding X/Y; be within altitude_tolerance_m
        for the last altitude_settle_s before end. check() is called every cycle."""
        if math.isnan(height) or math.isinf(height) or height <= 0:
            raise ValueError('Target altitude must be finite and positive')
        if self.xy_anchor is None:
            self.lock_xy()
        h0, span = self.target_height, arrive - start
        self._show_path(heights=(height,))
        settled_since = None
        while True:
            check()
            self._check_flight('altitude change')
            self.twist_pub.publish(self._xy_hold_command())
            now = time.time()
            self._set_altitude(h0 + (height - h0) * eased(now, start, span)[0])
            settled_since = self._settled_since(height, settled_since, now)
            if now >= end:
                break
            rospy.sleep(min(0.1, end - now))
        if settled_since is None or end - settled_since < self.altitude_settle:
            self._missed('Altitude was not settled within {:.2f} m of {:.2f} m by the plan end; at {:.2f} m'.format(
                self.altitude_tolerance, height, self.height))
        else:
            rospy.loginfo('Timed altitude change settled at %.2f m', self.height)

    def takeoff(self, hold_xy=False, continue_after=None, height=None, continue_above=None,
                before_arm=None, check=None):
        """Solo takeoff, refused while the other drone is connected; optionally
        continue after a timed climb, or once the measured height reaches
        continue_above, instead of settling. The climb toward height carries on
        either way. Run before_arm while still disarmed. Run check before mode
        changes and during the climb."""
        height = self.takeoff_height if height is None else height
        if math.isnan(height) or math.isinf(height) or height <= 0:
            raise ValueError('Takeoff height must be finite and positive')
        if continue_after is not None and (math.isnan(continue_after) or
                math.isinf(continue_after) or not 0 < continue_after < 10):
            raise ValueError('Continue delay must be between 0 and 10 seconds')
        if continue_above is not None and (continue_after is not None or math.isnan(continue_above)
                or math.isinf(continue_above) or not 0 < continue_above <= height):
            raise ValueError('Continue height must be positive, at most the takeoff height, '
                             'and not combined with a continue delay')
        if self.ground_height is None or self.mode != 'DISARMED':
            raise RuntimeError('Call ready() while the drone is disarmed before takeoff')
        if self.peer_at is not None and time.time() - self.peer_at <= self.PEER_ATTACHED_SECONDS:
            raise RuntimeError('Both drones are connected; solo routines fly one drone. '
                               'Use a paired_* routine or disconnect the other drone')
        if before_arm is not None:
            before_arm()
            if self.mode != 'DISARMED':
                raise RuntimeError('Flight mode changed during preflight')
        if check is not None:
            check()
        self._check_ground_start()
        if hold_xy:
            self._hold_pose(local=True)
        timeout = 10.0 if continue_after is not None else self.TAKEOFF_TIMEOUT_SECONDS
        self.takeoff_pub.publish(Float32(data=height))
        rospy.loginfo('Taking off to %.2f m', height)
        self._set_mode('ARMED')
        self.target_height = height
        rospy.sleep(self.ARM_SECONDS)
        if check is not None:
            check()
        self._check_sensors()
        self._check_battery()
        self.twist_pub.publish(self._xy_hold_command())
        if hold_xy:
            self.lock_xy()
        self._set_mode('FLYING')
        started = time.time()
        deadline = started + timeout
        settled_since = None
        while time.time() < deadline:
            if check is not None:
                check()
            self._check_flight('takeoff')
            if hold_xy:
                self.twist_pub.publish(self._xy_hold_command())
            if continue_after is not None:
                remaining = started + continue_after - time.time()
                if remaining <= 0:
                    rospy.loginfo('Takeoff climb timer finished after %.2f s at %.2f m',
                                  continue_after, self.height)
                    return
                rospy.sleep(min(0.1, remaining))
                continue
            if continue_above is not None:
                if self.height >= continue_above:
                    rospy.loginfo('Takeoff reached %.2f m (continue at %.2f m, target %.2f m)',
                                  self.height, continue_above, height)
                    return
                rospy.sleep(0.1)
                continue
            now = time.time()
            settled_since = self._settled_since(height, settled_since, now)
            if settled_since is not None and now - settled_since >= self.altitude_settle:
                rospy.loginfo('Takeoff altitude %.2f m held for %.1f seconds; continuing routine',
                              height, self.altitude_settle)
                return
            rospy.sleep(0.1)
        if continue_after is not None:
            raise RuntimeError('Timed takeoff exceeded 10 seconds')
        if continue_above is not None:
            raise RuntimeError('Takeoff did not reach {:.2f} m within {:.1f} seconds'.format(
                continue_above, timeout))
        raise RuntimeError('Takeoff altitude did not settle within {:.1f} seconds'.format(timeout))

    def move(self, x=0.0, y=0.0, z=0.0, speed_limit=0.15, timeout=15.0,
             room_target=None, check=None, strict=True):
        """Move relative to the drone: x right, y forward, z up (meters).

        Relative moves use local odometry and room waypoints use the fused pose.
        Use speed_limit=None for an uncapped proportional velocity request.
        With strict=False, a timeout, stall or movement limit returns False
        instead of raising; flight, sensor and battery checks still raise.
        Returns True when the target is reached.
        """
        if self.mode != 'FLYING':
            raise RuntimeError('Drone must be flying before moving')
        if not np.all(np.isfinite((x, y, z))):
            raise ValueError('Relative movement coordinates must be finite')
        limits = (timeout,) if speed_limit is None else (speed_limit, timeout)
        if any(math.isnan(v) or math.isinf(v) or v <= 0 for v in limits):
            raise ValueError('Movement speed and timeout must be finite and positive')
        if speed_limit is None:
            speed_limit = float('inf')
        if x == 0 and y == 0 and z == 0 and room_target is None:
            return True
        horizontal = math.hypot(x, y)
        local = room_target is None
        if not local:
            msg = self._hold_pose()
            if msg.header.frame_id != room_target[2]:
                raise RuntimeError('Waypoint frame does not match fused position')
            p = msg.pose.pose.position
            target_xy = np.asarray(room_target[:2])
            displacement = target_xy - (p.x, p.y)
            horizontal = math.hypot(*displacement)
        if horizontal and self.xy_anchor is not None:
            raise ValueError('Unlock X/Y before commanding horizontal movement')
        self._check_sensors()
        start_z = self.height
        target_z = start_z + z
        if horizontal:
            if local:
                msg = self._hold_pose(local=True)
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                yaw = tf.transformations.euler_from_quaternion((q.x, q.y, q.z, q.w))[2]
                displacement = rotate((x, y), yaw)
                target_xy = displacement + (p.x, p.y)
            frame = msg.header.frame_id
            start_xy = (p.x, p.y)
            self.position_mode_pub.publish(Bool(False))
        if z:
            self._set_altitude(target_z)
        started = time.time()
        deadline = started + timeout
        commanded_distance = 0.0
        last_command_at = started
        last_command_speed = 0.0
        best_vertical_progress = 0.0
        settled_since = None
        try:
            while time.time() < deadline:
                if check is not None:
                    check()
                self._check_flight('movement')
                now = time.time()
                commanded_distance += last_command_speed * (now - last_command_at)
                last_command_at = now
                if horizontal and commanded_distance > max(0.4, horizontal * 1.5):
                    raise MovementShortfall('Movement limit reached without reaching target')
                ex = ey = 0.0
                if horizontal:
                    msg = self._hold_pose(allow_prediction=True, local=local)
                    if msg.header.frame_id != frame:
                        raise RuntimeError('Position frame changed during movement')
                    p, q = msg.pose.pose.position, msg.pose.pose.orientation
                    yaw = tf.transformations.euler_from_quaternion((q.x, q.y, q.z, q.w))[2]
                    ex, ey = rotate(target_xy - (p.x, p.y), -yaw)
                ez = target_z - self.height
                horizontal_done = not horizontal or max(abs(ex), abs(ey)) <= self.move_tolerance
                if z:
                    progress_z = (self.height - start_z) * (1 if z > 0 else -1)
                    best_vertical_progress = max(best_vertical_progress, progress_z)
                    settled_since = self._settled_since(target_z, settled_since, now)
                vertical_done = (not z or (settled_since is not None and
                                 now - settled_since >= self.altitude_settle))
                if horizontal_done and vertical_done:
                    return True
                if now - started > 3.0:
                    if horizontal:
                        progress_xy = ((p.x - start_xy[0]) * displacement[0] +
                                       (p.y - start_xy[1]) * displacement[1])
                        progress_xy /= horizontal
                        if progress_xy < 0.03:
                            raise MovementShortfall('No horizontal movement detected: {:.3f} m forward progress'.format(
                                progress_xy))
                    if z and abs(ez) > 0.03 and best_vertical_progress < 0.02:
                        raise MovementShortfall('No vertical movement detected')
                command = self._xy_hold_command()
                if horizontal and not horizontal_done:
                    command.linear.x, command.linear.y = target_velocity(
                        target_xy, (p.x, p.y), yaw, self.move_gain, speed_limit)
                planar_speed = self._limit_planar_speed(command, speed_limit)
                self.twist_pub.publish(command)
                last_command_speed = planar_speed
                rospy.sleep(0.1)
            if z:
                raise MovementShortfall(
                    'Altitude did not settle: target={:.3f} m, measured={:.3f} m, '
                    'best vertical progress={:.3f} m'.format(
                        target_z, self.height, best_vertical_progress))
            raise MovementShortfall('Movement timed out')
        except MovementShortfall as error:
            if strict:
                rospy.logerr('Movement failed: %s', error)
                raise
            rospy.logwarn('Movement ended early: %s', error)
            return False
        except Exception as error:
            rospy.logerr('Movement failed: %s', error)
            raise
        finally:
            self.twist_pub.publish(self._xy_hold_command())

    def move_to_altitude(self, height, check=None, timeout=15.0, strict=True):
        """Move to an absolute downward-range height in meters."""
        if self.height is None:
            raise RuntimeError('Downward range has not been received')
        return self.move(z=height - self.height, timeout=timeout, check=check, strict=strict)

    def move_to(self, x, y, frame, speed_limit=0.06, timeout=30.0, check=None, strict=True):
        """Move to a fixed room XY waypoint, retaining the existing height target."""
        if not frame or any(math.isnan(v) or math.isinf(v) for v in (x, y)):
            raise ValueError('Waypoint requires a frame and finite coordinates')
        return self.move(speed_limit=speed_limit, timeout=timeout,
                         room_target=(x, y, frame), check=check, strict=strict)

    def turn_to(self, yaw_deg, tolerance_deg=5.0, timeout=20.0, check=None):
        """Turn in place to a room yaw in degrees (CCW; 0 faces +Y, 180 faces -Y).

        Call while stopped; an active lock_xy() anchor is held during the turn.
        """
        if self.mode != 'FLYING':
            raise RuntimeError('Drone must be flying before turning')
        values = (yaw_deg, tolerance_deg, timeout)
        if any(math.isnan(v) or math.isinf(v) for v in values) or tolerance_deg <= 0 or timeout <= 0:
            raise ValueError('Turn requires a finite yaw and positive tolerance and timeout')
        target = math.radians(yaw_deg)
        deadline = time.time() + timeout
        settled_since = None
        try:
            while time.time() < deadline:
                if check is not None:
                    check()
                self._check_flight('turn')
                q = self._hold_pose(local=True).pose.pose.orientation
                yaw = tf.transformations.euler_from_quaternion((q.x, q.y, q.z, q.w))[2]
                error = math.degrees(math.atan2(math.sin(target - yaw), math.cos(target - yaw)))
                now = time.time()
                if abs(error) > tolerance_deg:
                    settled_since = None
                elif settled_since is None:
                    settled_since = now
                elif now - settled_since >= self.YAW_SETTLE_SECONDS:
                    return
                command = self._xy_hold_command()
                # Positive RC yaw turns clockwise (dashboard "yaw right"), reducing room yaw.
                command.angular.z = -max(-self.YAW_COMMAND_LIMIT,
                                         min(self.YAW_COMMAND_LIMIT, self.YAW_GAIN * error))
                rospy.loginfo_throttle(1, 'Turn: yaw=%.1f target=%.1f deg' % (
                    math.degrees(yaw), yaw_deg))
                self.twist_pub.publish(command)
                rospy.sleep(0.1)
            raise RuntimeError('Turn timed out')
        except Exception as error:
            rospy.logerr('Turn failed: %s', error)
            raise
        finally:
            self.twist_pub.publish(self._xy_hold_command())

    def move_forward(self, meters, speed_limit=0.15, timeout=15.0):
        if meters <= 0:
            raise ValueError('meters must be positive')
        self.move(y=meters, speed_limit=speed_limit, timeout=timeout)

    def finish(self, hold_xy=False):
        """End a routine, keeping the heartbeat active if landing needs recovery."""
        if self.mode == 'FLYING':
            try:
                self.land(hold_xy=hold_xy)
            except Exception as error:
                rospy.logerr('Landing needs manual recovery: %s', error)
                # Keep the heartbeat active for manual landing.
                while self.mode != 'DISARMED':
                    rospy.sleep(0.5)
        else:
            self.disarm()

    def land(self, hold_xy=False, check=None, deadline=None):
        """Descend and disarm at touchdown, optionally holding X/Y.

        Touchdown: within land_disarm_clearance_m of the ground, or below
        TOUCHDOWN_HEIGHT_M with the lowest height not dropping TOUCHDOWN_PROGRESS_M
        for TOUCHDOWN_STALL_SECONDS (stalled just above the floor). check() is
        called every cycle; deadline (wall time) replaces the default timeout.
        """
        if not hold_xy:
            self.unlock_xy()
        if self.ground_height is None:
            raise RuntimeError('Ground height was not measured before takeoff')
        if self.mode == 'DISARMED':
            self.unlock_xy()
            return
        self._check_flight('landing', check_battery=False)
        if not 0 <= self.ground_height <= self.max_floor_height:
            raise RuntimeError('Invalid preflight floor height')
        self._show_path(heights=(self.ground_height,))
        if deadline is None:
            # Allow a slower-than-commanded descent before requiring manual recovery.
            deadline = time.time() + max(10.0, max(0.0, self.height - self.ground_height) / 0.05 + 5.0)
        disarm_height = self.ground_height + self.land_disarm_clearance
        stall_height = self.ground_height + self.TOUCHDOWN_HEIGHT_M
        self.landing_pub.publish(Float32(data=self.ground_height))
        self.target_height = self.ground_height
        rospy.loginfo('Landing toward preflight floor height %.3f m', self.ground_height)
        lowest, progress_at = self.height, time.time()
        while time.time() < deadline:
            if self.mode == 'DISARMED':
                self.unlock_xy()
                return
            if check is not None:
                check()
            self._check_flight('landing', check_battery=False)
            now = time.time()
            if self.height <= lowest - self.TOUCHDOWN_PROGRESS_M:
                lowest, progress_at = self.height, now
            if self.height <= disarm_height:
                rospy.loginfo('Landing height %.3f m reached disarm threshold %.3f m',
                              self.height, disarm_height)
                self.disarm()
                return
            if self.height <= stall_height and now - progress_at >= self.TOUCHDOWN_STALL_SECONDS:
                rospy.loginfo('Landing stalled at %.3f m (below %.3f m) for %.1f s; disarming',
                              self.height, stall_height, now - progress_at)
                self.disarm()
                return
            if hold_xy:
                try:
                    self.twist_pub.publish(self._xy_hold_command())
                except RuntimeError as error:
                    # Preserve the existing landing behavior when X/Y hold fails.
                    rospy.logwarn('Releasing X/Y hold during landing: %s', error)
                    self.unlock_xy()
                    hold_xy = False
            rospy.sleep(0.1)
        raise RuntimeError('Landing was not confirmed; drone is still armed')
