"""Visual lift evidence and the shared routine interface. No motor/disarm commands."""
import math
import threading

from flight.settings import _load_settings, _validate_positive, load_coordination_settings


class PickupTracker(object):
    """Find an ascending, constant-separation segment after cable slack is taken up."""
    def __init__(self, settings=None, drop=None):
        self.settings = _load_settings('payload.yaml') if settings is None else settings
        _validate_positive(self.settings)
        self.drop = load_coordination_settings()['payload_drop_m'] if drop is None else drop
        if not 0 < self.drop < float('inf'):
            raise ValueError('Payload drop must be finite and positive')
        self.samples = []
        self.last_stamp = None
        self.confirmed = False
        self.confirmed_separation = None

    def observe(self, stamp, drone_z, tag_z, now):
        s = self.settings
        values = (stamp, drone_z, tag_z, now)
        if (any(math.isnan(v) or math.isinf(v) for v in values) or stamp <= 0 or
                not 0 <= now - stamp <= s['observation_timeout_s'] or
                (self.last_stamp is not None and stamp <= self.last_stamp)):
            return False
        if self.last_stamp is not None and stamp - self.last_stamp > s['observation_timeout_s']:
            self.samples = []
            self.confirmed = False
            self.confirmed_separation = None
        self.last_stamp = stamp
        separation = drone_z - tag_z
        if abs(separation - self.drop) > s['drop_tolerance_m'] or separation <= 0:
            self.samples = []
            self.confirmed = False
            self.confirmed_separation = None
            return True
        self.samples.append((stamp, drone_z, tag_z, separation))
        self.samples = [p for p in self.samples if stamp - p[0] <= s['window_s']]
        # Retain only a consistent suffix: early slack and single outliers cannot
        # become evidence for a later rise. All frames must fit the separation band.
        while self.samples and max(p[3] for p in self.samples) - min(p[3] for p in self.samples) > s['max_separation_change_m']:
            self.samples.pop(0)
        first = self.samples[0]
        if (len(self.samples) >= max(6, s['min_samples']) and
                stamp - first[0] >= s['min_duration_s'] and
                min(p[1] for p in self.samples[-3:]) - max(p[1] for p in self.samples[:3]) >= s['min_drone_rise_m'] and
                min(p[2] for p in self.samples[-3:]) - max(p[2] for p in self.samples[:3]) >= s['min_payload_rise_m']):
            self.confirmed = True
        # Contradictory motion after confirmation invalidates it before departure.
        if self.confirmed and self.confirmed_separation is not None:
            if abs(separation - self.confirmed_separation) > s['max_separation_change_m']:
                self.confirmed = False
        if self.confirmed:
            if self.confirmed_separation is None:
                self.confirmed_separation = separation
        else:
            self.confirmed_separation = None
        return True


class PayloadMonitor(object):
    """Observe one lift and wait for the relay's agreement from both drones."""
    def __init__(self, drone):
        import rospy
        from pidrone_pkg.msg import PayloadObservation, PayloadStatus
        self.ros, self.message_type, self.drone = rospy, PayloadStatus, drone
        self.lock = threading.RLock()
        self.tracker = PickupTracker()
        self.phase = 'verifying'
        self.frame = None
        self.generation = None
        self.pair = None
        self.publisher = rospy.Publisher('/pidrone/payload/status', PayloadStatus, queue_size=1)
        self.observer = rospy.Subscriber('/pidrone/payload/observation', PayloadObservation,
                                         self.observe, queue_size=1)
        self.agreement = rospy.Subscriber('/pidrone/payload/pair', PayloadStatus,
                                          self.accept_pair, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(.1), self.publish)

    def observe(self, msg):
        with self.lock:
            started = self.drone.start_at
            if (self.phase not in ('verifying', 'ready') or started is None or
                    msg.header.stamp.to_sec() < started or not msg.header.frame_id):
                return
            if self.frame != msg.header.frame_id or self.generation != msg.generation:
                self.tracker = PickupTracker()
                self.frame, self.generation = msg.header.frame_id, msg.generation
                self.pair = None
            self.tracker.observe(msg.header.stamp.to_sec(), msg.drone_height,
                                 msg.position.z, self.ros.get_time())

    def accept_pair(self, msg):
        with self.lock:
            self.pair = msg

    def publish(self, event=None):
        with self.lock:
            msg = self.message_type()
            msg.header.stamp = self.ros.Time.now()
            msg.header.frame_id = self.frame or ''
            msg.run_started = self.ros.Time.from_sec(self.drone.start_at or 0.)
            msg.generation = self.generation or 0
            msg.phase = self.phase
            msg.confirmed = self.tracker.confirmed
            msg.observation_stamp = self.ros.Time.from_sec(self.tracker.last_stamp or 0.)
            try:
                self.publisher.publish(msg)
            except self.ros.ROSException as error:
                self.ros.logwarn_throttle(5, 'Payload status unavailable: %s' % error)
                return False
            return True

    def wait_for_pickup(self):
        """Unconfirmed pickup holds the existing target; it does not throw/disarm."""
        self.phase = 'ready'
        while not self.ros.is_shutdown():
            with self.lock:
                msg = self.pair
                now = self.ros.get_time()
                if (msg is not None and msg.phase == 'carrying' and msg.confirmed and
                        self.tracker.confirmed and
                        self.tracker.last_stamp is not None and
                        0 <= now - self.tracker.last_stamp <= self.tracker.settings['observation_timeout_s'] and
                        abs(msg.run_started.to_sec() - self.drone.start_at) < 1e-6 and
                        msg.generation == self.generation and msg.header.frame_id == self.frame and
                        0 <= now - msg.header.stamp.to_sec() <= .5):
                    self.phase = 'carrying'
                    if self.publish():
                        return True
                    self.phase = 'ready'
            self.ros.logwarn_throttle(5, 'Payload pickup unconfirmed by pair; holding position')
            self.drone.hover(.1)
        return False

    def lowering(self):
        with self.lock:
            self.phase = 'lowering'
            self.publish()

    def close(self):
        self.timer.shutdown()
        self.phase = 'idle'
        self.publish()
        self.observer.unregister()
        self.agreement.unregister()
