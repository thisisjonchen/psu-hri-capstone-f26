"""Exchange completed stages with the other drone in the same dashboard run."""

import json

import rospy
from std_msgs.msg import String

from localization import monotonic, stamp_fresh


STAGE_WAIT_S = 8.0


class RoutineSync(object):
    def __init__(self, run_id, stages, timing):
        self.run_id, self.stages = run_id, tuple(stages)
        self.timeout, self.loss_timeout = timing['state_timeout_s'], timing['stage_loss_timeout_s']
        self.progress = (-1, False)
        self.peer = None
        self.publisher = rospy.Publisher('/pidrone/routine/stage', String, queue_size=1)
        self.subscriber = rospy.Subscriber('/pidrone/routine/peer_stage', String, self.receive, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(.1), self.publish)

    def publish(self, _event=None):
        completed, aborted = self.progress
        try:
            self.publisher.publish(String(data=json.dumps({
                'run_id': self.run_id, 'stamp': rospy.get_time(), 'completed': completed, 'aborted': aborted
            })))
        except rospy.ROSException as error:
            rospy.logwarn_throttle(5, 'Could not send paired routine progress: %s', error)

    def receive(self, message):
        try:
            data = json.loads(message.data)
            stamp, completed, aborted = float(data['stamp']), data['completed'], data['aborted']
            previous = self.peer
            if (data['run_id'] == self.run_id and type(completed) is int and -1 <= completed < len(self.stages)
                    and type(aborted) is bool and stamp_fresh(stamp, rospy.get_time(), self.loss_timeout)
                    and (previous is None or (stamp > previous[0] and completed >= previous[1]
                                              and (aborted or not previous[2])))):
                self.peer = stamp, completed, aborted
        except (TypeError, ValueError, KeyError, OverflowError):
            return

    def check(self, require_peer=True):
        """Return fresh progress, allowing brief gaps while inside an active stage."""
        if rospy.is_shutdown():
            raise RuntimeError('ROS shut down during paired flight')
        peer = self.peer
        if peer is not None and peer[2]:
            raise RuntimeError('Peer aborted the paired routine')
        now = rospy.get_time()
        if peer is not None and stamp_fresh(peer[0], now, self.timeout):
            return peer[1]
        if require_peer and (peer is None or not stamp_fresh(peer[0], now, self.loss_timeout)):
            detail = ('no accepted heartbeat' if peer is None else
                      'last heartbeat {:.2f} s old'.format(now - peer[0]))
            raise RuntimeError('Lost paired routine progress ({}, limit {:.2f} s)'.format(detail, self.loss_timeout))
        return -1

    def wait_for_heartbeat(self):
        """Bound the wait for fresh confirmation before changing the flight mode."""
        deadline = monotonic() + self.loss_timeout
        while self.check() < 0:
            if monotonic() >= deadline:
                raise RuntimeError('No fresh peer heartbeat to start flight')
            rospy.sleep(.05)

    def arrive(self, stage, hover=None):
        index = self.stages.index(stage)
        self.progress = index, False
        self.publish()
        deadline = monotonic() + STAGE_WAIT_S
        hold = rospy.sleep if hover is None else hover
        while self.check(require_peer=hover is not None) < index:
            remaining = deadline - monotonic()
            if remaining <= 0:
                raise RuntimeError('Peer did not finish paired stage: ' + stage)
            hold(min(.1, remaining))
        rospy.loginfo('Both drones finished paired stage: %s', stage)

    def abort(self):
        self.progress = self.progress[0], True
        self.publish()

    def close(self):
        self.timer.shutdown()
        self.subscriber.unregister()
