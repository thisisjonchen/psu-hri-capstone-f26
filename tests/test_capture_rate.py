"""The routine recorder's per-topic rate cap (tools/diagnostics/capture.py, max_hz)."""
import io
import json
import os
import sys
import unittest
from types import ModuleType, SimpleNamespace as NS
from unittest import mock

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tools', 'diagnostics'))
import capture  # noqa: E402


class Message(object):
    _md5sum, _full_text = 'abc', 'float64 x'

    def deserialize(self, buff):
        return self  # no header


class CaptureRateTest(unittest.TestCase):
    def record(self, max_hz, arrivals):
        """Feed (seconds, topic) arrivals to stream_ros; return the topics it wrote."""
        clock, callbacks, out = [0.], {}, io.StringIO()
        rospy = ModuleType('rospy')
        rospy.AnyMsg = object
        rospy.Time = NS(now=lambda: NS(to_nsec=lambda: int(clock[0] * 1e9)))
        rospy.get_param = lambda name, default: default
        rospy.WARN = 0
        rospy.init_node = lambda *a, **k: None
        rospy.Subscriber = lambda topic, kind, callback, **kw: (
            callbacks.__setitem__(topic, callback) or mock.Mock())
        pending = list(arrivals)

        def is_shutdown():
            # Deliver every arrival on the first loop check, then stop.
            while pending:
                clock[0], topic = pending.pop(0)
                callbacks[topic](NS(_connection_header={'type': 'pkg/M', 'md5sum': 'abc'}, _buff=b'x'), topic)
            return bool(callbacks) and not pending and clock[0] > 0 and done.append(1) is None and len(done) > 1
        done = []
        rospy.is_shutdown = is_shutdown
        roslib, roslib_message = ModuleType('roslib'), ModuleType('roslib.message')
        roslib_message.get_message_class = lambda name: Message
        modules = {'rospy': rospy, 'roslib': roslib, 'roslib.message': roslib_message}
        with mock.patch.dict(sys.modules, modules), mock.patch('time.monotonic', lambda: clock[0]), \
                mock.patch.object(sys, 'stdout', out):
            capture.stream_ros(1e6, images=False, max_hz=max_hz)
        records = [json.loads(line) for line in out.getvalue().splitlines()]
        return [r['topic'] for r in records if r['kind'] == 'message'], records[0]['metadata']['max_hz']

    def test_fast_topics_are_thinned_to_about_max_hz_and_slower_ones_are_all_kept(self):
        fast = [(i * .01, '/pidrone/imu_integrated') for i in range(1, 201)]          # 100 Hz for 2 s
        slow = [(i * .1 + (.02 if i % 2 else -.02), '/pidrone/range') for i in range(1, 20)]  # jittery 10 Hz
        arrivals = sorted(fast + slow)
        kept, max_hz = self.record(10, arrivals)
        self.assertEqual(max_hz, 10)
        self.assertEqual(kept.count('/pidrone/range'), 19, 'a topic already near max_hz keeps every message')
        self.assertTrue(20 <= kept.count('/pidrone/imu_integrated') <= 22,
                        '100 Hz thinned to about 10 Hz: %d in 2 s' % kept.count('/pidrone/imu_integrated'))

    def test_without_max_hz_every_message_is_kept(self):
        arrivals = [(i * .01, '/pidrone/imu_integrated') for i in range(1, 101)] + [(1.01, '/pidrone/range')]
        kept, max_hz = self.record(None, arrivals)
        self.assertIsNone(max_hz)
        self.assertEqual(len(kept), 101)


if __name__ == '__main__':
    unittest.main()
