"""--log file: records, snapshots, captured messages and failure safety, without ROS."""
import json
import logging
import os
import runpy
import sys
import tempfile
import unittest
from types import ModuleType
from unittest import mock

SCRIPT = os.path.join(os.path.dirname(__file__), '..', 'src', 'flight', 'run_log.py')


def message(**fields):
    """A ROS-message stand-in: generated messages list their fields in __slots__."""
    msg = type('Message', (), {'__slots__': tuple(fields)})()
    for name, value in fields.items():
        setattr(msg, name, value)
    return msg


class RunLogTest(unittest.TestCase):
    def setUp(self):
        self.timers, self.subscribers = [], {}
        rospy = ModuleType('rospy')
        rospy.Duration = lambda seconds: seconds
        rospy.Timer = lambda period, callback: self.timers.append(callback) or mock.Mock()
        rospy.Subscriber = lambda topic, kind, callback, queue_size: (
            self.subscribers.__setitem__(topic, callback) or mock.Mock())
        rospy.logwarn = mock.Mock()
        modules = {'rospy': rospy}
        for name, members in (('diagnostic_msgs.msg', ('DiagnosticArray',)),
                              ('geometry_msgs.msg', ('Twist', 'Vector3Stamped')), ('pidrone_pkg.msg', ('RC',))):
            module = ModuleType(name)
            for member in members:
                setattr(module, member, object)
            modules[name] = module
            modules[name.split('.')[0]] = ModuleType(name.split('.')[0])
        with mock.patch.dict(sys.modules, modules):
            self.module = runpy.run_path(SCRIPT)
        self.rospy = rospy
        self.path = os.path.join(tempfile.mkdtemp(), 'run.jsonl')
        self.log = self.module['RunLog'](self.path)
        self.addCleanup(lambda: logging.getLogger('rosout').removeHandler(self.log.handler))
        rosout = logging.getLogger('rosout')  # rospy sets INFO onboard
        self.addCleanup(rosout.setLevel, rosout.level)
        rosout.setLevel(logging.INFO)

    def records(self):
        with open(self.path) as stream:
            return [json.loads(line) for line in stream]

    def test_records_header_events_snapshots_messages_and_the_ending_error(self):
        self.log.start({'routine': 'paired_transport'})
        self.log.add_source(lambda: {'mode': 'FLYING', 'tags': {0: (1., 2., 99.)}})
        self.log.add_source(lambda: 1 / 0)  # a broken source does not stop the snapshot
        self.subscribers['/pidrone/fly_commands'](message(roll=1500., pitch=1500., yaw=1500., throttle=1612.))
        self.timers[0](None)
        logging.getLogger('rosout').info('Payload is 0.23 m off in X; centering')
        status = lambda level: message(status=[message(name='ekf', level=level, message='ok', values=[])])
        for level in (0, 0, 1):
            self.subscribers['/pidrone/ekf/status'](status(level))
        try:
            raise RuntimeError('Takeoff was not settled')
        except RuntimeError:
            self.log.close()
        records = self.records()
        self.assertEqual([r['kind'] for r in records],
                         ['header', 'state', 'log', 'ekf_status', 'ekf_status', 'end'])
        state = records[1]
        self.assertEqual((state['mode'], state['tags'], state['throttle']['throttle']),
                         ('FLYING', {'0': [1., 2., 99.]}, 1612.))
        self.assertIn('division', state['snapshot_error'])
        self.assertEqual(records[2]['message'], 'Payload is 0.23 m off in X; centering')
        self.assertIn('Takeoff was not settled', records[-1]['error'])
        self.assertNotIn(self.log.handler, logging.getLogger('rosout').handlers)

    def test_lines_reach_the_file_at_most_once_a_second_and_all_on_close(self):
        clock = [1000.]
        self.module['RunLog'].write.__globals__['time'] = mock.Mock(time=lambda: clock[0])
        self.log.flushed_at = clock[0]
        unflushed = lambda: len(self.records())
        self.log.write('state', n=1)
        clock[0] += .5
        self.log.write('state', n=2)
        self.assertEqual(unflushed(), 0, 'buffered within the first second')
        clock[0] += .6
        self.log.write('state', n=3)
        self.assertEqual(unflushed(), 3, 'flushed once a second has passed')
        clock[0] += .1
        self.log.write('state', n=4)
        self.assertEqual(unflushed(), 3)
        self.log.close()
        self.assertEqual([r.get('n') for r in self.records()], [1, 2, 3, 4, None], 'close writes the rest')

    def test_write_failure_warns_once_and_never_raises(self):
        self.log.stream.close()
        self.log.stream = mock.Mock(write=mock.Mock(side_effect=IOError('No space left on device')))
        self.log.write('state', mode='FLYING')
        self.log.write('state', mode='FLYING')
        self.rospy.logwarn.assert_called_once()
        self.log.close()


if __name__ == '__main__':
    unittest.main()
