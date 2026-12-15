"""Hardware-free checks of the laptop peer relay parser."""
import asyncio
import copy
import json
import math
from pathlib import Path
import runpy
import unittest
from unittest import mock


class PeerRelayTest(unittest.TestCase):
    def setUp(self):
        path = Path(__file__).resolve().parents[1] / 'tools' / 'dashboard' / 'peer_relay.py'
        self.module = runpy.run_path(str(path))

    def snapshot(self):
        header = {'stamp': {'secs': 100, 'nsecs': 0}, 'frame_id': 'map'}
        covariance = [0.] * 36
        covariance[0] = covariance[7] = .0004
        messages = {
            'pose': {'header': header, 'pose': {'covariance': covariance, 'pose': {
                'position': dict(x=1, y=2, z=.5),
                'orientation': dict(x=0, y=0, z=math.sqrt(.5), w=math.sqrt(.5))}}},
            'odom': {'header': {'stamp': {'secs': 99, 'nsecs': 950000000}, 'frame_id': 'odom'},
                     'child_frame_id': 'pidrone_body', 'twist': {'twist': {'linear': dict(x=.1, y=0)}}},
            'anchors': {'header': header, 'anchor_ids': ['1', '2', '3', '4'],
                        'positions': [dict(x=x, y=y, z=2) for x, y in ((0, 0), (3, 0), (3, 6), (0, 6))]},
            'ready': {'data': True}, 'generation': {'data': 0}}
        return {key: (message, 10) for key, message in messages.items()}

    def test_peer_state_preserves_oldest_measurement_and_converts_velocity(self):
        snapshots = [self.snapshot(), self.snapshot()]
        table = {'tag_ids': [0], 'tag_x': [1.2], 'tag_y': [.8], 'tag_observed': [{'secs': 99, 'nsecs': 0}],
                 'payload_attached': True}
        snapshots[1]['tags'] = (table, 10)
        messages = self.module['peer_messages'](snapshots, 100.1, 10.1)
        # Each drone receives the other's tag table; a drone without one sends an empty table.
        self.assertEqual(messages[0]['tags'], table)
        self.assertEqual(messages[1]['tags'], self.module['EMPTY_TAGS'])
        snapshots[1]['tags'] = (table, 9.5)
        self.assertEqual(self.module['peer_messages'](snapshots, 100.1, 10.1)[0]['tags'],
                         self.module['EMPTY_TAGS'], 'a stopped routine stops sharing its table')
        for index, message in enumerate(messages):
            self.assertEqual(self.module['stamp'](message['header']), 99.95)
            self.assertEqual(message['header']['frame_id'], 'map')
            self.assertAlmostEqual(message['velocity']['x'], 0)
            self.assertAlmostEqual(message['velocity']['y'], .1)
            self.assertEqual(message['recipient_id'], 'drone%d' % (index+1))
            self.assertEqual(message['drone_id'], 'drone%d' % (2-index))
        # Receiving an old measurement again must not make it fresh.
        snapshots = [{k: (v[0], 11) for k, v in s.items()} for s in snapshots]
        with self.assertRaisesRegex(ValueError, 'timestamp'):
            self.module['peer_messages'](snapshots, 101, 11)

    def test_pair_requires_matching_maps_and_both_fresh_inputs(self):
        first, second = self.snapshot(), self.snapshot()
        first['generation'] = (first['generation'][0], 1)
        self.module['peer_messages']([first, second], 100.1, 10.1)
        missing = dict(first)
        del missing['generation']
        with self.assertRaisesRegex(ValueError, 'generation'):
            self.module['peer_messages']([missing, second], 100.1, 10.1)
        second['anchors'][0]['positions'][0]['x'] += .1
        with self.assertRaisesRegex(ValueError, 'anchor map'):
            self.module['peer_messages']([first, second], 100.1, 10.1)
        second = self.snapshot()
        del second['pose']
        with self.assertRaisesRegex(ValueError, 'missing/stale'):
            self.module['peer_messages']([first, second], 100.1, 10.1)
        with self.assertRaisesRegex(ValueError, 'missing/stale'):
            self.module['peer_messages']([first, self.snapshot()], 100.1, 10.51)

    def test_clock_offset_uses_each_drones_fastest_recent_status(self):
        offsets = self.module['clock_offsets']
        # drone2's clock is 30 ms ahead of drone1's; the laptop is 200 ms ahead of drone1.
        # Fastest deliveries are 10 and 15 ms, so the estimate is off by their 5 ms difference.
        drone1 = [(100 + i * .1, .010 + .05 * (i % 3) + .2) for i in range(50)]
        drone2 = [(100 + i * .1, .015 + .04 * (i % 4) + .2 - .030) for i in range(50)]
        first, second = offsets([drone1, drone2], 105)
        self.assertAlmostEqual(first, .025)
        self.assertAlmostEqual(second, -.025)
        self.assertIsNone(offsets([drone1, drone2[:5]], 105), 'too few statuses')
        self.assertIsNone(offsets([drone1, drone2], 120), 'statuses older than the window')

    def test_plans_and_pickup_reports_reach_the_peer_unchanged(self):
        plan = {'plan_id': 3, 'action': 'takeoff', 'params': [.5], 'start_time': {'secs': 110, 'nsecs': 0}}

        class Socket:
            def __init__(self, packets):
                self.packets, self.sent = packets, []

            def __aiter__(self):
                return self

            async def __anext__(self):
                if not self.packets:
                    raise StopAsyncIteration
                return self.packets.pop(0)

            async def send(self, packet):
                self.sent.append(json.loads(packet))

        leader = self.module['Client'](Socket([json.dumps(
            {'op': 'publish', 'topic': '/pidrone/coordination/plan', 'msg': plan})]))
        estimate = {'data': '{"valid":true,"p":0.8,"window_end":114.5}'}
        frame = {'data': '{"stamp":114.3,"drone_height":1.2,"tags":[]}'}
        follower = self.module['Client'](Socket([
            json.dumps({'op': 'publish', 'topic': '/pidrone/payload/estimate', 'msg': estimate}),
            json.dumps({'op': 'publish', 'topic': '/pidrone/apriltag/relative', 'msg': frame})]))
        leader.peer, follower.peer = follower, leader
        asyncio.run(leader.receive())
        self.assertEqual(follower.socket.sent, [
            {'op': 'publish', 'topic': '/pidrone/coordination/peer_plan', 'msg': plan}])
        asyncio.run(follower.receive())
        self.assertEqual(leader.socket.sent, [
            {'op': 'publish', 'topic': '/pidrone/payload/peer_estimate', 'msg': estimate},
            {'op': 'publish', 'topic': '/pidrone/apriltag/peer_relative', 'msg': frame}])

    def test_a_slow_or_backed_up_drone_misses_one_send_without_ending_the_connection(self):
        class Socket:
            def __init__(self, stall=False, backlog=0):
                self.stall, self.sent = stall, []
                self.transport = mock.Mock(get_write_buffer_size=lambda: backlog)

            async def send(self, packet):
                if self.stall:
                    await asyncio.sleep(10)  # a drone whose rosbridge is not reading
                self.sent.append(json.loads(packet))

        message = {'op': 'publish', 'topic': '/pidrone/coordination/peer', 'msg': {}}
        healthy, stalled = self.module['Client'](Socket()), self.module['Client'](Socket(stall=True))
        backed_up = self.module['Client'](Socket(backlog=self.module['MAX_BACKLOG_BYTES'] + 1))

        async def both():
            started = asyncio.get_running_loop().time()
            sent = await asyncio.gather(*(c.send_or_skip(message) for c in (healthy, stalled, backed_up)))
            return sent, asyncio.get_running_loop().time() - started
        sent, took = asyncio.run(both())
        self.assertEqual(sent, [True, False, False])
        self.assertLess(took, self.module['SEND_TIMEOUT_S'] + .1, 'a stalled drone does not hold up the pair')
        self.assertEqual(healthy.socket.sent, [message])
        self.assertEqual(backed_up.socket.sent, [], 'nothing is queued behind a backlog')
        self.assertEqual((healthy.skipped, stalled.skipped, backed_up.skipped), (0, 1, 1))
        healthy.snapshot()  # still usable: no error recorded, so the relay keeps both connections
        stalled.snapshot()

    def test_pose_and_odometry_come_from_the_unthrottled_10hz_copies(self):
        class Socket:
            def __init__(self):
                self.sent = []

            def __aiter__(self):
                return self

            async def __anext__(self):
                raise StopAsyncIteration

            async def send(self, packet):
                self.sent.append(json.loads(packet))

        async def start(leader):
            client = self.module['Client'](Socket())
            await client.start(leader)
            await client.receiver
            return client.socket.sent
        leader, follower = asyncio.run(start(True)), asyncio.run(start(False))
        for report in ('/pidrone/payload/estimate', '/pidrone/apriltag/relative'):
            self.assertIn(report, [p['topic'] for p in follower if p['op'] == 'subscribe'])
            self.assertNotIn(report, [p['topic'] for p in leader if p['op'] == 'subscribe'])
        subscriptions = dict((packet['id'], packet) for packet in leader
                             if packet['op'] == 'subscribe' and 'id' in packet)
        # Full-rate topics cost rosbridge about half a core; a throttle on a 10 Hz input drops copies.
        self.assertEqual((subscriptions['pose']['topic'], subscriptions['pose']['throttle_rate']),
                         ('/pidrone/localization/fused_10hz', 0))
        self.assertEqual((subscriptions['odom']['topic'], subscriptions['odom']['throttle_rate']),
                         ('/pidrone/localization/odometry_10hz', 0))
        self.assertEqual(subscriptions['ready']['throttle_rate'], 100, 'other topics keep their throttle')

    def test_partial_reports_preserve_peer_telemetry_but_do_not_extend_layout_expiry(self):
        client = self.module['Client'](None)
        client.latest = self.snapshot()
        expected = self.module['peer_messages']([client.snapshot(), self.snapshot()], 100.1, 10.1)
        for count, elapsed, secs, nsecs in ((3, .1, 100, 0), (3, .1, 99, 990000000),
                                           (3, .1, 100, 100000000), (2, .2, 100, 200000000),
                                           (0, .3, 100, 300000000)):
            partial = copy.deepcopy(self.snapshot()['anchors'][0])
            partial['anchor_ids'] = partial['anchor_ids'][:count]
            partial['positions'] = partial['positions'][:count]
            partial['header']['stamp'] = dict(secs=secs, nsecs=nsecs)
            with mock.patch.object(self.module['time'], 'time', return_value=100 + elapsed), \
                    mock.patch.object(self.module['time'], 'monotonic', return_value=10 + elapsed):
                client.update('anchors', partial)
            self.assertEqual(self.module['peer_messages'](
                [client.snapshot(), self.snapshot()], 100 + elapsed, 10 + elapsed), expected)

        # Other telemetry keeps arriving; neither clock may be refreshed by partial anchors.
        snapshot = copy.deepcopy(client.snapshot())
        for key, (message, _) in list(snapshot.items()):
            if key != 'anchors':
                message = copy.deepcopy(message)
                if 'header' in message:
                    message['header']['stamp'] = dict(secs=100, nsecs=300000000)
                snapshot[key] = (message, 10.3)
        with self.assertRaisesRegex(ValueError, 'missing/stale anchors'):
            self.module['read_state'](snapshot, 100.49, 10.51)
        with self.assertRaisesRegex(ValueError, 'timestamp'):
            self.module['read_state'](snapshot, 100.51, 10.49)

    def test_conflicting_partial_reports_require_a_new_complete_layout(self):
        partial = copy.deepcopy(self.snapshot()['anchors'][0])
        partial['anchor_ids'].pop()
        partial['positions'].pop()
        partial['header']['stamp']['nsecs'] = 100000000
        changes = [
            ('coordinates', lambda report: report['positions'][0].update(x=.1)),
            ('unknown ID', lambda report: report['anchor_ids'].__setitem__(0, '5')),
            ('duplicate ID', lambda report: report['anchor_ids'].__setitem__(0, '2')),
            ('missing position', lambda report: report['positions'].pop()),
            ('frame', lambda report: report['header'].update(frame_id='other')),
            ('future timestamp', lambda report: report['header']['stamp'].update(secs=101)),
        ]
        for name, change in changes:
            with self.subTest(name=name):
                client = self.module['Client'](None)
                client.latest = self.snapshot()
                report = copy.deepcopy(partial)
                change(report)
                with mock.patch.object(self.module['time'], 'time', return_value=100.2), \
                        mock.patch.object(self.module['time'], 'monotonic', return_value=10.2):
                    client.update('anchors', report)
                    with self.assertRaises(ValueError):
                        self.module['peer_messages']([client.snapshot(), self.snapshot()], 100.2, 10.2)
                    # A subsequent matching subset must not resurrect the invalidated layout.
                    client.update('anchors', partial)
                    with self.assertRaisesRegex(ValueError, 'four distinct'):
                        self.module['peer_messages']([client.snapshot(), self.snapshot()], 100.2, 10.2)
                    client.update('anchors', self.snapshot()['anchors'][0])
                self.module['peer_messages']([client.snapshot(), self.snapshot()], 100.2, 10.2)


if __name__ == '__main__':
    unittest.main()
