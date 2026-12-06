"""Hardware-free checks for the laptop dashboard server."""
import asyncio
import io
import json
import mimetypes
import subprocess
import sys
import threading
import unittest
from pathlib import Path
from email.message import Message
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from server import DashboardHandler, State, terminal
import drones
import peer_relay


class StaticFilesTest(unittest.TestCase):
    def test_server_import_does_not_require_drone_serial_modules(self):
        result = subprocess.run([sys.executable, '-c', '''
import importlib.abc
import sys
class NoDroneSerial(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname.split('.')[0] in ('serial', 'fcntl', 'termios'):
            raise ModuleNotFoundError('Unavailable on laptop: ' + fullname)
sys.meta_path.insert(0, NoDroneSerial())
import server
'''], cwd=str(Path(__file__).resolve().parents[1]),
            capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_browser_assets_override_incorrect_system_mime_types(self):
        handler = DashboardHandler.__new__(DashboardHandler)
        with mock.patch.dict(mimetypes.types_map, {'.js': 'text/plain', '.css': 'text/plain',
                                                   '.svg': 'application/octet-stream'}):
            for name, expected in [('js/main.js', 'text/javascript'),
                                   ('css/main.css', 'text/css'), ('nocamera.svg', 'image/svg+xml')]:
                self.assertEqual(handler.guess_type(name), expected)


class ResponseTest(unittest.TestCase):
    def test_branch_status_only_queries_explicit_targets(self):
        handler = DashboardHandler.__new__(DashboardHandler)
        handler.allowed = lambda: True
        handler.respond = mock.Mock()
        with mock.patch.object(drones, 'branch_command', return_value={'branches': ['main']}) as command:
            handler.path = '/api/branches?drone=drone2'
            handler.do_GET()
            command.assert_called_once_with('drone2', 'status', None, None)
            handler.respond.assert_called_once_with(200, {'drones': {'drone2': {'branches': ['main']}}})
            command.reset_mock()
            for query in ('', '?drone=drone3', '?drone=drone1&drone=drone1'):
                handler.path = '/api/branches' + query
                handler.do_GET()
                self.assertEqual(handler.respond.call_args.args[0], 400)
            command.assert_not_called()

    def test_branch_mutations_require_explicit_action_and_request_header(self):
        handler = DashboardHandler.__new__(DashboardHandler)
        handler.allowed = lambda: True
        handler.path = '/api/branches'
        handler.respond = mock.Mock()
        handler.send_error = mock.Mock()
        handler.headers = Message()
        handler.headers['Content-Type'] = 'application/json'
        with mock.patch.object(drones, 'branch_results', return_value={'drone2': {'dirty': False}}) as calls:
            handler.do_POST()
            handler.send_error.assert_called_once_with(403)
            handler.headers['X-Routine-Request'] = '1'
            for body in ({'branch': 'main'}, {'action': 'unknown', 'drones': ['drone2']},
                         {'action': 'clear'}, {'action': 'clear', 'drones': ['drone2']}):
                payload = json.dumps(body).encode()
                handler.rfile = io.BytesIO(payload)
                handler.headers['Content-Length'] = str(len(payload))
                handler.do_POST()
                if body.get('action') == 'clear' and 'drones' in body:
                    self.assertEqual(handler.respond.call_args.args[0], 200)
                    self.assertEqual(calls.call_args_list, [mock.call('prepare-clear', ['drone2'], None),
                                                           mock.call('clear', ['drone2'])])
                else:
                    self.assertEqual(handler.respond.call_args.args[0], 400)
                    calls.assert_not_called()
                del handler.headers['Content-Length']

    def test_closed_browser_connection_ends_response_without_retry(self):
        for stage in ('headers', 'body'):
            for error in (BrokenPipeError, ConnectionResetError, OSError):
                with self.subTest(stage=stage, error=error):
                    handler = DashboardHandler.__new__(DashboardHandler)
                    handler.send_response = mock.Mock()
                    handler.send_header = mock.Mock()
                    handler.end_headers = mock.Mock()
                    handler.wfile = mock.Mock()
                    handler.close_connection = False
                    write = handler.end_headers if stage == 'headers' else handler.wfile.write
                    write.side_effect = error('write failed')
                    if error is OSError:
                        with self.assertRaises(OSError):
                            handler.respond(200, {'running': False})
                    else:
                        handler.respond(200, {'running': False})
                        self.assertTrue(handler.close_connection)
                    write.assert_called_once()
                    if stage == 'headers':
                        handler.wfile.write.assert_not_called()

    def test_restart_stream_relays_progress_and_drains_ssh_after_browser_disconnect(self):
        progress = 'Waiting for valid UWB fixes: UWB ranges inconsistent with height or anchor geometry'
        for disconnect, exit_status in ((False, 0), (False, 1), (True, 0)):
            with self.subTest(disconnect=disconnect, exit_status=exit_status):
                handler = DashboardHandler.__new__(DashboardHandler)
                handler.allowed = lambda: True
                handler.path = '/api/nodes'
                handler.send_response = mock.Mock()
                handler.send_header = mock.Mock()
                handler.end_headers = mock.Mock()
                handler.headers = Message()
                handler.headers['Content-Type'] = 'application/json'
                handler.headers['X-Routine-Request'] = '1'
                handler.headers['Accept'] = 'application/x-ndjson'
                body = b'{"drone": "drone1", "action": "restart"}'
                handler.headers['Content-Length'] = str(len(body))
                handler.rfile = io.BytesIO(body)
                handler.wfile = io.BytesIO() if not disconnect else mock.Mock()
                if disconnect:
                    handler.wfile.write.side_effect = BrokenPipeError
                client, stdout = mock.Mock(), mock.Mock()
                result = 'Localization is not ready' if exit_status else 'Nodes restarted and localized'
                client.exec_command.return_value = (None, stdout, None)
                stdout.channel.makefile.return_value = io.BytesIO(
                    ('Shell banner\nRestarting: ' + progress + '\n' + result + '\n').encode())
                stdout.channel.recv_exit_status.return_value = exit_status
                with mock.patch.dict(drones._clients, {'drone1': client}, clear=True):
                    handler.do_POST()
                client.exec_command.assert_called_once()
                stdout.channel.recv_exit_status.assert_called_once()
                if disconnect:
                    handler.wfile.write.assert_called_once()
                else:
                    self.assertEqual([json.loads(line) for line in handler.wfile.getvalue().splitlines()],
                                     [{'progress': progress}, {'error' if exit_status else 'output': result}])


class TerminalBridgeTest(unittest.TestCase):
    def test_ssh_disconnect_is_reported_and_bridge_closes_without_stopping_nodes(self):
        for failure, active, state in (
                (None, True, State.OPEN),
                (None, False, State.OPEN),
                (drones.paramiko.SSHException('transport failed'), False, State.OPEN),
                (EOFError('connection closed'), False, State.OPEN),
                (None, False, State.CLOSED)):
            with self.subTest(failure=failure, active=active, state=state):
                websocket, client, channel = mock.MagicMock(), mock.Mock(), mock.Mock()
                websocket.request.path = '/terminal/drone1'
                websocket.recv.return_value = '{"cols":80,"rows":24}'
                websocket.state = state
                websocket.__iter__.return_value = iter(())
                channel.recv.side_effect = failure if failure else [b'output', b'']
                client.get_transport.return_value.is_active.return_value = active
                client.get_transport.return_value.get_exception.return_value = EOFError('connection closed')
                with mock.patch.object(drones, 'open_terminal', return_value=(client, channel)), \
                        mock.patch('server.threading.Thread') as thread, \
                        mock.patch('server.logging.warning') as warning:
                    thread.return_value.start.side_effect = lambda: thread.call_args.kwargs['target']()
                    terminal(websocket)
                messages = [call.args[0] for call in websocket.send.call_args_list]
                reports = [message for message in messages if isinstance(message, str)]
                if state is State.OPEN and not active:
                    self.assertEqual(len(reports), 1)
                    self.assertIn('drone1: SSH terminal disconnected:', reports[0])
                    warning.assert_called_once()
                else:
                    self.assertEqual(reports, [])
                    warning.assert_not_called()
                websocket.close.assert_called_once()
                client.close.assert_called_once()
                channel.send.assert_not_called()
                client.exec_command.assert_not_called()


class PeerRelayLifecycleTest(unittest.TestCase):
    def test_reports_which_drone_sensor_stamp_failed_the_age_check(self):
        for topic, stamp, reason in (
                ('pose', 99, '1.000 s old'), ('odom', 101, '1.000 s ahead of the laptop clock'),
                ('anchors', 0, 'invalid')):
            with self.subTest(topic=topic):
                snapshot = {key: ({'header': {'stamp': {'secs': 100, 'nsecs': 0}},
                                   'data': True}, 19.9) for key in peer_relay.TOPICS}
                snapshot[topic][0]['header']['stamp']['secs'] = stamp
                with self.assertRaisesRegex(peer_relay.SensorTimeError,
                                            f'drone2 {topic} timestamp.*{reason}.*received 0.100 s ago'):
                    peer_relay.read_state('drone2', snapshot, 100., 20., .5)

    def test_preflight_requires_both_modes_to_be_fresh_and_disarmed(self):
        def snapshot(mode, received=19.9):
            return {'mode': ({'mode': mode}, received)}

        self.assertTrue(peer_relay.both_disarmed([snapshot('DISARMED')] * 2, 20.))
        for peer in ({}, snapshot('DISARMED', 19.), snapshot('ARMED'), snapshot('FLYING')):
            with self.subTest(peer=peer):
                self.assertFalse(peer_relay.both_disarmed([snapshot('DISARMED'), peer], 20.))

    def test_waits_for_pair_skips_invalid_data_and_reconnects_after_loss(self):
        stop = threading.Event()
        sockets = [mock.MagicMock() for _ in range(5)]
        clients = [mock.Mock() for _ in sockets]
        for client in clients:
            client.snapshot.return_value = {}
            client.start = mock.AsyncMock()
            client.set_preview = mock.AsyncMock()
            client.send = mock.AsyncMock()
        # First attempt: drone2 is offline. Second: valid pair, then a lost
        # connection. Third: both reconnect with new telemetry subscriptions.
        clients[1].snapshot.side_effect = [{}, {}, RuntimeError('connection lost')]
        messages = [{'drone_id': 'drone2'}, {'drone_id': 'drone1'}]
        attempts = [sockets[0], OSError('drone2 offline')] + sockets[1:]
        with mock.patch('websockets.asyncio.client.connect', side_effect=attempts) as connect, \
                mock.patch.object(peer_relay, 'Client', side_effect=clients), \
                mock.patch.object(peer_relay, 'both_disarmed', return_value=True), \
                mock.patch.object(peer_relay, 'peer_messages',
                                  side_effect=[ValueError('stale pose'), messages, messages]) as states:
            async def wait(_):
                if states.call_count == 3:
                    stop.set()
            with mock.patch.object(peer_relay.asyncio, 'sleep', side_effect=wait):
                peer_relay.run(stop)
        self.assertEqual(connect.call_count, 6)
        for call in connect.call_args_list:
            self.assertIn('proxy', call.kwargs)
            self.assertIsNone(call.kwargs['proxy'])
            self.assertEqual(call.kwargs['happy_eyeballs_delay'], .25)
        clients[0].send.assert_not_called()
        for index, client in enumerate(clients[1:]):
            client.send.assert_called_once_with({
                'op': 'publish', 'topic': peer_relay.PREVIEW_TOPIC,
                'msg': messages[index % 2]})
        for socket in sockets:
            socket.__aexit__.assert_awaited_once()

    def test_stalled_send_does_not_block_other_recipient(self):
        stop = threading.Event()
        clients = [mock.Mock(), mock.Mock()]
        delivered = threading.Event()
        cancelled = threading.Event()
        async def blocked(_):
            try:
                await asyncio.Future()
            finally:
                cancelled.set()
        async def healthy(_):
            delivered.set()
        for client, send in zip(clients, (blocked, healthy)):
            client.start = mock.AsyncMock()
            client.set_preview = mock.AsyncMock()
            client.send = send
            client.snapshot.return_value = {}
        async def wait(_):
            stop.set()
        with mock.patch('websockets.asyncio.client.connect', side_effect=[mock.MagicMock(), mock.MagicMock()]), \
                mock.patch.object(peer_relay, 'Client', side_effect=clients), \
                mock.patch.object(peer_relay, 'both_disarmed', return_value=True), \
                mock.patch.object(peer_relay, 'peer_messages', return_value=[{}, {}]), \
                mock.patch.object(peer_relay.asyncio, 'sleep', side_effect=wait):
            peer_relay.run(stop)
        self.assertTrue(delivered.is_set())
        self.assertTrue(cancelled.is_set())

    def test_relays_only_fresh_stages_while_airborne(self):
        stop = threading.Event()
        clients = [mock.Mock(start=mock.AsyncMock(), set_preview=mock.AsyncMock(), send=mock.AsyncMock())
                   for _ in range(2)]
        progress = {'data': '{"run_id":"same-run","stamp":123,"completed":2,"aborted":false}'}
        clients[0].snapshot.side_effect = lambda: {'stage': (progress, peer_relay.time.monotonic())}
        clients[1].snapshot.side_effect = lambda: {
            'stage': ({'data': 'stale'}, peer_relay.time.monotonic() - peer_relay.STATE_TIMEOUT - 1)}

        async def wait(_):
            stop.set()

        with mock.patch('websockets.asyncio.client.connect', side_effect=[mock.MagicMock(), mock.MagicMock()]), \
                mock.patch.object(peer_relay, 'Client', side_effect=clients), \
                mock.patch.object(peer_relay, 'both_disarmed', return_value=False), \
                mock.patch.object(peer_relay, 'peer_messages') as previews, \
                mock.patch.object(peer_relay.asyncio, 'sleep', side_effect=wait):
            peer_relay.run(stop)
        previews.assert_not_called()
        clients[0].send.assert_not_awaited()
        clients[1].send.assert_awaited_once_with(
            {'op': 'publish', 'topic': peer_relay.PEER_STAGE_TOPIC, 'msg': progress})
