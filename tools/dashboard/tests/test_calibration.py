"""Calibration geometry, BLE workflow and save recovery (no hardware)."""
import asyncio
import copy
import math
import os
import sys
from pathlib import Path
import struct
import threading
import unittest
from contextlib import asynccontextmanager
from types import SimpleNamespace as NS
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from calibration.anchor_calibration import (decode_info, decode_location, solve_layout, adjust_layout,
    DATA_MODE, LOCATION, CLUSTER, SERVICE)
from calibration.pans_ble import PansBLE
from calibration.calibration_service import AnchorCalibration, CalibrationJournal
from tempfile import TemporaryDirectory


POINTS = [(0, 0, 0), (4, 0, 0), (4, 3, 0), (0, 3, 0)]
BOARDS = [dict(id='%04X' % (i+1), ble='00:00:00:00:00:%02X' % i, z=p[2], pan=0,
               address='%016X' % (i+1), initiator=i == 0, anchor=True, active=True)
          for i, p in enumerate(POINTS)]
ROWS = {a['id']: {b['id']: (math.sqrt(sum((x-y)**2 for x,y in zip(POINTS[i], POINTS[j]))), 100)
                 for j, b in enumerate(BOARDS) if i != j} for i, a in enumerate(BOARDS)}


def payload(row):
    return struct.pack('<BB', 1, len(row)) + b''.join(
        struct.pack('<HIB', int(key, 16), int(round(distance*1000)), quality)
        for key, (distance, quality) in row.items())


class CalibrationTest(unittest.TestCase):
    def test_device_info_accepts_legacy_zero_padding_but_rejects_malformed_fields(self):
        info = struct.pack('<Q', 0xDECA71FB90744D12) + bytes(21)
        mode, pan = b'\xc0\x80', b'\x00\x00'
        expected = dict(id='4D12', address='DECA71FB90744D12', anchor=True,
                        active=True, initiator=True, pan=0)
        for data in (info, info + bytes(16)):
            self.assertEqual(decode_info(data, mode, pan), expected)
            self.assertEqual(decode_info(data, mode, b''), dict(expected, pan=None))
        self.assertEqual(decode_info(info, mode, b'\x34\x12')['pan'], 0x1234)
        for data, flags, network in ((info[:22], mode, pan), (info + bytes(15), mode, pan),
                                     (info + bytes(15) + b'\x01', mode, pan),
                                     (info, mode[:1], pan), (info, mode, pan[:1])):
            with self.assertRaisesRegex(ValueError, 'info=.*mode=.*PAN='):
                decode_info(data, flags, network)

    def test_shared_height_layout_rejects_bad_ranges_but_accepts_swapped_top_corners(self):
        rows = {key: decode_location(payload(row))[1] for key, row in ROWS.items()}
        layout = solve_layout(BOARDS, rows)
        np.testing.assert_allclose([[p[k] for k in ('x', 'y', 'z')] for p in layout['positions']], POINTS, atol=1e-6)
        for bad in (b'', payload(ROWS['0001'])[:-1], b'\x03', payload({'0001': (0, 100)})):
            with self.assertRaises(ValueError):
                decode_location(bad)
        missing = copy.deepcopy(ROWS)
        del missing['0002']['0003']; del missing['0003']['0002']
        with self.assertRaisesRegex(ValueError, 'Missing good range'):
            solve_layout(BOARDS, missing)
        inconsistent = copy.deepcopy(ROWS)
        inconsistent['0001']['0002'] = (5, 100)
        with self.assertRaisesRegex(ValueError,
                r'0001 to 0002 = 5\.000 m, 0002 to 0001 = 4\.000 m'):
            solve_layout(BOARDS, inconsistent)
        # Reciprocal agreement alone does not establish a consistent planar fit.
        # This fails the RMS limit while staying below the individual-error limit.
        inconsistent = copy.deepcopy(ROWS)
        inconsistent['0001']['0003'] = inconsistent['0003']['0001'] = (5.65, 100)
        with self.assertLogs(level='WARNING') as logs:
            with self.assertRaisesRegex(ValueError, 'Check the corner assignments'):
                solve_layout(BOARDS, inconsistent)
        self.assertRegex(logs.output[0],
                         r'RMS .*limit 0\.100 m; max .*limit 0\.200 m.*'
                         r'0001 to 0003 measured 5\.650 m, fitted')
        diagnostic = solve_layout(BOARDS, inconsistent, max_rms=0.15)
        self.assertGreater(diagnostic['rms'], 0.10)
        self.assertLess(diagnostic['max_error'], 0.20)
        order = (0, 1, 3, 2)
        layout = solve_layout([BOARDS[i] for i in order], ROWS)
        self.assertEqual([p['id'] for p in layout['positions']], [BOARDS[i]['id'] for i in order])
        np.testing.assert_allclose([[p[k] for k in ('x', 'y', 'z')] for p in layout['positions']],
                                   [POINTS[i] for i in order], atol=1e-6)
        self.assertLess(layout['rms'], 1e-6)


    def test_adjustment_preserves_identity_and_rejects_invalid_coordinates(self):
        positions = solve_layout(BOARDS, ROWS, plane_height=1.6)['positions']
        edits = [dict(id=p['id'], x=p['x'], y=p['y']) for p in positions]
        edits[2].update(x=4.2, ble='untrusted-address', z=10)
        adjusted = adjust_layout(positions, edits)
        self.assertEqual(adjusted[2], dict(positions[2], x=4.2))
        self.assertAlmostEqual(positions[2]['x'], 4)
        for edit in ({'id': 'unknown'}, {'x': float('nan')}, {'y': 1001}, {'x': ''},
                     {'x': 0, 'y': 0}):
            bad = copy.deepcopy(edits)
            bad[2].update(edit)
            with self.assertRaises(ValueError):
                adjust_layout(positions, bad)


class CoordinatorTest(unittest.TestCase):
    def setUp(self):
        self.directory = TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.state_path = os.path.join(self.directory.name, 'calibration.json')
        self.ble = mock.Mock()
        self.ble.scan_warnings = []
        def call(action, guard, *args):
            if action == 'scan': return self.ble.scan(guard)
            if action == 'measure': return self.ble.measure(args[0], guard)
            if action == 'save': return self.ble.save(args[0], guard, args[1])
        self.ble.call.side_effect = call
        self.ble.scan.return_value, self.ble.measure.return_value = BOARDS, ROWS
        self.patch = mock.patch.multiple('calibration.calibration_service',
                                         PansBLE=mock.Mock(return_value=self.ble))
        self.patch.start(); self.addCleanup(self.patch.stop)
        self.node = self.create()
        self.node.run({'action': 'scan'})
        self.measure = {'action': 'measure', 'anchors': [dict(ble=b['ble']) for b in BOARDS]}

    def create(self):
        node = AnchorCalibration(self.state_path)
        self.addCleanup(lambda: None if node.stopping.is_set() else node.close())
        return node

    def test_room_setup_saves_and_requires_verification_after_restart(self):
        self.node.run(self.measure)
        self.assertEqual(self.node.state['stage'], 'preview')
        self.ble.save.side_effect = lambda positions, check, on_write: (check(), on_write())
        height = 1.625
        self.node.run(dict(action='apply', token=self.node.state['token'], plane_height=height))
        self.assertEqual(self.node.state['stage'], 'complete')
        self.assertTrue(self.node.state['layout']['verified'])
        layout = self.node.status()['layout']
        self.assertEqual([p['z'] for p in self.ble.save.call_args.args[0]], [height] * 4)
        reordered = [BOARDS[i] for i in (2, 0, 3, 1)]
        self.node.request(dict(action='edit', anchors=[dict(ble=b['ble']) for b in reordered]))
        self.node.worker.join()
        self.assertEqual(self.node.state['stage'], 'preview')
        positions = self.node.preview['positions']
        self.assertEqual(positions, [dict(board, x=p['x'], y=p['y'], z=height)
                                     for board, p in zip(reordered, layout['positions'])])
        self.assertEqual(self.ble.measure.call_count, 1)
        self.assertEqual(self.ble.save.call_count, 1)
        edits = [dict(id=p['id'], x=p['x'], y=p['y']) for p in positions]
        edits[2]['x'] = 4.2
        self.node.run(dict(action='apply', token=self.node.state['token'], positions=edits))
        self.assertEqual(self.node.state['stage'], 'complete')
        self.assertEqual(self.ble.save.call_args.args[0][2]['x'], 4.2)
        layout = self.node.status()['layout']
        self.assertEqual(layout['positions'][2]['x'], 4.2)
        self.assertEqual([p['z'] for p in layout['positions']], [height] * 4)
        self.node.close()
        self.node = self.create()
        self.assertEqual(self.node.status()['layout'], dict(layout, verified=False))
        self.assertEqual(self.node.boards, BOARDS)
        self.node.run(self.measure)
        self.assertEqual([p['z'] for p in self.node.status()['preview']['positions']], [height] * 4)

    def test_first_layout_can_be_entered_manually_after_scan(self):
        selected = [BOARDS[i] for i in (2, 0, 3, 1)]
        edit = dict(action='edit', anchors=[dict(ble=b['ble']) for b in selected])
        self.node.run(edit)
        preview = self.node.status()['preview']['positions']
        self.assertEqual(preview, [dict(board, x=None, y=None) for board in selected])
        self.node.run(dict(action='apply', token=self.node.state['token']))
        self.ble.save.assert_not_called()

        self.node.run(edit)
        selected[0], selected[1] = selected[1], selected[0]
        edits = [dict(id=board['id'], x=x, y=y) for board, (x, y, _) in zip(selected, POINTS)]
        self.ble.save.side_effect = lambda positions, guard, on_write: on_write()
        self.node.run(dict(action='apply', token=self.node.state['token'], positions=edits,
                           anchors=[dict(ble=b['ble']) for b in selected], plane_height=1.8))
        layout = self.node.status()['layout']
        self.assertTrue(layout['verified'])
        self.assertEqual(layout['positions'], [dict(board, x=e['x'], y=e['y'], z=1.8)
                                               for board, e in zip(selected, edits)])
        self.ble.measure.assert_not_called()

    def test_invalid_plane_height_cannot_write(self):
        for height in (None, True, float('nan'), float('inf'), 1001):
            with self.subTest(height=height):
                self.node.run(self.measure)
                with self.assertLogs(level='WARNING'):
                    self.node.run(dict(action='apply', token=self.node.state['token'], plane_height=height))
                self.assertEqual(self.node.state['stage'], 'error')
                self.assertIn('plane height', self.node.state['message'])
        self.ble.save.assert_not_called()
        self.assertFalse(self.node.dirty)

    def test_cancel_retains_unverified_save_for_recovery(self):
        self.node.run(self.measure)
        def fail(positions, guard, on_write):
            on_write(); raise ValueError('BLE write outcome unknown')
        self.ble.save.side_effect = fail
        self.node.run(dict(action='apply', token=self.node.state['token']))
        self.node.run(dict(action='cancel'))
        self.assertTrue(self.node.dirty)
        self.assertIsNone(self.node.status()['layout'])
        self.assertIn('unverified', self.node.state['message'])
        with self.assertRaisesRegex(ValueError, 'Another laptop calibration service'):
            CalibrationJournal(self.state_path)
        self.node.close()
        self.node = self.create()
        self.assertTrue(self.node.dirty)
        self.assertIsNone(self.node.status()['layout'])
        self.assertEqual(len(self.node.boards), 4)
        self.node.run(self.measure)
        self.ble.save.side_effect = lambda positions, guard, on_write: on_write()
        self.node.run(dict(action='apply', token=self.node.state['token']))
        self.assertFalse(self.node.dirty)

    def test_replaced_preview_token_cannot_write(self):
        self.node.run(self.measure)
        token = self.node.status()['token']
        self.node.run(dict(self.measure, action='edit'))
        self.assertNotEqual(self.node.status()['token'], token)
        self.node.run(dict(action='apply', token=token))
        self.assertIn('Preview is missing or has changed', self.node.status()['message'])
        self.ble.save.assert_not_called()


class JournalTest(unittest.TestCase):
    def test_windows_lock_contention_leaves_saved_layout_untouched(self):
        windows = NS(LK_NBLCK=2, locking=mock.Mock())
        with TemporaryDirectory() as directory:
            path = Path(directory) / 'Room café' / 'calibration.json'
            # Replace only this module's os reference; pathlib still uses the host OS.
            with mock.patch('calibration.calibration_service.os', mock.Mock(wraps=os, name='os')) as platform, \
                    mock.patch.dict(sys.modules, {'msvcrt': windows}):
                platform.name = 'nt'
                journal = CalibrationJournal(path)
                try:
                    windows.locking.assert_called_once_with(journal.lock_file.fileno(), windows.LK_NBLCK, 1)
                    journal.save({'label': 'Room café'})
                    saved = path.read_bytes()
                    windows.locking.side_effect = OSError('already locked')
                    with self.assertRaisesRegex(ValueError, 'Another laptop calibration service'):
                        CalibrationJournal(path)
                    self.assertEqual(path.read_bytes(), saved)
                finally:
                    journal.close()
                self.assertTrue(journal.lock_file.closed)

    def test_invalid_state_releases_lock_for_recovery(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / 'calibration.json'
            path.write_text('[]', encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'Invalid calibration recovery file'):
                CalibrationJournal(path)
            path.write_text('{}', encoding='utf-8')
            journal = CalibrationJournal(path)
            try:
                journal.save({'label': 'Room café'})
            finally:
                journal.close()
            journal = CalibrationJournal(path)
            try:
                self.assertEqual(journal.values, {'label': 'Room café'})
            finally:
                journal.close()


class LaptopBLETest(unittest.IsolatedAsyncioTestCase):
    async def test_scan_accepts_service_data_only_and_skips_tags_and_failed_connections(self):
        from calibration.anchor_calibration import INFO, MODE, PAN
        ble = PansBLE.__new__(PansBLE)
        ble.progress = mock.Mock()
        ble.devices = {'stale': object()}
        entries = {key: (NS(address=key), NS(service_uuids=[], service_data={SERVICE: bytes([mode])}))
                   for key, mode in [('tag', 0x02), ('failed', 0x82), ('anchor-uuid', 0x8a)]}
        scanner = mock.AsyncMock()
        scanner.discovered_devices_and_advertisement_data = entries
        fresh_device = NS(address='failed')
        scan = mock.Mock(return_value=scanner)
        scan.find_device_by_address = mock.AsyncMock(return_value=fresh_device)
        client = mock.AsyncMock()
        info = {INFO: struct.pack('<Q', 1) + bytes(37), MODE: b'\xc0\x80', PAN: b''}
        client.read_gatt_char.side_effect = lambda key: info[key]
        def create(device, **kwargs):
            if device.address == 'failed':
                raise RuntimeError('connection rejected')
            return client
        fake = NS(BleakScanner=scan, BleakClient=mock.Mock(side_effect=create),
                  BleakError=RuntimeError)
        with mock.patch.dict(sys.modules, {'bleak': fake}), mock.patch('calibration.pans_ble.asyncio.sleep', new=mock.AsyncMock()):
            boards = await ble._scan(lambda: None)
        self.assertEqual([(b['ble'], b['id']) for b in boards], [('anchor-uuid', '0001')])
        self.assertIsNone(boards[0]['pan'])
        self.assertNotIn('tag', ble.devices)
        self.assertNotIn('stale', ble.devices)
        self.assertEqual([call.args[0].address for call in fake.BleakClient.call_args_list],
                         ['failed', 'failed', 'anchor-uuid'])
        scan.find_device_by_address.assert_awaited_once_with('failed', timeout=5)
        self.assertIs(fake.BleakClient.call_args_list[1].args[0], fresh_device)
        self.assertNotIn('failed', ble.devices)
        self.assertRegex(ble.scan_warnings[0], r'failed.*connecting.*connection rejected')
        client.disconnect.assert_awaited_once()

    async def test_reconnects_after_read_error_before_save_and_does_not_replay_write(self):
        class GATTError(Exception):
            pass

        ble = PansBLE.__new__(PansBLE)
        ble.progress = mock.Mock()
        boards = [dict(board, x=x, y=y) for board, (x, y, _) in zip(BOARDS, POINTS)]
        devices = [object() for _ in boards]
        ble.devices = {board['ble']: device for board, device in zip(boards, devices)}
        ble.inspect = mock.AsyncMock(side_effect=[GATTError('Unreachable'), *boards])
        failed, *clients = [mock.AsyncMock() for _ in range(5)]
        clients[0].write_gatt_char.side_effect = GATTError('GATT write outcome unknown')
        on_write = mock.Mock()
        def create(device, **kwargs):
            if device is devices[0] and failed.connect.await_count == 0:
                return failed
            if device is devices[0]:
                failed.disconnect.assert_awaited_once()
            return clients[devices.index(device)]
        fake = NS(BleakClient=mock.Mock(side_effect=create), BleakError=GATTError, BleakScanner=mock.Mock())
        with mock.patch.dict(sys.modules, {'bleak': fake}), \
                mock.patch('calibration.pans_ble.asyncio.sleep', new=mock.AsyncMock()):
            with self.assertLogs(level='WARNING') as logs:
                with self.assertRaisesRegex(GATTError, 'GATT write outcome unknown'):
                    await ble._save(boards, on_write, lambda: None)
        self.assertIn('Retrying Bluetooth anchor 0001 (reading board identity): Unreachable', logs.output[0])
        self.assertEqual(fake.BleakClient.call_count, 5)
        failed.write_gatt_char.assert_not_awaited()
        on_write.assert_called_once()
        clients[0].write_gatt_char.assert_awaited_once()
        for client in clients:
            client.disconnect.assert_awaited_once()

    async def test_pans_ranging_and_save_use_notifications_and_verify_readback_and_cleanup(self):
        from calibration.anchor_calibration import POSITION, encode_position
        ble = PansBLE.__new__(PansBLE)
        ble.progress = mock.Mock()
        ble.loop, ble.timeout = asyncio.get_running_loop(), 1
        clients, modes, saved = {}, {}, {}
        height = 1.625
        actual = {board['id']: dict(board) for board in BOARDS}
        for board in BOARDS:
            key = board['id']
            client = mock.AsyncMock()
            modes[key] = b'\x02'
            x, y, _ = POINTS[int(key, 16) - 1]
            saved[key] = dict(board, x=x, y=y, z=height)
            def read(uuid, key=key):
                if uuid == DATA_MODE: return modes[key]
                if uuid == CLUSTER: return bytes(5)
                return b'\x00' + encode_position(saved[key]) if modes[key] == b'\x00' else payload(ROWS[key])
            def write(uuid, data, response, key=key):
                self.assertTrue(response)
                if uuid == DATA_MODE: modes[key] = bytes(data)
            client.read_gatt_char.side_effect, client.write_gatt_char.side_effect = read, write
            client.start_notify.side_effect = lambda uuid, callback, key=key: callback(None, payload(ROWS[key]))
            clients[key] = client
        connections, active = [], set()
        @asynccontextmanager
        async def connect(board, guard):
            guard()
            connections.append(board['id'])
            active.add(board['id'])
            try:
                yield clients[board['id']], actual[board['id']]
            finally:
                active.remove(board['id'])
        ble.connect = connect
        low_quality = dict(ROWS['0001'], **{'0002': (1, 49)})
        def notify(uuid, callback):
            for row in ({}, {'0002': ROWS['0001']['0002']}, low_quality, ROWS['0001']):
                callback(None, payload(row))
        clients['0001'].start_notify.side_effect = notify
        boards = [dict(board, pan=pan) for board, pan in zip(BOARDS, [0, None, 0, None])]
        for board in boards:
            actual[board['id']]['pan'] = board['pan']
        rows = await ble._measure(boards, lambda: None)
        self.assertEqual(rows, ROWS)
        self.assertEqual(connections, [board['id'] for board in boards])
        with self.assertRaisesRegex(ValueError, 'same PAN'):
            await ble._measure([dict(board, pan=pan) for board, pan in zip(BOARDS, [0, None, 1, None])], lambda: None)
        clients['0001'].stop_notify.assert_awaited_with(LOCATION)
        for board in BOARDS:
            actual[board['id']]['pan'] = board['pan']
        positions = solve_layout(BOARDS, rows, plane_height=height)['positions']
        on_write = mock.Mock(side_effect=lambda: self.assertEqual(len(active), 4))
        connections.clear()
        await ble._save(positions, on_write, lambda: None)
        self.assertEqual(connections, [board['id'] for board in positions])
        self.assertFalse(active)
        on_write.assert_called_once()
        for board in positions:
            clients[board['id']].write_gatt_char.assert_any_await(POSITION, encode_position(board), response=True)
        saved['0001']['z'] = 0
        with self.assertRaisesRegex(ValueError, 'failed verification'):
            await ble._save(positions, on_write, lambda: None)
        self.assertFalse(active)
        clients['0001'].start_notify.side_effect = lambda uuid, callback: callback(None, payload(low_quality))
        ble.timeout = 0.01
        with self.assertRaisesRegex(ValueError, 'Could not measure all anchors'):
            await ble._measure(BOARDS, lambda: None)
        self.assertFalse(active)
        self.assertEqual(set(modes.values()), {b'\x02'})
        clients['0001'].start_notify.side_effect = ValueError('cancelled')
        with self.assertRaisesRegex(ValueError, 'cancelled'):
            await ble._measure(BOARDS, lambda: None)
        self.assertEqual(set(modes.values()), {b'\x02'})

        # All anchors must pass preflight before the first coordinate write.
        actual['0002']['pan'] = 1
        on_write.reset_mock()
        with self.assertRaisesRegex(ValueError, 'identity, role or network changed'):
            await ble._save(positions, on_write, lambda: None)
        on_write.assert_not_called()
        self.assertFalse(active)


class LaptopCancellationTest(unittest.TestCase):
    def test_cancellation_stops_inflight_ble_and_waits_for_cleanup(self):
        ble = PansBLE()
        self.addCleanup(ble.close)
        started = threading.Event()
        client = mock.AsyncMock()
        async def read(key):
            if key == DATA_MODE:
                return b'\x02'
            started.set()
            await asyncio.Event().wait()
        client.read_gatt_char.side_effect = read
        ble.devices[BOARDS[0]['ble']] = object()
        async def stalled(guard):
            async with ble.connect(BOARDS[0], guard) as (connected, _):
                await ble.read_location(connected, b'\x01', guard)
        ble._measure = stalled
        def guard():
            if started.is_set(): raise ValueError('Calibration cancelled')
        ble.inspect = mock.AsyncMock(return_value=BOARDS[0])
        fake = NS(BleakClient=mock.Mock(return_value=client), BleakScanner=mock.Mock(), BleakError=RuntimeError)
        with mock.patch.dict(sys.modules, {'bleak': fake}):
            with self.assertRaisesRegex(ValueError, 'Calibration cancelled'):
                ble.call('measure', guard)
        client.write_gatt_char.assert_has_awaits([
            mock.call(DATA_MODE, b'\x01', response=True), mock.call(DATA_MODE, b'\x02', response=True)])
        client.disconnect.assert_awaited_once()
