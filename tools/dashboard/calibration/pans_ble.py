"""Laptop Bluetooth transport for the DWM1001 PANS calibration API."""
import asyncio
import logging
import sys
import threading
from contextlib import AsyncExitStack, asynccontextmanager

from calibration.anchor_calibration import (SERVICE, MODE, PAN, DATA_MODE, LOCATION,
                                             INFO, POSITION, CLUSTER, MIN_RANGE_QUALITY, decode_info,
                                             decode_location, encode_position)


class PansBLE:
    def __init__(self, timeout=30, progress=None):
        self.timeout = timeout
        self.progress = progress or (lambda message: None)
        self.devices = {}
        self.scan_warnings = []
        # CoreBluetooth objects must stay on one event loop across requests.
        self.loop = asyncio.new_event_loop()
        self.thread = threading.Thread(target=self.loop.run_forever, daemon=True)
        self.thread.start()

    def call(self, action, guard, *args):
        async def guarded():
            guard()
            task = asyncio.create_task(getattr(self, '_' + action)(*args, guard))
            try:
                while not task.done():
                    await asyncio.wait([task], timeout=0.2)
                    guard()
                return await task
            finally:
                if not task.done():
                    task.cancel()
                try:
                    await task
                except (Exception, asyncio.CancelledError):
                    pass
        return asyncio.run_coroutine_threadsafe(guarded(), self.loop).result()

    async def cleanup(self, *operations):
        failed = sys.exc_info()[0] is not None
        first = None
        for operation in operations:
            try:
                await operation()
            except Exception as error:
                first = first or error
                logging.warning('Bluetooth cleanup: %s', error)
        if first is not None and not failed:
            raise first

    @asynccontextmanager
    async def connect(self, board, guard):
        from bleak import BleakClient, BleakError, BleakScanner

        guard()
        address = board['ble']
        label = board.get('id', address)
        timeout = 30
        for retrying in (False, True):
            guard()
            device = self.devices.get(address)
            if device is None:
                device = await BleakScanner.find_device_by_address(address, timeout=5)
                guard()
                if device is None:
                    raise ValueError('Anchor %s is not visible from the laptop; scan again' % label)
                self.devices[address] = device
            phase = 'connecting'
            try:
                client = BleakClient(device, timeout=timeout)
                try:
                    await asyncio.wait_for(client.connect(), timeout=timeout)
                    guard()
                    phase = 'reading board identity'
                    actual = await asyncio.wait_for(self.inspect(client), timeout=timeout)
                    guard()
                except BaseException:
                    await self.cleanup(client.disconnect)
                    raise
            except (BleakError, OSError, asyncio.TimeoutError) as error:
                detail = str(error) or 'operation timed out'
                if phase == 'connecting':
                    # A failed CoreBluetooth connect can leave a stale peripheral handle.
                    self.devices.pop(address, None)
                if retrying:
                    raise RuntimeError('Bluetooth anchor %s (%s): %s' % (label, phase, detail)) from error
                guard()
                logging.warning('Retrying Bluetooth anchor %s (%s): %s', label, phase, detail)
                self.progress('Retrying Bluetooth anchor %s…' % label)
                await asyncio.sleep(0.5)
            else:
                break
        # Once the caller starts ranging or saving, writes may already have reached the board.
        try:
            yield client, actual
        finally:
            await self.cleanup(client.disconnect)

    async def inspect(self, client):
        values = [bytes(await client.read_gatt_char(key)) for key in (INFO, MODE, PAN)]
        try:
            return decode_info(*values)
        except ValueError:
            logging.warning('Unexpected PANS response: info=%s mode=%s PAN=%s',
                            *(value[:64].hex() for value in values))
            raise

    async def _scan(self, guard):
        from bleak import BleakError, BleakScanner
        self.scan_warnings = []
        self.devices.clear()
        self.progress('Scanning…')
        scanner = BleakScanner()
        try:
            await scanner.start()
            for _ in range(25):
                guard()
                await asyncio.sleep(0.2)
            entries = scanner.discovered_devices_and_advertisement_data
        finally:
            await self.cleanup(scanner.stop)
        boards = []
        for device, advertisement in entries.values():
            guard()
            service_data = {key.lower(): value for key, value in advertisement.service_data.items()}
            if SERVICE not in service_data and SERVICE not in [key.lower() for key in advertisement.service_uuids]:
                continue
            presence = service_data.get(SERVICE)
            if presence and not presence[0] & 0x80:
                continue
            self.devices[device.address] = device
            board = {'ble': device.address}
            self.progress('Checking %s · %d found…' %
                          (device.address, len(boards)))
            try:
                async with self.connect(board, guard) as (_, actual):
                    board.update(actual)
            except (BleakError, RuntimeError, OSError, ValueError) as error:
                guard()
                self.scan_warnings.append('%s: %s' % (device.address, error))
                continue
            if board['anchor']:
                boards.append(board)
        return sorted(boards, key=lambda board: board['id'])

    def verify(self, actual, board):
        if any(actual[key] != board[key] for key in ('address', 'id', 'pan', 'initiator')):
            raise ValueError('Anchor identity, role or network changed; scan again')
        if not actual['anchor'] or not actual['active']:
            raise ValueError('Anchor %s must have active UWB enabled' % board['id'])

    async def _measure(self, boards, guard):
        initiators = [board for board in boards if board['initiator']]
        known_pans = {board['pan'] for board in boards if board['pan'] is not None}
        # An empty BLE PAN value is unknown, not zero. Live ranges must still
        # connect all six selected pairs before the coordinator offers a save.
        if len(initiators) != 1 or len(known_pans) > 1:
            raise ValueError('Select one initiator and three anchors on the same PAN')
        initiator = initiators[0]
        rows = {}
        # Verify each board in the same connection used to read its ranges.
        # Measurement does not write coordinates; save retains its full preflight.
        self.progress('Connecting to %s (1/4)…' % initiator['id'])
        async with self.connect(initiator, guard) as (client, actual):
            self.verify(actual, initiator)
            cluster = await client.read_gatt_char(CLUSTER)
            if len(cluster) != 5 or cluster[0] != 0:
                raise ValueError('Selected initiator is not the network initiator (cluster seat must be 0)')
            previous = await client.read_gatt_char(DATA_MODE)
            received = asyncio.Queue()
            try:
                await client.write_gatt_char(DATA_MODE, b'\x01', response=True)
                guard()
                # Enabling the initiator's distance notifications starts PANS ranging.
                await client.start_notify(LOCATION, lambda _, data: received.put_nowait(bytes(data)))
                self.progress('Measuring %s…' % initiator['id'])
                deadline = self.loop.time() + self.timeout
                while self.loop.time() < deadline:
                    guard()
                    try:
                        payload = await asyncio.wait_for(received.get(), max(0.001, min(0.2, deadline - self.loop.time())))
                    except asyncio.TimeoutError:
                        continue
                    if not payload:
                        continue
                    _, ranges = decode_location(payload)
                    if all(board['id'] in ranges and ranges[board['id']][1] >= MIN_RANGE_QUALITY
                           for board in boards if board != initiator):
                        rows[initiator['id']] = ranges
                        break
                if initiator['id'] not in rows:
                    raise ValueError('Could not measure all anchors. '
                                     'Check power and clear paths between anchors, then try again.')
            finally:
                await self.cleanup(lambda: client.stop_notify(LOCATION),
                                   lambda: client.write_gatt_char(DATA_MODE, previous, response=True))
        for board in boards:
            if board == initiator:
                continue
            self.progress('Reading %s (%d/4)…' %
                          (board['id'], len(rows) + 1))
            async with self.connect(board, guard) as (client, actual):
                self.verify(actual, board)
                _, rows[board['id']] = decode_location(await self.read_location(client, b'\x01', guard))
        return rows

    async def read_location(self, client, mode, guard):
        previous = await client.read_gatt_char(DATA_MODE)
        try:
            await client.write_gatt_char(DATA_MODE, mode, response=True)
            guard()
            return bytes(await client.read_gatt_char(LOCATION))
        finally:
            await self.cleanup(lambda: client.write_gatt_char(DATA_MODE, previous, response=True))

    async def _save(self, positions, on_write, guard):
        # Keep the four verified connections until readback finishes. No position
        # is written until every board passes preflight; all exits disconnect.
        async with AsyncExitStack() as connections:
            clients = []
            for index, board in enumerate(positions, 1):
                self.progress('Checking %s (%d/4)…' % (board['id'], index))
                client, actual = await connections.enter_async_context(self.connect(board, guard))
                self.verify(actual, board)
                clients.append(client)
            guard()
            # One durable checkpoint covers every write in this save.
            on_write()
            for index, (board, client) in enumerate(zip(positions, clients), 1):
                self.progress('Saving %s (%d/4)…' % (board['id'], index))
                guard()
                await client.write_gatt_char(POSITION, encode_position(board), response=True)
                guard()
                saved, _ = decode_location(await self.read_location(client, b'\x00', guard))
                if saved is None or not saved['quality'] or any(
                        abs(saved[axis] - board[axis]) > 0.02 for axis in ('x', 'y', 'z')):
                    raise ValueError('Saved coordinates failed verification on %s' % board['id'])

    def close(self):
        self.loop.call_soon_threadsafe(self.loop.stop)
        self.thread.join()
        self.loop.close()
