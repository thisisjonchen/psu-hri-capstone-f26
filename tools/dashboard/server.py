#!/usr/bin/env python3
"""Serve the dashboard and laptop Bluetooth calibration on localhost."""
import argparse
import json
import logging
import os
import signal
import socket
from contextlib import ExitStack
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import sys
import threading
import time
from urllib.parse import parse_qs, urlsplit

import paramiko
from websockets.exceptions import ConnectionClosed
from websockets.protocol import State
from websockets.sync.server import serve

ROOT = Path(__file__).resolve().parent
RESTART_STREAM = 'application/x-ndjson'
sys.path.insert(0, str(ROOT))
from calibration.calibration_service import AnchorCalibration
import drones
import peer_relay

RUN_RECORDINGS = ROOT.parents[1] / 'recordings' / 'runs'
MAX_RUN_RECORDING_S = 1800
RUN_RECORDING_HZ = 10  # routine recordings keep about this many messages per topic (flight is unaffected)
HOVER_RECORDING_HZ = 30  # classifier training needs at least 20 Hz of trim and throttle


def record_run(drone, script, args):
    """Record telemetry for each flight routine until it exits, in recordings/runs/.
    With --log, also save the relay's status changes and the drone's routine log there."""
    if '--fly' not in args.split():
        return
    sys.path.insert(0, str(ROOT.parent / 'diagnostics'))
    from capture import record_ekf
    started = time.time()
    name = '%s_%s_%s' % (time.strftime('%Y%m%d_%H%M%S', time.localtime(started)), Path(script).stem, drone)
    folder = RUN_RECORDINGS / name
    log = '--log' in args.split()
    max_hz = HOVER_RECORDING_HZ if script == 'paired_hover.py' else RUN_RECORDING_HZ

    def worker():
        # record_ekf creates the folder, so relay lines are kept until it finishes.
        relay = ['%.3f At start: %s' % (started, peer_relay.last_status)]
        listener = lambda when, status: relay.append('%.3f %s' % (when, status))
        if log:
            peer_relay.status_listeners.append(listener)
        try:
            record_ekf(drone, MAX_RUN_RECORDING_S, folder, images=False, until_routine=True,
                       max_hz=max_hz)
        except (OSError, RuntimeError, ValueError) as error:
            logging.warning('Run recording %s failed: %s', name, error)
        finally:
            if log:
                peer_relay.status_listeners.remove(listener)
        if log:
            try:
                folder.mkdir(parents=True, exist_ok=True)
                (folder / 'relay.log').write_text('\n'.join(relay) + '\n', encoding='utf-8')
                text = drones.fetch_routine_log(drone, script, started)
                if text is None:
                    logging.warning('%s wrote no routine log for %s', drone, name)
                else:
                    (folder / 'routine_log.jsonl').write_text(text, encoding='utf-8')
                    logging.info('Saved routine log to %s', folder / 'routine_log.jsonl')
            except (OSError, RuntimeError, ValueError) as error:
                logging.warning('Routine log download for %s failed: %s', name, error)
    logging.info('Recording %s to %s', drone, RUN_RECORDINGS / name)
    threading.Thread(target=worker, daemon=True).start()


def release_dashboard_ports(port):
    """Replace this dashboard's server without stopping unrelated applications."""
    import psutil

    ports = {port, port + 1}
    for process in psutil.process_iter(['cmdline']):
        if process.pid == os.getpid():
            continue
        command = process.info['cmdline'] or []
        script = next((Path(arg) for arg in command[1:] if Path(arg).name == 'server.py'), None)
        if script is None:
            continue
        try:
            if not script.is_absolute():
                script = Path(process.cwd()) / script
            if script.resolve() != ROOT / 'server.py':
                continue
            listeners = {conn.laddr.port for conn in process.net_connections(kind='tcp')
                         if conn.status == psutil.CONN_LISTEN}
            if not ports.intersection(listeners):
                continue
            print('Stopping existing dashboard (PID %d)...' % process.pid, flush=True)
            process.terminate()
            try:
                process.wait(timeout=12)
            except psutil.TimeoutExpired:
                process.kill()
                process.wait(timeout=3)
        except psutil.NoSuchProcess:
            pass
        except psutil.AccessDenied:
            continue

    # Check both listeners before starting calibration or the peer relay.
    with ExitStack() as stack:
        for number in sorted(ports):
            probe = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_STREAM))
            if os.name == 'nt':
                probe.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
            else:
                probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                probe.bind(('127.0.0.1', number))
            except OSError as error:
                raise RuntimeError('Port %d is unavailable; close its application or choose another --port: %s'
                                   % (number, error)) from error


class DashboardHandler(SimpleHTTPRequestHandler):
    # Windows registry MIME mappings can otherwise serve JavaScript as text/plain.
    extensions_map = dict(SimpleHTTPRequestHandler.extensions_map, **{
        '.js': 'text/javascript', '.css': 'text/css', '.svg': 'image/svg+xml',
    })

    def end_headers(self):
        self.send_header('Cache-Control', 'no-store')
        super().end_headers()

    def allowed(self):
        host = self.headers.get('Host', '')
        allowed = {'localhost:%d' % self.server.server_port, '127.0.0.1:%d' % self.server.server_port}
        origin = self.headers.get('Origin')
        if host not in allowed or (origin is not None and origin != 'http://' + host):
            self.send_error(403)
            return False
        return True

    def respond(self, code, value):
        data = json.dumps(value, allow_nan=False).encode('utf-8')
        try:
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError):
            # The browser closed the request before the response finished.
            self.close_connection = True

    def stream_restart(self, drone, action):
        self.close_connection = True
        try:
            self.send_response(200)
            self.send_header('Content-Type', RESTART_STREAM)
            self.send_header('Connection', 'close')
            self.end_headers()
        except OSError:
            return

        browser_connected = True

        def send(value):
            nonlocal browser_connected
            if browser_connected:
                try:
                    self.wfile.write(json.dumps(value).encode('utf-8') + b'\n')
                    self.wfile.flush()
                except OSError:
                    # Keep reading the SSH command to completion after a browser disconnect.
                    browser_connected = False

        try:
            output = drones.node_action(drone, action, on_progress=lambda message: send({'progress': message}))
        except (ValueError, RuntimeError) as error:
            send({'error': str(error)})
        else:
            send({'output': output})

    def do_GET(self):
        if not self.allowed():
            return
        url = urlsplit(self.path)
        if url.path == '/api/calibration':
            self.respond(200, self.server.calibration.status())
        elif url.path == '/api/branches':
            try:
                targets = parse_qs(url.query).get('drone', [])
                self.respond(200, {'drones': drones.branch_results('status', targets)})
            except ValueError as error:
                self.respond(400, {'error': str(error)})
        elif url.path == '/api/routine':
            query = parse_qs(url.query)
            drone = query.get('drone', [''])[0]
            try:
                drones.host(drone)
                result = ({'running': drones.routine_running(drone)} if query.get('running') == ['1']
                          else drones.status(drone))
                self.respond(200, result)
            except (ValueError, RuntimeError) as error:
                self.respond(503, {'error': str(error)})
        else:
            super().do_GET()

    def do_POST(self):
        if not self.allowed():
            return
        headers = {'/api/calibration': 'X-Calibration-Request', '/api/execute': 'X-Routine-Request',
                   '/api/nodes': 'X-Routine-Request', '/api/branches': 'X-Routine-Request',
                   '/api/land': 'X-Routine-Request'}
        if self.path not in headers:
            self.send_error(404)
            return
        if (self.headers.get_content_type() != 'application/json' or
                self.headers.get(headers[self.path]) != '1'):
            self.send_error(403)
            return
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if not 0 < length <= 4096:
                raise ValueError('Request must be between 1 and 4096 bytes')
            request = json.loads(self.rfile.read(length))
            if self.path == '/api/branches':
                self.respond(200, drones.branch_action(request['action'], request['drones'], request.get('branch')))
                return
            if self.path == '/api/execute':
                drones.execute(request['drone'], request['script'], request['args'])
                self.respond(200, {'started': True})
                return
            if self.path == '/api/land':
                drones.land(request['drone'])
                self.respond(200, {'started': True})
                return
            if self.path == '/api/nodes':
                drone, action = request['drone'], request['action']
                if self.headers.get('Accept') == RESTART_STREAM:
                    self.stream_restart(drone, action)
                else:
                    self.respond(200, {'output': drones.node_action(drone, action)})
                return
            if isinstance(request, dict) and request.get('action') == 'status':
                self.respond(200, self.server.calibration.status())
                return
            self.server.calibration.request(request)
        except (ValueError, TypeError, KeyError) as error:
            self.respond(400, {'error': str(error)})
            return
        except RuntimeError as error:
            self.respond(409, {'error': str(error)})
            return
        self.respond(202, {'accepted': True})

    def log_message(self, format, *args):
        if urlsplit(self.path).path not in ('/api/calibration', '/api/routine'):
            super().log_message(format, *args)


def terminal(websocket):
    """Bridge one browser terminal to a drone's screen session.

    Browser messages are JSON {"input": str} or {"cols": int, "rows": int}.
    Server messages are binary drone output or text connection errors.
    """
    url = urlsplit(websocket.request.path)
    drone = url.path.rsplit('/', 1)[-1]
    start = parse_qs(url.query).get('start') == ['1']
    size = json.loads(websocket.recv())
    try:
        client, channel = drones.open_terminal(drone, int(size['cols']), int(size['rows']), start,
                                              active=lambda: websocket.state is State.OPEN)
    except (ValueError, RuntimeError) as error:
        logging.warning('Terminal connection to %s failed: %s', drone, error)
        try:
            websocket.send(str(error))
        except ConnectionClosed:
            pass
        return

    def disconnected(error):
        if websocket.state is not State.OPEN:
            return
        message = '%s: SSH terminal disconnected: %s' % (drone, error or 'connection closed')
        logging.warning('%s', message)
        try:
            websocket.send(message)
        except ConnectionClosed:
            pass

    def output():
        try:
            while True:
                data = channel.recv(4096)
                if not data:
                    transport = client.get_transport()
                    if transport is None or not transport.is_active():
                        disconnected(transport.get_exception() if transport else None)
                    break
                websocket.send(data)
        except (OSError, EOFError, paramiko.SSHException) as error:
            disconnected(error)
        except ConnectionClosed:
            pass
        finally:
            websocket.close()

    threading.Thread(target=output, daemon=True).start()
    try:
        for message in websocket:
            message = json.loads(message)
            if 'input' in message:
                channel.send(message['input'].encode('utf-8'))
            else:
                channel.resize_pty(width=int(message['cols']), height=int(message['rows']))
    except (OSError, EOFError, paramiko.SSHException) as error:
        disconnected(error)
    except ConnectionClosed:
        pass
    finally:
        # Detaches screen; anything running on the drone keeps running.
        client.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8000)
    parser.add_argument('--state', type=Path, default=ROOT.parents[1] / '.calibration-state.json')
    args = parser.parse_args()
    if not 1 <= args.port <= 65534:
        parser.error('--port must be between 1 and 65534 (the terminal uses the next port)')
    try:
        release_dashboard_ports(args.port)
    except RuntimeError as error:
        parser.exit(1, 'dashboard: %s\n' % error)
    logging.basicConfig(level=logging.INFO)
    handler = partial(DashboardHandler, directory=str(ROOT))
    drones.routine_started = record_run
    with ThreadingHTTPServer(('127.0.0.1', args.port), handler) as server:
        server.calibration = AnchorCalibration(args.state)
        origins = ['http://localhost:%d' % args.port, 'http://127.0.0.1:%d' % args.port]
        terminals = serve(terminal, '127.0.0.1', args.port + 1, origins=origins)
        threading.Thread(target=terminals.serve_forever, daemon=True).start()
        relay_stop = threading.Event()
        relay = threading.Thread(target=peer_relay.run, args=(relay_stop,), daemon=True)
        relay.start()
        print('Dashboard: http://localhost:%d' % server.server_port, flush=True)
        def stop(signum, frame):
            raise KeyboardInterrupt
        signal.signal(signal.SIGTERM, stop)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            relay_stop.set()
            terminals.shutdown()
            relay.join(timeout=8)
            server.calibration.close()


if __name__ == '__main__':
    main()
