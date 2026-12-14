"""SSH access to the drones for the dashboard's script terminals."""
import getpass
import json
import os
import re
import shlex
import socket
import threading
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor

import paramiko

DRONES = ('drone1', 'drone2')
USER = 'duckie'
KEY = Path.home() / '.ssh' / 'pals_ed25519'
CONTAINER = 'pidrone_pkg'
SESSION = 'pidrone'
PACKAGE = '~/catkin_ws/src/pidrone_pkg'
ROUTINES = PACKAGE + '/routines'
LOGS = PACKAGE + '/logs'  # routines write --log files here (flight/run_log.py)
START = 'bash ' + PACKAGE + '/boot/pals-start.sh'
LIST_ROUTINES = 'ls -1 ' + ROUTINES
CHECK_ROUTINE = 'docker exec %s pgrep -f "(^|[ /])[r]outines/[A-Za-z0-9_-]+[.]py([[:space:]]|$)"' % CONTAINER
SCRIPT = re.compile(r'^[A-Za-z0-9_][A-Za-z0-9_-]*\.py$')
# Arguments are typed into a screen window, so exclude quotes and screen/shell escapes.
ARGS = re.compile(r'^[A-Za-z0-9 _.,:=+/@%-]*$')

SSH_CONFIG = '''
# PALS drones
Host drone1 drone2
    HostName %h.local
    User duckie
    IdentityFile ~/.ssh/pals_ed25519
    IdentitiesOnly yes
'''


# Called as routine_started(drone, script, args) after a routine starts; set by the server.
routine_started = None

_setup_lock = threading.Lock()
_clients = {}
_lock = threading.Lock()
_branch_lock = threading.Lock()


def branch_command(drone, action, branch=None, revision=None):
    host(drone)
    helper = Path(__file__).with_name('drone_git.py').read_text(encoding='utf-8')
    args = ['python3', '-c', helper, action]
    if branch is not None:
        args.append(branch)
    if revision is not None:
        args.append(revision)
    code, output = run(drone, 'cd ' + PACKAGE + ' && ' + ' '.join(shlex.quote(arg) for arg in args) + ' 2>&1',
                       timeout=660 if action == 'build' else 90)
    try:
        result = json.loads(output.strip().splitlines()[-1])
    except (ValueError, IndexError):
        raise RuntimeError(output.strip() or 'No branch status received')
    if code or 'error' in result:
        raise RuntimeError(result.get('error', 'Branch operation failed'))
    return result


def branch_results(action, targets, branch=None, revision=None):
    if (not isinstance(targets, (list, tuple)) or not 1 <= len(targets) <= len(DRONES)
            or any(drone not in DRONES for drone in targets) or len(set(targets)) != len(targets)):
        raise ValueError('Select one or two distinct drones')
    targets = tuple(targets)

    def perform(drone):
        try:
            return branch_command(drone, action, branch, revision)
        except (ValueError, RuntimeError) as error:
            return {'error': str(error)}
    with ThreadPoolExecutor(max_workers=len(targets)) as pool:
        return dict(zip(targets, pool.map(perform, targets)))


def branch_action(action, targets, branch=None):
    if action not in ('switch', 'clear'):
        raise ValueError('Unknown branch action')
    if action == 'switch' and (not isinstance(branch, str) or
                              not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9._/-]{0,199}', branch)):
        raise ValueError('Invalid branch name')
    if not _branch_lock.acquire(blocking=False):
        raise RuntimeError('A branch action is already in progress')
    try:
        prepared = branch_results('prepare' if action == 'switch' else 'prepare-clear', targets, branch)
        if any('error' in result for result in prepared.values()):
            return {'phase': 'prepare', 'drones': prepared}
        if action == 'clear':
            return {'phase': 'clear', 'drones': branch_results('clear', targets)}
        revisions = {result['target'] for result in prepared.values()}
        if len(revisions) != 1:
            raise RuntimeError('The drones fetched different revisions; no branches changed.')
        revision = revisions.pop()
        switched = branch_results('switch', targets, branch, revision)
        if any('error' in result for result in switched.values()):
            return {'phase': 'switch', 'drones': switched}
        built = branch_results('build', targets, branch, revision)
        return {'phase': 'build', 'drones': {
            drone: dict(switched[drone], **result) for drone, result in built.items()}}
    finally:
        _branch_lock.release()


def host(drone):
    if drone not in DRONES:
        raise ValueError('Unknown drone: %r' % (drone,))
    return drone + '.local'


def create_ssh_key(key):
    """Create an OpenSSH key without requiring a platform's ssh-keygen program."""
    from cryptography.hazmat.primitives import serialization
    from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey

    if key.exists():
        return
    key.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    private = Ed25519PrivateKey.generate()
    with os.fdopen(os.open(str(key), os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), 'wb') as stream:
        stream.write(private.private_bytes(serialization.Encoding.PEM,
                                          serialization.PrivateFormat.OpenSSH,
                                          serialization.NoEncryption()))
    public = private.public_key().public_bytes(serialization.Encoding.OpenSSH,
                                               serialization.PublicFormat.OpenSSH)
    key.with_suffix('.pub').write_bytes(public + (' pals-' + getpass.getuser() + '\n').encode('utf-8'))


def _connect_ssh(client, hostname, timeout, **auth):
    # Some hotspots advertise IPv6 addresses that stall after TCP connects.
    # Let Paramiko select an address if there is no reachable IPv4 endpoint.
    try:
        sock = socket.create_connection((socket.gethostbyname(hostname), 22), timeout=timeout)
    except OSError:
        sock = None
    try:
        # Keep the hostname for host-key verification regardless of socket address.
        client.connect(hostname, username=USER, sock=sock, timeout=timeout,
                       banner_timeout=timeout, auth_timeout=timeout,
                       allow_agent=False, look_for_keys=False, **auth)
        client.get_transport().set_keepalive(15)
    except BaseException:
        if sock is not None:
            sock.close()
        raise


def connect(drone, timeout=5):
    """Open a key-authenticated connection; unknown host keys are rejected."""
    if not KEY.exists():
        raise RuntimeError('%s: no SSH key at %s. Use Connect in the dashboard to set up SSH.' % (drone, KEY))
    client = paramiko.SSHClient()
    client.load_system_host_keys()
    client.set_missing_host_key_policy(paramiko.RejectPolicy())
    try:
        _connect_ssh(client, host(drone), timeout, key_filename=str(KEY))
    except (paramiko.SSHException, EOFError) as error:
        client.close()
        raise RuntimeError('%s: %s' % (drone, error))
    except OSError as error:
        client.close()
        raise RuntimeError('%s is unreachable: %s' % (drone, error))
    return client


def setup_ssh(drone):
    """Connect with a key, installing it with the default password if needed.

    Serialize dashboard Connect requests so they cannot race SSH file writes.
    """
    hostname = host(drone)
    with _setup_lock:
        try:
            create_ssh_key(KEY)
            known_hosts = KEY.parent / 'known_hosts'
            config = KEY.parent / 'config'
            if '# PALS drones' not in (config.read_text(encoding='utf-8') if config.exists() else ''):
                with open(config, 'a', encoding='utf-8', newline='\n') as file:
                    file.write(SSH_CONFIG)

            class TrustFirstUse(paramiko.MissingHostKeyPolicy):
                def missing_host_key(self, client, hostname, server_key):
                    with open(known_hosts, 'a', encoding='utf-8', newline='\n') as file:
                        file.write('%s %s %s\n' % (hostname, server_key.get_name(), server_key.get_base64()))

            for auth in ({'key_filename': str(KEY)}, {'password': 'quackquack'}):
                client = paramiko.SSHClient()
                try:
                    if known_hosts.exists():
                        client.load_host_keys(str(known_hosts))
                    client.set_missing_host_key_policy(TrustFirstUse())
                    try:
                        _connect_ssh(client, hostname, 5, **auth)
                    except paramiko.AuthenticationException:
                        if 'key_filename' in auth:
                            client.close()
                            continue
                        raise
                    if 'key_filename' in auth:
                        return client
                    public = shlex.quote(KEY.with_suffix('.pub').read_text(encoding='utf-8').strip())
                    _, stdout, _ = client.exec_command(
                        'umask 077; mkdir -p ~/.ssh; touch ~/.ssh/authorized_keys; '
                        'grep -qxF %s ~/.ssh/authorized_keys || printf "%%s\\n" %s >> ~/.ssh/authorized_keys'
                        % (public, public), timeout=10)
                    if stdout.channel.recv_exit_status():
                        raise RuntimeError('could not install the key')
                except Exception:
                    client.close()
                    raise
                client.close()
                return connect(drone)
        except (OSError, paramiko.SSHException, EOFError) as error:
            raise RuntimeError('%s: SSH setup failed: %s' % (drone, error)) from error


def run(drone, command, timeout=10, on_line=None):
    """Run a host command over a reused connection; returns (status, stdout)."""
    with _lock:
        client = _clients.get(drone)
        if client is None or not client.get_transport() or not client.get_transport().is_active():
            client = _clients[drone] = connect(drone)
    try:
        _, stdout, _ = client.exec_command(command, timeout=timeout)
        if on_line is None:
            output = stdout.read().decode('utf-8', 'replace')
        else:
            lines = []
            with stdout.channel.makefile('rb') as stream:
                for data in stream:
                    line = data.decode('utf-8', 'replace')
                    lines.append(line)
                    on_line(line)
            output = ''.join(lines)
        return stdout.channel.recv_exit_status(), output
    except (OSError, paramiko.SSHException, EOFError) as error:
        client.close()
        with _lock:
            if _clients.get(drone) is client:
                del _clients[drone]
        # Do not retry here: a command may already have reached the drone.
        raise RuntimeError('%s: SSH command failed: %s' % (drone, error)) from error


def list_scripts(drone):
    status, output = run(drone, LIST_ROUTINES)
    if status:
        raise RuntimeError('%s has no %s' % (drone, ROUTINES))
    return script_names(output)


def script_names(output):
    return sorted(name for name in output.splitlines() if SCRIPT.fullmatch(name))


def routine_running(drone):
    return run(drone, CHECK_ROUTINE)[0] == 0


def status(drone):
    marker = '\nPALS routine status '
    command = (
        'scripts=$(' + LIST_ROUTINES + ') || exit 1\n'
        'nodes=0; ' + START + ' status >/dev/null && nodes=1\n'
        'running=0; ' + CHECK_ROUTINE + ' >/dev/null && running=1\n'
        'printf ' + shlex.quote(marker + '%s %s\n%s\n') + ' "$nodes" "$running" "$scripts"'
    )
    code, output = run(drone, command)
    if code:
        raise RuntimeError('%s has no %s' % (drone, ROUTINES))
    _, separator, report = output.partition(marker)
    flags, _, scripts = report.partition('\n')
    if not separator or flags not in ('0 0', '0 1', '1 0', '1 1'):
        raise RuntimeError('Invalid routine status from %s' % drone)
    nodes, running = flags.split()
    return {'scripts': script_names(scripts), 'nodes': nodes == '1', 'running': running == '1'}


def node_action(drone, action, on_progress=None):
    """Run a disarmed maintenance action through the onboard launcher.

    Returns the script's last output line, which summarizes the result.
    """
    host(drone)
    if action != 'restart':
        raise ValueError('Unknown node action: %r' % (action,))
    def progress(line):
        prefix = 'Restarting: '
        if line.startswith(prefix):
            on_progress(line[len(prefix):].strip())

    code, output = run(drone, START + ' restart 2>&1', timeout=240,
                       on_line=progress if on_progress is not None else None)
    # Interactive container shells print banners first; the script ends with its result.
    lines = output.strip().splitlines() or ['no output']
    if code:
        raise RuntimeError(lines[-1])
    return lines[-1]


def fetch_routine_log(drone, script, since):
    """Text of the newest --log file `script` wrote on `drone` since `since` (laptop
    epoch seconds; the clocks are chrony-synced), or None if there is none."""
    host(drone)
    if not SCRIPT.match(script):
        raise ValueError('Invalid script name')
    pattern = '%s/*_%s_%s.jsonl' % (LOGS, script[:-3], drone)
    code, output = run(drone, 'f=$(ls -1t %s 2>/dev/null | head -1); [ -n "$f" ] && stat -c "%%Y %%n" "$f"' % pattern)
    parts = output.strip().split(' ', 1)
    if code or len(parts) != 2 or not parts[0].isdigit() or int(parts[0]) < since - 60:
        return None
    code, text = run(drone, 'cat ' + shlex.quote(parts[1]), timeout=120)
    if code:
        raise RuntimeError('%s: could not read %s' % (drone, parts[1]))
    return text


def routine_command(script, args):
    if not SCRIPT.match(script):
        raise ValueError('Invalid script name')
    if not ARGS.match(args):
        raise ValueError('Arguments may only contain letters, digits, spaces and _.,:=+/@%-')
    return ' '.join(['python', '-u', ROUTINES + '/' + script] + args.split())


def execute(drone, script, args):
    """Type the routine into the screen session's `routine` window."""
    host(drone)
    command = routine_command(script, args)
    if script not in list_scripts(drone):
        raise ValueError('%s does not have %s' % (drone, script))
    if routine_running(drone):
        raise RuntimeError('%s is already running a routine' % drone)
    # ^U clears any partly typed line; ^M submits.
    stuff = 'docker exec %s screen -S %s -p routine -X stuff %s' % (
        CONTAINER, SESSION, shlex.quote('^U' + command + '^M'))
    status, _ = run(drone, stuff)
    if status:
        raise RuntimeError('%s nodes are not started' % drone)
    if routine_started is not None:
        routine_started(drone, script, args)


def land(drone):
    """Emergency land: Ctrl-C a running routine, whose `finally: drone.finish()` lands
    it with the shared landing code; otherwise start land.py, which runs the same code."""
    host(drone)
    stuff = 'docker exec %s screen -S %s -p routine -X stuff ' % (CONTAINER, SESSION)
    status, _ = run(drone, 'if %s >/dev/null; then %s^C; else %s%s; fi' % (
        CHECK_ROUTINE, stuff, stuff, shlex.quote('^U' + routine_command('land.py', '') + '^M')))
    if status:
        raise RuntimeError('%s nodes are not started' % drone)


def open_terminal(drone, cols, rows, start=False, active=lambda: True):
    """Attach to the drone's screen session; closing only detaches.

    With start (the Connect button), set up SSH, pull updates and start the nodes
    with visible output, then report the exit status as OSC 777.
    """
    client = setup_ssh(drone) if start else connect(drone)
    try:
        channel = client.get_transport().open_session(timeout=5)
        channel.settimeout(10)
        channel.get_pty(term='xterm-256color', width=cols, height=rows)
        attach = 'exec docker exec -it %s bash -c %s' % (CONTAINER, shlex.quote(
            'ulimit -Sn 1024 && exec screen -x %s -p routine' % SESSION))
        if start:
            command = ('git -C ' + PACKAGE + ' pull --ff-only && ' + START +
                       r" start; code=$?; printf '\033]777;%d\007' $code; [ $code -eq 0 ] && " + attach)
        else:
            command = ("until %s status; do [ -n \"$waited\" ] || echo 'Nodes not started: click Connect.'; "
                       'waited=1; sleep 2; done; %s' % (START, attach))
        # SSH setup can take several seconds; honor a canceled browser connection
        # before sending anything that starts nodes. Never stop nodes in cleanup.
        if not active():
            raise RuntimeError('Connection canceled')
        channel.exec_command(command)
        channel.settimeout(None)
        return client, channel
    except Exception as error:
        client.close()
        if isinstance(error, (OSError, paramiko.SSHException, EOFError)):
            raise RuntimeError('%s: terminal connection failed: %s' % (drone, error)) from error
        raise
