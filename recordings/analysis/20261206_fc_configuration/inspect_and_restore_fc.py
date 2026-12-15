import json, os, re, struct, subprocess, sys, time
from pathlib import Path
import serial

ALLOWED = {1,2,3,4,5,32,36,90,92,94,96,101,111,112,119,131,150}
result = {'time':time.time(), 'method':'MSP read requests only; requires serial owner to be stopped separately; no CLI, config writes, calibration, motor commands or FC reboot', 'raw':{}}

def run(args, timeout=15):
    p=subprocess.run(args,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,universal_newlines=True,timeout=timeout)
    return p.returncode,p.stdout

def require(condition, message):
    if not condition:raise RuntimeError(message)

def running():
    return run(['docker','exec','pidrone_pkg','pgrep','-f','[f]light_controller_node.py'])[0]==0

def mode():
    code,text=run(['docker','exec','pidrone_pkg','bash','-ic','timeout 5 rostopic echo -n1 /pidrone/mode'])
    require(code==0 and re.search(r'^mode: [\"\']?DISARMED[\"\']?\s*$',text,re.M), 'Current ROS mode is not confirmed DISARMED')
    return 'DISARMED'

def unused(port):
    import stat
    target = port.stat().st_rdev
    for fd in Path('/proc').glob('[0-9]*/fd/*'):
        try:
            value = fd.stat()
            require(not (stat.S_ISCHR(value.st_mode) and value.st_rdev == target),
                    'FC serial device is still owned by PID ' + fd.parts[2])
        except (FileNotFoundError, ProcessLookupError):
            pass

def request(connection, command):
    require(command in ALLOWED,'Non-read command rejected')
    connection.write(b'$M<'+bytes([0,command,command]))
    deadline=time.monotonic()+2
    pending=bytearray()
    while time.monotonic()<deadline:
        pending.extend(connection.read(max(1,connection.in_waiting)))
        while len(pending)>=3:
            if pending[:3] not in [b'$M>',b'$M!']:
                del pending[0];continue
            if len(pending)<5:break
            length,code=pending[3],pending[4]
            if len(pending)<length+6:break
            payload=bytes(pending[5:5+length]);checksum=length^code
            for value in payload:checksum^=value
            require(checksum==pending[5+length],'Invalid MSP checksum')
            direction=pending[2];del pending[:length+6]
            if code!=command:continue
            require(direction==ord('>'),'MSP command rejected: '+str(command))
            return payload
    raise RuntimeError('Timed out reading MSP '+str(command))

def disarmed(connection):
    boxes=request(connection,119);status=request(connection,101)
    require(0 in boxes and boxes.index(0)<32 and len(status)>=11,'Cannot decode FC arm status')
    require(not struct.unpack_from('<I',status,6)[0] & (1<<boxes.index(0)),'FC reports ARMED')
    return status


READER_BODY = "\ntry:\n    require(os.geteuid()==0, 'Root is required to verify all serial owners')\n    pins=dict(l.split('=',1) for l in Path('/home/duckie/catkin_ws/pals.ports').read_text().splitlines() if '=' in l)\n    port=Path(pins['PALS_FC_ID'])\n    require(port.parent==Path('/dev/serial/by-id') and 'Betaflight' in port.name and 'SPEEDYBEEF405V3' in port.name and port.exists(), 'Pinned FC unavailable')\n    require(not running(), 'Stop FC communication before inspection')\n    unused(port)\n    result['port']=str(port)\n    with serial.Serial(str(port),115200,timeout=.02,write_timeout=2,exclusive=True) as connection:\n        result['fc_disarmed_before']=list(disarmed(connection))\n        api=request(connection,1)\n        require(api==bytes([0,1,48]), 'Unsupported MSP API')\n        require(request(connection,2)==b'BTFL', 'Expected Betaflight')\n        result['raw']['1']=list(api)\n        for command in sorted(ALLOWED-{1,101,119}):\n            result['raw'][str(command)]=list(request(connection,command))\n        for command in [90,92,94,112,131]:\n            require(result['raw'][str(command)]==list(request(connection,command)), 'Settings changed during read')\n        result['fc_disarmed_after']=list(disarmed(connection))\n        result['read_success']=True\nexcept Exception as e:\n    result['error']=str(e)\nprint(json.dumps(result),flush=True)\n"
import fcntl
maintenance = {'events': [], 'reader': None, 'restored': {}}
lock = open('/tmp/pals-start.lock', 'r')
fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
FC_PATTERN = '[f]light_controller_node.py'
SE_PATTERN = 'fusion(_localization)?_nod[e]|ekf_localization_nod[e]|roslaunch .*fusion(_localization)?[.]launc[h]'
stopped = []

def event(message):
    maintenance['events'].append({'t': time.time(), 'message': message})
    print(message, flush=True)

def is_running(pattern):
    code, text = run(['docker', 'exec', 'pidrone_pkg', 'pgrep', '-f', pattern])
    require(code in (0, 1), 'Could not inspect process: ' + text)
    return code == 0

def wait_state(pattern, expected, seconds=12):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if is_running(pattern) == expected:
            return
        time.sleep(.2)
    raise RuntimeError('Process did not reach expected state: ' + pattern)

def screen(window, contents):
    code, text = run(['docker', 'exec', 'pidrone_pkg', 'screen', '-S', 'pidrone', '-p', window, '-X', 'stuff', contents])
    require(code == 0, 'Screen request failed: ' + text)

try:
    require(os.geteuid() == 0, 'Root required for serial ownership check')
    maintenance['mode_before'] = mode()
    code, text = run(['docker', 'exec', 'pidrone_pkg', 'pgrep', '-f', '(^|[ /])[r]outines/[A-Za-z0-9_-]+[.]py([[:space:]]|$)'])
    require(code == 1, 'A routine is running or cannot be excluded: ' + text)
    require(is_running(FC_PATTERN) and is_running(SE_PATTERN), 'Expected FC and localization nodes running')
    # Stop localization first so the deliberate IMU gap is not treated as a flight sensor fault.
    for window, pattern in [('SE', SE_PATTERN), ('FC', FC_PATTERN)]:
        screen(window, chr(3))
        stopped.append((window, pattern))
        wait_state(pattern, False)
        event(window + ' stopped')
    event('Reading live MSP configuration')
    exec(READER_BODY, globals())
    maintenance['reader'] = result
    require(result.get('read_success'), 'MSP read failed: ' + result.get('error', 'unknown'))
except Exception as error:
    maintenance['error'] = str(error)
    event('Maintenance error: ' + str(error))
finally:
    # Restore only processes this operation stopped. No firmware reboot or configuration write.
    for window, pattern in reversed(stopped):
        try:
            if not is_running(pattern):
                role = 'fc' if window == 'FC' else 'se'
                screen(window, chr(21) + 'bash /home/duckie/catkin_ws/src/pidrone_pkg/boot/screen_node.sh ' + role + chr(13))
                wait_state(pattern, True)
            maintenance['restored'][window] = True
            event(window + ' running')
        except Exception as error:
            maintenance['restored'][window] = str(error)
            event(window + ' restoration error: ' + str(error))
    if stopped:
        try:
            maintenance['mode_after'] = mode()
            event('Mode remains DISARMED')
        except Exception as error:
            maintenance['mode_after_error'] = str(error)
    print('MAINTENANCE_RESULT ' + json.dumps(maintenance), flush=True)
    fcntl.flock(lock, fcntl.LOCK_UN)
    lock.close()
sys.exit(0 if maintenance.get('reader', {}).get('read_success') and not maintenance.get('error') and maintenance.get('mode_after') == 'DISARMED' and all(v is True for v in maintenance['restored'].values()) else 1)
