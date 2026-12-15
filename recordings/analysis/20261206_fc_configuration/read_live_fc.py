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


try:
    require(os.geteuid()==0, 'Root is required to verify all serial owners')
    pins=dict(l.split('=',1) for l in Path('/home/duckie/catkin_ws/pals.ports').read_text().splitlines() if '=' in l)
    port=Path(pins['PALS_FC_ID'])
    require(port.parent==Path('/dev/serial/by-id') and 'Betaflight' in port.name and 'SPEEDYBEEF405V3' in port.name and port.exists(), 'Pinned FC unavailable')
    require(not running(), 'Stop FC communication before inspection')
    unused(port)
    result['port']=str(port)
    with serial.Serial(str(port),115200,timeout=.02,write_timeout=2,exclusive=True) as connection:
        result['fc_disarmed_before']=list(disarmed(connection))
        api=request(connection,1)
        require(api==bytes([0,1,48]), 'Unsupported MSP API')
        require(request(connection,2)==b'BTFL', 'Expected Betaflight')
        result['raw']['1']=list(api)
        for command in sorted(ALLOWED-{1,101,119}):
            result['raw'][str(command)]=list(request(connection,command))
        for command in [90,92,94,112,131]:
            require(result['raw'][str(command)]==list(request(connection,command)), 'Settings changed during read')
        result['fc_disarmed_after']=list(disarmed(connection))
        result['read_success']=True
except Exception as e:
    result['error']=str(e)
print(json.dumps(result),flush=True)
sys.exit(0 if result.get('read_success') else 1)
