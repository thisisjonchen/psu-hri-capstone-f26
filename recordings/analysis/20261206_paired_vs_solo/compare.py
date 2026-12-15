import json
import math
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'tools/diagnostics'))
from capture import CaptureDecoder, read_ekf_events

RUNS = [
    'hover-drone2-075m-15s-attitude-average-all-20261130T000857Z',
    'square-drone2-100m-075m-fast-20261130T005133Z',
    'paired-hover-first-pose-fix-20261130T232553Z/drone2',
    'paired-hover-first-pose-fix-20261130T232553Z/drone1',
    'runs/20261206_015428_paired_move_drone2',
    'runs/20261206_032804_paired_move_drone2',
    'runs/20261206_032805_paired_move_drone1',
]


def angles(q):
    return [math.degrees(math.atan2(2*(q.w*q.x+q.y*q.z), 1-2*(q.x*q.x+q.y*q.y))),
            math.degrees(math.asin(np.clip(2*(q.w*q.y-q.z*q.x), -1, 1)))]


def distribution(values):
    return {'n': len(values), 'median': float(np.median(values)),
            'std': float(np.std(values)), 'min': float(np.min(values)),
            'max': float(np.max(values)), 'p95': float(np.percentile(values, 95))}


results = {}
for name in RUNS:
    folder = ROOT / 'recordings' / name
    decoder = CaptureDecoder()
    data = defaultdict(list)
    logs, modes, diagnostics = [], [], []
    metadata = {}
    complete = None
    try:
        for record in read_ekf_events(folder, metadata):
            topic = record['topic']
            t = (record['header_stamp_ns'] or record['received_ns']) / 1e9
            if topic not in {'/pidrone/range', '/pidrone/imu', '/pidrone/state',
                             '/pidrone/ekf/odometry', '/pidrone/imu_integrated',
                             '/pidrone/fly_commands', '/pidrone/desired/twist',
                             '/pidrone/battery', '/pidrone/mode', '/rosout_agg',
                             '/pidrone/ekf/status'}:
                continue
            m = decoder.decode(record)
            if topic == '/pidrone/range':
                data['range'].append([t, m.range * 100])
            elif topic == '/pidrone/imu':
                data['fc_attitude'].append([t] + angles(m.orientation))
            elif topic == '/pidrone/ekf/odometry':
                data['ekf_attitude'].append([t] + angles(m.pose.pose.orientation))
            elif topic == '/pidrone/imu_integrated' and m.valid and m.integration_time_us > 0:
                data['accel_norm'].append([t, float(np.linalg.norm(m.delta_velocity) / (m.integration_time_us / 1e6))])
            elif topic == '/pidrone/fly_commands':
                data['rc'].append([t, (m.roll-1500)*.12, (m.pitch-1500)*.12, m.throttle])
            elif topic == '/pidrone/desired/twist':
                data['desired_velocity'].append([t, m.linear.x, m.linear.y])
            elif topic == '/pidrone/battery':
                data['battery'].append([t, m.vbat])
            elif topic == '/pidrone/mode':
                if not modes or modes[-1][1] != m.mode:
                    modes.append([t, m.mode])
            elif topic == '/rosout_agg':
                logs.append([t, m.name, m.msg])
            elif topic == '/pidrone/ekf/status':
                for status in m.status:
                    diagnostics.append([t, {v.key: v.value for v in status.values}])
        complete = True
    except ValueError as error:
        complete = str(error)
    windows = {}
    routine_log = folder / 'routine_log.jsonl'
    routine_details = None
    if routine_log.exists():
        rows = [json.loads(line) for line in routine_log.read_text().splitlines()]
        move = next(r['start'] for r in rows if r['kind'] == 'action_start' and r['action'] == 'move_to')
        arrival = next(r['t'] for r in rows if r['kind'] == 'action_end' and r['action'] == 'move_to')
        windows = {'pre_move_8s': [move-8, move], 'post_move_8s': [arrival, arrival+8]}
        routine_details = {
            'revision': rows[0].get('revision'),
            'velocity_controller': rows[0].get('velocity_controller'),
            'events': [r for r in rows if r['kind'] in ('plan', 'plan_received', 'action_start', 'action_end', 'peer_gap')],
        }
    else:
        for t, source, msg in logs:
            if msg.startswith('Holding altitude'):
                windows['hover_8s'] = [t+2, t+10]
            elif msg.startswith('Holding square waypoint Home'):
                windows['home_hold_5s'] = [t, t+5]
    arrays = {key: np.asarray(value) for key, value in data.items()}
    phases = {}
    for phase, (start, end) in windows.items():
        metrics = {}
        for key, array in arrays.items():
            x = array[(array[:, 0] >= start) & (array[:, 0] < end)]
            if len(x) < 2:
                continue
            if key == 'desired_velocity':
                metrics['desired_velocity_publish_hz'] = len(x)/(end-start)
                metrics['desired_velocity_gap_s'] = distribution(np.diff(x[:, 0]))
            # Approximately match the newest recordings' 10 Hz sampling ceiling.
            bins = np.floor((x[:, 0]-start)/.1).astype(int)
            x = x[np.unique(bins, return_index=True)[1]]
            metrics[key] = [distribution(x[:, i]) for i in range(1, x.shape[1])]
        metrics['diagnostics'] = {}
        for key in ['camera_image_input_age_s', 'fusion_horizon_lag_s', 'worker_jpeg_wait_max_ms', 'worker_imu_wait_max_ms']:
            values = [float(v[key]) for t, v in diagnostics if start <= t < end and key in v and v[key] != 'missing']
            if values:
                metrics['diagnostics'][key] = distribution(values)
        phases[phase] = {'window': [start, end], 'metrics': metrics}
    results[name] = {'capture_complete': complete, 'modes': modes, 'phases': phases,
                     'routine': routine_details,
                     'camera_parameters': metadata.get('parameters', {}).get('/cam'),
                     'recorded_velocity_controller': metadata.get('parameters', {}).get('/pidrone/velocity/controller'),
                     'flight_routine_nodes': sorted(set(source for _, source, msg in logs if 'Taking off' in msg or 'Plan ' in msg))}

report = {'runs': results, 'limitations': [
    'Historical recordings have different dates, flight conditions and potentially code/settings. These are descriptive comparisons, not controlled A/B tests.',
    'Samples are reduced to approximately 10 Hz. No inference about high-frequency motor vibration is possible.',
    'The older paired-hover folder contains two hover_routine processes, not the current leader/follower routine.',
    'Height is raw ToF; FC attitude and EKF attitude are separately labeled. Neither provides independent external ground truth.',
]}
out = Path(__file__).with_name('comparison.json')
out.write_text(json.dumps(report, indent=2) + '\n')
for name, run in results.items():
    compact = {}
    for phase, p in run['phases'].items():
        m = p['metrics']; compact[phase] = {
            'height_std_cm': m.get('range', [{}])[0].get('std'),
            'height_min_max_cm': [m.get('range', [{}])[0].get(k) for k in ['min', 'max']],
            'fc_roll_std_deg': m.get('fc_attitude', [{}])[0].get('std'),
            'ekf_roll_std_deg': m.get('ekf_attitude', [{}])[0].get('std'),
            'command_roll_std_deg': m.get('rc', [{}])[0].get('std'),
            'accel_norm_std_m_s2': m.get('accel_norm', [{}])[0].get('std'),
            'battery_median_v': m.get('battery', [{}])[0].get('median'),
            'velocity_command_hz': m.get('desired_velocity_publish_hz'),
        }
    print(name, json.dumps(compact))
