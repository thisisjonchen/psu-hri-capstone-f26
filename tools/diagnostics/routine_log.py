#!/usr/bin/env python3
"""Merge routine --log files from both drones into one readable timeline.

Pass run folders (recordings/runs/<time>_<routine>_<drone>/) or routine_log.jsonl files:

    python3 tools/diagnostics/routine_log.py recordings/runs/20261202_*_paired_transport_drone*

Events from both drones and the relay are interleaved by wall time (chrony-synced).
A compact state line per drone is shown every --every seconds (0 hides them).
See ROUTINE_LOGS.md for the fields.
"""
import argparse
import json
import math
from pathlib import Path

QUIET = {'header', 'state', 'end'}


def load(path):
    path = Path(path)
    if path.is_dir():
        path = path / 'routine_log.jsonl'
    records, relay = [], []
    for line in path.read_text(encoding='utf-8').splitlines():
        try:
            records.append(json.loads(line))
        except ValueError:
            records.append({'t': records[-1]['t'] if records else 0, 'kind': 'unreadable_line', 'line': line})
    relay_path = path.with_name('relay.log')
    if relay_path.exists():
        for line in relay_path.read_text(encoding='utf-8').splitlines():
            when, _, status = line.partition(' ')
            relay.append({'t': float(when), 'kind': 'relay', 'status': status})
    return records, relay


def number(value, digits=2):
    return '-' if value is None else '%.*f' % (digits, value)


def state_line(s):
    room, peer = s.get('room') or {}, s.get('peer') or {}
    distance = (math.hypot(room['x'] - peer['x'], room['y'] - peer['y'])
                if room and peer else None)
    status = s.get('plan_status') or ['-', '-', '']
    peer_status = s.get('peer_status') or {}
    trim = (s.get('trim') or {}).get('vector') or {}
    return ('%-8s h %s/%s  xy (%s, %s)  peer d %s age %s  plan %s %s  peer %s %s age %s  clock %s ms  '
            'thr %s  trim z %s  %sV' % (
                s.get('mode'), number(s.get('height')), number(s.get('target_height')),
                number(room.get('x')), number(room.get('y')), number(distance), number(peer.get('age')),
                status[0], status[1], peer_status.get('plan_id', '-'), peer_status.get('state', '-'),
                number(peer_status.get('age')),
                number(s['clock_offset'] * 1e3, 1) if s.get('clock_offset') is not None else '-',
                number((s.get('throttle') or {}).get('throttle'), 0), number(trim.get('z')), number(s.get('voltage'), 1)))


def event_line(record):
    fields = dict((k, v) for k, v in record.items() if k not in ('t', 'kind', 'drone'))
    if record['kind'] == 'log':
        return '%s %s' % (fields['level'], fields['message'])
    if record['kind'] in ('end', 'error') and fields.get('error'):
        return 'END with error:\n' + fields['error'].rstrip()
    return '%s %s' % (record['kind'], json.dumps(fields, sort_keys=True))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('paths', nargs='+', help='run folders or routine_log.jsonl files')
    parser.add_argument('--every', type=float, default=1.0, help='seconds between state lines per drone')
    args = parser.parse_args()

    timeline, relay_seen = [], set()
    for path in args.paths:
        records, relay = load(path)
        header = next((r for r in records if r['kind'] == 'header'), {})
        drone = header.get('drone', Path(path).name)
        print('%s: %s %s, revision %s' % (drone, header.get('routine'), ' '.join(header.get('argv', [])),
                                          header.get('revision')))
        for record in records:
            record['drone'] = drone
        timeline += records
        for record in relay:  # both run folders hold the same relay lines
            key = (record['t'], record['status'])
            if key not in relay_seen:
                relay_seen.add(key)
                timeline.append(dict(record, drone='relay'))
    timeline.sort(key=lambda r: r['t'])
    if not timeline:
        return
    t0, last_state = timeline[0]['t'], {}
    for record in timeline:
        if record['kind'] == 'state':
            if args.every <= 0 or record['t'] - last_state.get(record['drone'], -1e9) < args.every:
                continue
            last_state[record['drone']] = record['t']
            text = state_line(record)
        elif record['kind'] == 'relay':
            text = record['status']
        elif record['kind'] in QUIET and not record.get('error'):
            continue
        else:
            text = event_line(record)
        print('%9.3f  %-6s  %s' % (record['t'] - t0, record['drone'], text))


if __name__ == '__main__':
    main()
