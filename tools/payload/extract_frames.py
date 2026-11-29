#!/usr/bin/env python3
"""Build the CNN dataset from labelled image recordings (capture.py ekf).

  python3 tools/payload/extract_frames.py recordings/step0 --out datasets/payload_frames

Uses the same runs.csv as train_telemetry.py; rows whose recordings have no camera
images are skipped. Keeps original JPEGs taken while flying above --min-height,
every --every-th frame, labelled with the row's own_hook. Writes index.csv and a
copy of cnn.py (shared preprocessing). Zip the output folder and upload it to Google
Drive for tools/payload/train_cnn.ipynb.
"""
import argparse
import csv
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools' / 'diagnostics'))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from capture import CaptureDecoder, read_ekf_events  # noqa: E402
from train_telemetry import read_runs  # noqa: E402

IMAGE_TOPIC = '/raspicam_node/image/compressed'


def extract(folder, row, out, every, min_height):
    decoder, flying, height, count, kept = CaptureDecoder(), False, None, 0, []
    for record in read_ekf_events(folder / row['folder']):
        topic = record['topic']
        if topic == '/pidrone/mode':
            flying = decoder.decode(record).mode == 'FLYING'
        elif topic == '/pidrone/state':
            height = decoder.decode(record).pose_with_covariance.pose.position.z
        elif topic == IMAGE_TOPIC and flying and height is not None and height >= min_height:
            count += 1
            if count % every:
                continue
            name = '%s/%s_%06d.jpg' % (row['session'], row['folder'], count)
            path = out / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(bytes(decoder.decode(record).data))
            kept.append(dict(path=name, session=row['session'], drone=row['drone'],
                             folder=row['folder'], own_hook=row['own_hook'],
                             stamp_ns=record['header_stamp_ns']))
    return kept


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('folder', type=Path, help='folder with runs.csv and the recordings')
    parser.add_argument('--out', type=Path, required=True, help='new dataset folder')
    parser.add_argument('--every', type=int, default=3, help='keep every Nth frame (default: 3, about 10 Hz)')
    parser.add_argument('--min-height', type=float, default=0.2, help='minimum EKF height in meters')
    args = parser.parse_args()
    if args.every < 1:
        parser.error('--every must be at least 1')
    args.out.mkdir(parents=True)
    rows = []
    for row in read_runs(args.folder):
        kept = extract(args.folder, row, args.out, args.every, args.min_height)
        print('%-28s session %-8s own_hook %s: %d frames' % (row['folder'], row['session'], row['own_hook'], len(kept)))
        rows += kept
    if not rows:
        parser.exit(1, 'No camera frames found; record image runs with capture.py ekf.\n')
    with (args.out / 'index.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    shutil.copy(Path(__file__).with_name('cnn.py'), args.out / 'cnn.py')
    print('Wrote %d frames to %s' % (len(rows), args.out))


if __name__ == '__main__':
    main()
