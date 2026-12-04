#!/usr/bin/env python3
"""Train the per-drone payload classifier from labelled flight recordings.

  python3 tools/payload/train_telemetry.py recordings/step0
  python3 tools/payload/train_telemetry.py recordings/step0 --report-only

FOLDER/runs.csv has one row per drone recording (capture.py telemetry or ekf):

  folder,session,drone,condition,own_hook,battery_start_v,height_m,notes

own_hook is 1 if this drone's hook was caught for the whole flight, otherwise 0
(no thread, thread only, or only the other drone's hook caught). session groups
recordings made together (same day/battery set); validation never mixes them.

Features come from perception/payload_features.py, the same code the onboard
estimator runs. The script scores logistic regression with leave-one-session-out
cross-validation, compares it with a single trim_z threshold, then fits all data
and writes src/params/payload_classifier.json for deployment to both drones.
"""
import argparse
import csv
import datetime
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src'))
sys.path.insert(0, str(ROOT / 'tools' / 'diagnostics'))
from capture import CaptureDecoder, read_ekf_events  # noqa: E402
from perception.payload_features import FEATURES, FeatureWindow  # noqa: E402

WINDOW = dict(window_s=2.0, min_height=0.4, max_mean_climb=0.05, max_height_std=0.05)
USED = ('/pidrone/controller/trim', '/pidrone/fly_commands', '/pidrone/battery',
        '/pidrone/state', '/pidrone/mode')
REQUIRED_COLUMNS = ('folder', 'session', 'drone', 'own_hook')


def read_runs(folder):
    with (folder / 'runs.csv').open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    missing = [name for name in REQUIRED_COLUMNS if rows and name not in rows[0]]
    if not rows or missing:
        raise ValueError('runs.csv needs rows with columns: ' + ', '.join(REQUIRED_COLUMNS))
    for row in rows:
        if row['own_hook'] not in ('0', '1') or not row['session'] or not (folder / row['folder']).is_dir():
            raise ValueError('Invalid runs.csv row (own_hook 0/1, session, existing folder): %s' % row)
    return rows


def recording_windows(path, window, hop):
    """Feature vectors for one recording, sampled every hop seconds of drone ROS time."""
    decoder, vectors, reasons = CaptureDecoder(), [], {}
    flying, next_at = False, None
    for record in read_ekf_events(path):
        if record['topic'] not in USED:
            continue
        message = decoder.decode(record)
        received = record['received_ns'] * 1e-9
        stamp = record['header_stamp_ns'] * 1e-9 if record['header_stamp_ns'] is not None else received
        topic = record['topic']
        if topic == '/pidrone/mode':
            flying = message.mode == 'FLYING'
            if not flying:
                window.reset()
        elif topic == '/pidrone/controller/trim':
            for axis in 'xyz':
                window.add('trim_' + axis, stamp, getattr(message.vector, axis))
        elif topic == '/pidrone/fly_commands':
            window.add('throttle', received, message.throttle)
        elif topic == '/pidrone/battery':
            window.add('vbat', received, message.vbat)
        else:
            window.add('height', stamp, message.pose_with_covariance.pose.position.z)
            window.add('climb', stamp, message.twist_with_covariance.twist.linear.z)
        next_at = received if next_at is None else next_at
        while received >= next_at:
            vector, reason = window.features(next_at) if flying else (None, 'not flying')
            if vector is None:
                reasons[reason] = reasons.get(reason, 0) + 1
            else:
                vectors.append(vector)
            next_at += hop
    window.reset()
    return vectors, reasons


def load_dataset(folder, hop):
    X, y, groups, sources = [], [], [], []
    for row in read_runs(folder):
        vectors, reasons = recording_windows(folder / row['folder'], FeatureWindow(**WINDOW), hop)
        print('%-28s session %-8s own_hook %s: %4d windows (rejected: %s)' % (
            row['folder'], row['session'], row['own_hook'], len(vectors),
            ', '.join('%s %d' % item for item in sorted(reasons.items())) or 'none'))
        X += vectors
        y += [int(row['own_hook'])] * len(vectors)
        groups += [row['session']] * len(vectors)
        sources += [row['folder']] * len(vectors)
    return np.array(X), np.array(y), np.array(groups), sources


def model():
    from sklearn.linear_model import LogisticRegression
    from sklearn.pipeline import make_pipeline
    from sklearn.preprocessing import StandardScaler
    return make_pipeline(StandardScaler(), LogisticRegression(class_weight='balanced', max_iter=1000))


def balanced_accuracy(y, predicted):
    return np.mean([np.mean(predicted[y == label] == label) for label in (0, 1) if np.any(y == label)])


def best_threshold(values, y):
    """trim_z threshold (and direction) with the best balanced accuracy on training data."""
    best = (-1., 0., 1)
    for threshold in np.unique(values):
        for sign in (1, -1):
            score = balanced_accuracy(y, (sign * (values - threshold) >= 0).astype(int))
            best = max(best, (score, threshold, sign))
    return best[1:]


def cross_validate(X, y, groups):
    from sklearn.metrics import roc_auc_score
    folds = []
    for session in sorted(set(groups)):
        train, test = groups != session, groups == session
        if len(set(y[train])) < 2:
            print('  skip %s: the other sessions lack one class' % session)
            continue
        fitted = model().fit(X[train], y[train])
        p = fitted.predict_proba(X[test])[:, 1]
        threshold, sign = best_threshold(X[train, 0], y[train])
        baseline = (sign * (X[test, 0] - threshold) >= 0).astype(int)
        fold = dict(session=session, windows=int(test.sum()),
                    classes=sorted(int(v) for v in set(y[test])),
                    balanced_accuracy=float(balanced_accuracy(y[test], (p >= .5).astype(int))),
                    threshold_balanced_accuracy=float(balanced_accuracy(y[test], baseline)),
                    auc=float(roc_auc_score(y[test], p)) if len(set(y[test])) == 2 else None)
        folds.append(fold)
        print('  held-out %-8s %4d windows: logistic %.3f, trim_z threshold %.3f balanced accuracy%s' % (
            session, fold['windows'], fold['balanced_accuracy'], fold['threshold_balanced_accuracy'],
            '' if fold['auc'] is None else ', AUC %.3f' % fold['auc']))
    return folds


def export(fitted, folds, X, y, groups, sources, out):
    scaler, logistic = fitted.named_steps['standardscaler'], fitted.named_steps['logisticregression']
    result = dict(version=1, features=list(FEATURES), window=WINDOW,
                  mean=scaler.mean_.tolist(), scale=scaler.scale_.tolist(),
                  coef=logistic.coef_[0].tolist(), intercept=float(logistic.intercept_[0]),
                  training=dict(created=datetime.datetime.now().isoformat(timespec='seconds'),
                                windows=int(len(y)), positive_windows=int(y.sum()),
                                sessions=sorted(set(groups)), recordings=sorted(set(sources)),
                                cross_validation=folds))
    out.write_text(json.dumps(result, indent=2) + '\n')
    print('Wrote %s; deploy it to both drones and restart the Payload window.' % out)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('folder', type=Path, help='folder with runs.csv and the recordings')
    parser.add_argument('--out', type=Path, default=ROOT / 'src' / 'params' / 'payload_classifier.json')
    parser.add_argument('--hop', type=float, default=0.5, help='seconds between windows (default: 0.5)')
    parser.add_argument('--report-only', action='store_true', help='cross-validate without writing a model')
    args = parser.parse_args()
    X, y, groups, sources = load_dataset(args.folder, args.hop)
    if len(set(groups)) < 2 or len(set(y)) < 2:
        parser.exit(1, 'Need windows from at least two sessions and both own_hook classes.\n')
    print('Leave-one-session-out cross-validation:')
    folds = cross_validate(X, y, groups)
    if not args.report_only:
        export(model().fit(X, y), folds, X, y, groups, sources, args.out)


if __name__ == '__main__':
    main()
