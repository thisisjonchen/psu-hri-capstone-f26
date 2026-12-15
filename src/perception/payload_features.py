"""Payload-load features from controller telemetry, and the exported classifier.

Shared by the onboard estimator (Python 2.7) and laptop training, so both compute
identical features. Features describe one window of steady flight:

- trim_z: climb-rate PI integral (m/s^2); trim_z/g approximates the extra weight carried.
- trim_x/trim_y: velocity PI integrals (heading-level right/forward). A hook caught on the
  other side pulls sideways; |trim_x| makes the feature independent of left/right side.
- throttle and battery voltage, for the same load seen through the motor command.

Windows are rejected unless the drone is flying steadily above min_height: its average
climb rate is near zero (takeoff and landing ramps are excluded, hover bobbing is not)
and its height spread is small.
"""
from __future__ import division

import json
import math
from collections import deque

import numpy as np

FEATURES = ('trim_z_mean', 'trim_z_std', 'trim_lateral_abs_mean', 'trim_forward_mean',
            'throttle_mean', 'vbat_mean')
SIGNALS = ('trim_x', 'trim_y', 'trim_z', 'throttle', 'vbat', 'height', 'climb')
# Minimum samples per second over a window: controller topics run at 60 Hz, battery at 2 Hz.
MIN_RATES = dict(trim_x=20., trim_y=20., trim_z=20., throttle=20., height=10., climb=10.)
CAUGHT = 0.6


def telemetry_belief(probabilities):
    """Average overlapping steady-flight windows in log-odds, as in training."""
    if not len(probabilities):
        return None
    p = np.clip(probabilities, 1e-3, 1 - 1e-3)
    return float(1 / (1 + np.exp(-np.mean(np.log(p / (1 - p))))))


class FeatureWindow(object):
    def __init__(self, window_s=2.0, min_height=0.4, max_mean_climb=0.05, max_height_std=0.05):
        self.window_s, self.min_height = window_s, min_height
        self.max_mean_climb, self.max_height_std = max_mean_climb, max_height_std
        self.reset()

    def reset(self):
        self.samples = dict((name, deque()) for name in SIGNALS)

    def add(self, signal, stamp, value):
        if not (math.isnan(value) or math.isinf(value) or math.isnan(stamp)):
            buffer = self.samples[signal]
            if buffer and stamp < buffer[-1][0]:
                return  # Out-of-order sample; the window only moves forward.
            buffer.append((stamp, float(value)))

    def features(self, now):
        """Return (feature vector, '') or (None, reason) for the window ending at now."""
        start = now - self.window_s
        values = {}
        for name, buffer in self.samples.items():
            while buffer and buffer[0][0] < start:
                buffer.popleft()
            values[name] = np.array([v for t, v in buffer if t <= now])
        for name, rate in MIN_RATES.items():
            if len(values[name]) < rate * self.window_s:
                return None, 'too few %s samples' % name
        if not len(values['vbat']):
            return None, 'no battery sample'
        height = values['height']
        if height.min() < self.min_height:
            return None, 'below %.2f m' % self.min_height
        if abs(values['climb'].mean()) > self.max_mean_climb or height.std() > self.max_height_std:
            return None, 'not steady'
        vector = np.array([values['trim_z'].mean(), values['trim_z'].std(),
                           np.abs(values['trim_x']).mean(), values['trim_y'].mean(),
                           values['throttle'].mean(), values['vbat'].mean()])
        return vector, ''


class Classifier(object):
    """Logistic regression exported by tools/payload/train_telemetry.py."""

    def __init__(self, model):
        if model.get('version') != 1 or tuple(model.get('features', ())) != FEATURES:
            raise ValueError('Classifier does not match these features; retrain it')
        self.mean = np.array(model['mean'], dtype=float)
        self.scale = np.array(model['scale'], dtype=float)
        self.coef = np.array(model['coef'], dtype=float)
        self.intercept = float(model['intercept'])
        self.window = dict(model['window'])
        shapes = set(v.shape for v in (self.mean, self.scale, self.coef))
        if shapes != set([(len(FEATURES),)]) or not np.all(np.isfinite(
                np.r_[self.mean, self.scale, self.coef, self.intercept])) or np.any(self.scale <= 0):
            raise ValueError('Invalid classifier parameters')

    @classmethod
    def load(cls, path):
        with open(path) as stream:
            return cls(json.load(stream))

    def probability(self, vector):
        """P(this drone's hook is caught) for one feature vector."""
        score = float(np.dot((vector - self.mean) / self.scale, self.coef) + self.intercept)
        return 1. / (1. + math.exp(-max(-50., min(50., score))))
