"""Check horizontal EKF travel against two disjoint pairs of surveyed UWB anchors."""
from collections import deque

import numpy as np


class UwbVelocityCheck(object):
    # Compare two half-second groups one second apart. Distances are meters.
    window = .5
    separation = 1.
    min_radio_travel = .25
    max_travel_toward_radio = .02
    confirmation_s = .2

    def __init__(self, layout, max_odom_gap):
        # Walk the convex outline. Each row pairs opposite edges pointing the same way.
        ids = sorted(layout)
        anchors = np.array([layout[key] for key in ids])
        offsets = anchors[:, :2] - np.mean(anchors[:, :2], axis=0)
        order = np.argsort(np.arctan2(offsets[:, 1], offsets[:, 0]))
        self.ids = [ids[i] for i in order]
        self.start = [0, 3, 1, 0]
        self.end = [1, 2, 2, 3]
        edges = anchors[order[self.end]] - anchors[order[self.start]]
        self.length = np.sqrt(np.sum(edges[:, :2] ** 2, axis=1))
        self.projection = edges / self.length[:, None]
        self.max_odom_gap = max_odom_gap
        self.reset()

    def reset(self):
        self.unreliable = False
        self.last_conflict = None
        self._clear_history()

    def _clear_history(self):
        self.motion = deque(maxlen=128)
        self.pending = deque(maxlen=16)
        self.samples = deque(maxlen=64)
        self.previous_velocity = None
        self.travel = np.zeros(2)
        self.direction = np.zeros(2)
        self.since = np.zeros(2)
        self.last_report = None

    def add_odometry(self, stamp, map_velocity, height, tag_offset_map):
        if self.motion:
            dt = stamp - self.motion[-1][0]
            if dt <= 0.:
                return
            if dt > self.max_odom_gap:
                self._clear_history()  # Never integrate across missing velocity.
            else:
                self.travel += .5 * dt * (self.previous_velocity + map_velocity[:2])
        self.previous_velocity = map_velocity[:2]
        tag = np.array([self.travel[0], self.travel[1], height]) + tag_offset_map
        self.motion.append((stamp, tag))
        self._match()

    def add_ranges(self, stamp, anchor_ids, distances):
        if len(anchor_ids) != 4 or (self.last_report is not None and stamp <= self.last_report):
            return
        by_id = dict(zip(anchor_ids, distances))
        if any(key not in by_id for key in self.ids):
            return
        ranges = np.array([by_id[key] for key in self.ids])
        if not np.all(np.isfinite(ranges)) or np.any(ranges <= 0.):
            return
        squared = ranges * ranges
        # For A -> B, the change in (r_A^2 - r_B^2)/(2*|Bxy-Axy|) is
        # tag displacement projected on this edge, including its vertical slope.
        radio = (squared[self.start] - squared[self.end]) / (2. * self.length)
        self.pending.append((stamp, radio))
        self.last_report = stamp
        self._match()

    def _match(self):
        while self.motion and self.pending and self.pending[0][0] <= self.motion[-1][0]:
            stamp, radio = self.pending.popleft()
            while len(self.motion) > 1 and self.motion[1][0] <= stamp:
                self.motion.popleft()
            begin, tag = self.motion[0]
            if stamp < begin:
                continue
            if stamp > begin:
                end, following = self.motion[1]
                tag = tag + (following - tag) * ((stamp - begin) / (end - begin))
            horizontal = radio - self.projection[:, 2] * tag[2]
            self._compare(stamp, horizontal, self.projection[:, :2].dot(tag[:2]))

    def _compare(self, stamp, radio, predicted):
        if self.samples and stamp - self.samples[-1][0] > self.window:
            self.direction.fill(0)
        self.samples.append((stamp, np.array([radio, predicted])))
        while self.samples[0][0] < stamp - self.separation - self.window:
            self.samples.popleft()
        old = [v for t, v in self.samples if t <= stamp - self.separation]
        recent = [v for t, v in self.samples if t >= stamp - self.window]
        if min(len(old), len(recent)) < 3:
            self.direction.fill(0)
            return
        observed, expected = (np.median(recent, axis=0) - np.median(old, axis=0)).reshape(2, 2, 2)
        sign = np.sign(observed[:, :1])
        conflict = np.all((sign * observed > self.min_radio_travel)
                          & (sign * expected <= self.max_travel_toward_radio), axis=1)
        direction = sign[:, 0] * conflict
        self.since[direction != self.direction] = stamp
        self.direction = direction
        if np.any(conflict):
            self.last_conflict = stamp
            if np.any(conflict & (stamp - self.since >= self.confirmation_s)):
                self.unreliable = True
        elif (self.unreliable and stamp - self.last_conflict > self.separation + self.window
              and np.all(np.abs(observed - expected) < self.min_radio_travel / 2.)):
            # Both axes agree over a fresh interval entirely after the conflict.
            self.unreliable = False
