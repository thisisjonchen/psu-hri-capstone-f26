"""Verify both hooks on the leader from local and relayed pickup reports."""
from __future__ import division

from collections import deque
import json
import math
import threading

from localization.state_checks import fresh
from perception.payload_features import CAUGHT, telemetry_belief

VERIFY_S = 5.0
ESTIMATE_TIMEOUT_S = 1.0  # two 2 Hz reporting periods
TAG_FIT_BAND_M = 0.15  # skip slack at the bottom of the lift
TAG_MIN_CLIMB_M = 0.10
TAG_NOISE_M = 0.10
TAG_MIN_TRUST = 0.6
TAG_LIFTED_RATIO = 0.75


def assess_tag(frames_by_drone):
    """Fit tag rise / drone rise, removing each camera's constant height offset.

    Frames with no sighting count against trust, as do a short climb and a noisy fit.
    """
    total, climb, centered = 0, 0., []
    for frames in frames_by_drone:
        total += len(frames)
        points = [(x, y) for x, y in frames if y is not None]
        if len(points) < 2:
            continue
        heights, tags = zip(*points)
        climb = max(climb, max(heights) - min(heights))
        mean_x, mean_y = sum(heights) / len(points), sum(tags) / len(points)
        centered.extend((x - mean_x, y - mean_y) for x, y in points)
    seen = len(centered)
    result = dict(frames=total, seen=seen, climb=climb, ratio=None, trust=0.)
    spread = sum(x * x for x, _ in centered)
    if seen < 5 or spread < 1e-6:
        return result
    ratio = sum(x * y for x, y in centered) / spread
    residual = math.sqrt(sum((y - ratio * x) ** 2 for x, y in centered) / seen)
    trust = (seen / total * min(1., climb / TAG_MIN_CLIMB_M)
             * max(0., 1 - residual / TAG_NOISE_M))
    result.update(ratio=ratio, trust=trust)
    return result


def number(value):
    return type(value) in (int, float) and not math.isnan(value) and not math.isinf(value)


class PickupVerifier(object):
    """Collect one stream per drone. Use source stamps to isolate each attempt."""

    def __init__(self, tag_id, carry_height):
        import rospy
        from std_msgs.msg import String

        self.now = rospy.get_time
        self.tag_id = tag_id
        self.min_height = carry_height - TAG_FIT_BAND_M
        self.lock = threading.Lock()
        self.estimates, self.frames = {}, {}
        for drone, prefix in (('drone1', ''), ('drone2', 'peer_')):
            self.estimates[drone] = deque(maxlen=20)
            self.frames[drone] = deque(maxlen=450)
            rospy.Subscriber('/pidrone/payload/' + prefix + 'estimate', String,
                             self.estimate, callback_args=drone, queue_size=2)
            rospy.Subscriber('/pidrone/apriltag/' + prefix + 'relative', String,
                             self.frame, callback_args=drone, queue_size=10)

    def report(self, msg, key):
        try:
            data = json.loads(msg.data)
        except (TypeError, ValueError):
            return None
        stamp = data.get(key) if isinstance(data, dict) else None
        if number(stamp) and fresh(stamp, self.now(), ESTIMATE_TIMEOUT_S):
            return data
        return None

    def append(self, stream, stamp, value):
        with self.lock:
            if not stream or stamp > stream[-1][0]:
                stream.append((stamp, value))

    def estimate(self, msg, drone):
        data = self.report(msg, 'window_end')
        if data and data.get('valid') is True and number(data.get('p')) and 0 <= data['p'] <= 1:
            self.append(self.estimates[drone], data['window_end'], data['p'])

    def frame(self, msg, drone):
        data = self.report(msg, 'stamp')
        if not data or not number(data.get('drone_height')) or data['drone_height'] < self.min_height:
            return
        if not isinstance(data.get('tags'), list):
            return
        heights = [t.get('tag_height') for t in data['tags']
                   if isinstance(t, dict) and t.get('id') == self.tag_id]
        height = heights[0] if len(heights) == 1 and number(heights[0]) else None
        self.append(self.frames[drone], data['stamp'], (data['drone_height'], height))

    def decide(self, climb_at, verify_at, tag_veto):
        """Require fresh estimates on both sides. A trusted tag can only veto."""
        end = verify_at + VERIFY_S
        with self.lock:
            samples = {}
            for drone, stream in self.estimates.items():
                windows = [(stamp, p) for stamp, p in stream if verify_at <= stamp <= end]
                samples[drone] = ([p for _, p in windows] if windows and
                                  fresh(windows[-1][0], self.now(), ESTIMATE_TIMEOUT_S) else [])
            frames = [[point for stamp, point in stream if climb_at <= stamp <= end]
                      for stream in self.frames.values()]
        beliefs = dict((name, telemetry_belief(values)) for name, values in samples.items())
        tag = assess_tag(frames)
        if None in beliefs.values():
            decision = 'land'
        elif min(beliefs.values()) < CAUGHT:
            decision = 'retry'
        elif tag_veto and tag['trust'] >= TAG_MIN_TRUST and tag['ratio'] < TAG_LIFTED_RATIO:
            decision = 'retry'
        else:
            decision = 'carry'
        return decision, beliefs, tag
