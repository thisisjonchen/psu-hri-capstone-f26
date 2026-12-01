"""Hardware-free visual lift evidence; no ROS or motor commands."""
import unittest

from flight.payload import PickupTracker


class PickupTests(unittest.TestCase):
    def sample(self, tracker, t, drone, tag):
        return tracker.observe(t, drone, tag, t)

    def test_slack_then_lift_confirms_but_grounded_and_hover_do_not(self):
        for motion in ('lift', 'ground', 'hover'):
            tracker = PickupTracker()
            for i in range(20):
                self.sample(tracker, 1 + i * .1, .15 + i * .02, .03)
                self.assertFalse(tracker.confirmed, 'taking up slack is not pickup')
            for i in range(15):
                drone = .55 + (0 if motion == 'hover' else i * .02)
                tag = drone - .5 if motion == 'lift' else .05
                self.sample(tracker, 3 + i * .1, drone, tag)
            self.assertEqual(tracker.confirmed, motion == 'lift')

    def test_duplicate_stale_future_gap_and_outlier_cannot_confirm(self):
        tracker = PickupTracker()
        self.sample(tracker, 1, .6, .1)
        for _ in range(10):
            self.assertFalse(self.sample(tracker, 1, .9, .4))
        self.assertFalse(tracker.observe(2, .9, .4, 3))
        self.assertFalse(tracker.observe(4, .9, .4, 3))
        self.assertFalse(tracker.observe(3, float('nan'), .4, 3))
        self.sample(tracker, 3, .9, .4)  # Gap starts a new ascent window.
        self.assertFalse(tracker.confirmed)
        for i in range(10):
            self.sample(tracker, 3.1 + i * .1, .9, .4)
        self.assertFalse(tracker.confirmed)
        self.sample(tracker, 4.1, 1.2, .7)  # One jump is not sustained ascent.
        # A whole-window endpoint check alone would incorrectly accept this.
        self.assertFalse(tracker.confirmed)

    def test_confirmed_lift_is_revoked_if_tag_falls_behind(self):
        tracker = PickupTracker()
        for i in range(15):
            self.sample(tracker, 1 + i * .1, .6 + i * .02, .1 + i * .02)
        self.assertTrue(tracker.confirmed)
        self.sample(tracker, 2.5, 1., .38)
        self.assertFalse(tracker.confirmed)
