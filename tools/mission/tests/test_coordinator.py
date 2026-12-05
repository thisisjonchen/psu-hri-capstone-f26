"""Mission planning, time limits and VERIFY branching without drones."""
import contextlib
import io
import math
import sys
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import coordinator as mission


def by_phase(phases):
    return {next(iter(commands.values()))['phase']: commands for commands in phases}


class PlannerTest(unittest.TestCase):
    def setUp(self):
        self.args = mission.parse_args(['--payload', '1,2', '--dropoff', '1,4'])

    def test_sweep_geometry_sides_and_time_limits(self):
        # drone2 starts on the left (lower X), so it takes the -X hook.
        planner = mission.Planner(self.args, 'map', {'drone1': (1.3, 0.), 'drone2': (.2, 0.)})
        self.assertEqual(planner.side, {'drone1': 1, 'drone2': -1})
        self.assertEqual(planner.staging(), {'drone1': (1.5, 1.7), 'drone2': (.5, 1.7)})
        pickup = by_phase(planner.pickup())
        self.assertEqual(list(pickup), ['SWEEP_HEIGHT', 'SWEEP', 'LIFT', 'VERIFY'])  # no takeoff hold or staging
        sweep = pickup['SWEEP']
        self.assertEqual((sweep['drone2']['x'], sweep['drone1']['y']), (.5, 2.15))
        self.assertAlmostEqual(pickup['SWEEP_HEIGHT']['drone1']['window_s'], 6 + 10 * .05)  # from 0.25 m takeoff
        # The first sweep starts from where each drone took off: drone1 at (1.3, 0) -> (1.5, 2.15).
        self.assertAlmostEqual(sweep['drone1']['window_s'], 1.2 * math.hypot(.2, 2.15) / .20 + 3)
        self.assertAlmostEqual(pickup['LIFT']['drone1']['window_s'], 6 + 10 * .6)
        # A retry first backs off to the staging spots at lift height, then drops to sweep height.
        retry = by_phase(planner.pickup(retry=True))
        self.assertEqual(list(retry), ['BACK_OFF', 'SWEEP_HEIGHT', 'SWEEP', 'LIFT', 'VERIFY'])
        self.assertEqual((retry['BACK_OFF']['drone2']['x'], retry['BACK_OFF']['drone2']['y']), (.5, 1.7))
        self.assertAlmostEqual(retry['BACK_OFF']['drone1']['window_s'], 1.2 * .45 / .20 + 3)
        self.assertAlmostEqual(retry['SWEEP_HEIGHT']['drone1']['window_s'], 3 + 4 * .6)  # a descent
        self.assertAlmostEqual(retry['SWEEP']['drone1']['window_s'], 1.2 * .45 / .20 + 3)
        delivery = by_phase(planner.delivery())
        self.assertEqual((delivery['TRANSIT']['drone2']['x'], delivery['RELEASE']['drone2']['y']), (.5, 3.7))
        self.assertEqual(delivery['RELEASE']['drone2']['speed'], .20)

    def test_drones_must_start_side_by_side(self):
        with self.assertRaisesRegex(ValueError, 'side by side'):
            mission.sides({'drone1': (1., 0.), 'drone2': (1.1, 2.)})


class FakeBridge(object):
    def __init__(self, x):
        self.started = 0
        self.messages = {
            '/pidrone/localization/fused': {'header': {'frame_id': 'map'},
                                            'pose': {'pose': {'position': {'x': x, 'y': 0.}}}},
            '/pidrone/apriltag/map': {'header': {'frame_id': 'map'}, 'tag_ids': [],
                                      'positions': []}}
        self.commands = []
        self.probabilities, self.frames = [], []

    def estimates(self, since):
        return self.probabilities

    def tag_frames(self, since):
        return self.frames

    def get(self, topic):
        if topic == '/pidrone/routine/start':
            self.started += 1  # The start arrives after the coordinator's first check.
            return {}, self.started > 1
        message = self.messages.get(topic)
        return message, (mission.time.monotonic() if message else None)

    def command(self, command):
        self.commands.append(command)


class CoordinatorTest(unittest.TestCase):
    def run_mission(self, argv):
        bridges = {'drone1': FakeBridge(0.), 'drone2': FakeBridge(1.)}
        coordinator = mission.Coordinator(bridges, mission.parse_args(argv))
        phases = []
        coordinator.wait = lambda seconds: phases.append(coordinator.current['drone1']['phase'])
        with contextlib.redirect_stdout(io.StringIO()), mock.patch.object(mission.time, 'sleep'):
            coordinator.run()
        return phases, bridges

    def test_verify_outcomes(self):
        pickup = ['SWEEP_HEIGHT', 'SWEEP', 'LIFT', 'VERIFY']
        retry = ['BACK_OFF'] + pickup
        points = ['--payload', '1,2', '--dropoff', '1,4']
        phases, bridges = self.run_mission(points + ['--verify', 'transit'])
        self.assertEqual(phases, pickup + ['TRANSIT', 'LOWER', 'RELEASE', 'LAND'])
        self.assertEqual(bridges['drone1'].commands[-1]['action'], 'LAND')
        phases, _ = self.run_mission(points + ['--verify', 'retry', '--attempts', '2'])
        self.assertEqual(phases, pickup + retry + ['LAND'])
        phases, _ = self.run_mission(points)
        self.assertEqual(phases, pickup + ['LAND'])
        # Without mapped tags or explicit positions, the mission lands at once.
        phases, _ = self.run_mission([])
        self.assertEqual(phases, ['LAND'])

    def test_telemetry_decides_and_a_trusted_tag_can_only_veto(self):
        bridges = {'drone1': FakeBridge(0.), 'drone2': FakeBridge(1.)}
        coordinator = mission.Coordinator(bridges, mission.parse_args(['--tag-veto']))
        lifted, one_hook, still = climb(1.), climb(.5), climb(0.)
        glimpses = [f if i % 5 == 0 else dict(f, tags=[]) for i, f in enumerate(still)]
        for telemetry, frames, expected in [
                (([.9, .8], [.7]), lifted, 'transit'),
                (([.1, .05], [.1]), lifted, 'retry'),    # telemetry no: the tag is ignored
                (([.9], [.1]), lifted, 'retry'),         # mixed telemetry: one hook
                (([], [.9]), lifted, 'land'),            # drone1 has no estimate
                (([.9], [.9]), still, 'retry'),          # trusted tag stayed on the floor
                (([.9], [.9]), one_hook, 'retry'),       # trusted tag rose at half rate
                (([.9], [.9]), glimpses, 'transit'),     # tag mostly out of view: not trusted
                (([.9], [.9]), [], 'transit')]:          # tag never seen
            bridges['drone1'].probabilities, bridges['drone2'].probabilities = telemetry
            bridges['drone1'].frames = bridges['drone2'].frames = frames
            with self.subTest(telemetry=telemetry, case=expected), contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(coordinator.decide(), expected)
        # Without --tag-veto (the default), the same trusted "not lifted" tag only reports.
        coordinator.args.tag_veto = False
        bridges['drone1'].probabilities = bridges['drone2'].probabilities = [.9]
        bridges['drone1'].frames = bridges['drone2'].frames = still
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertEqual(coordinator.decide(), 'transit')
        self.assertIn('veto is off', output.getvalue())

    def test_tag_ratio_cancels_drone_offsets_and_trust_tracks_visibility(self):
        # Each drone's tag height carries its own constant offset (camera mounting, height bias).
        tag = mission.assess_tag({'drone1': climb(1., offset=.1), 'drone2': climb(1., offset=-.1)},
                                 min_climb=.2, lifted_ratio=.75)
        self.assertAlmostEqual(tag['ratio'], 1.)
        self.assertAlmostEqual(tag['trust'], 1.)
        self.assertTrue(tag['lifted'])
        half = [f if i % 2 else dict(f, tags=[]) for i, f in enumerate(climb(0., steps=12))]
        tag = mission.assess_tag({'drone1': half}, min_climb=.2, lifted_ratio=.75)
        self.assertAlmostEqual(tag['ratio'], 0.)
        self.assertAlmostEqual(tag['seen_fraction'], .5)
        self.assertAlmostEqual(tag['trust'], .5)
        self.assertFalse(tag['lifted'])
        tag = mission.assess_tag({'drone1': climb(1., top=.35)}, min_climb=.2, lifted_ratio=.75)
        self.assertAlmostEqual(tag['trust'], .25)  # only 5 cm of climb seen

    def test_tag_fit_ignores_the_slack_thread_low_in_the_climb(self):
        # Hooked payload: it stays on the floor until the drones pass 0.8 m, then rises 1:1.
        frames = [{'drone_height': h, 'tags': [{'id': 0, 'tag_height': max(.05, h - .75)}]}
                  for h in [.3 + .025 * i for i in range(33)]]
        whole = mission.assess_tag({'drone1': frames}, min_climb=.1, lifted_ratio=.75)
        self.assertLess(whole['ratio'], .75)  # the whole climb looks like "not lifted"
        top = mission.assess_tag({'drone1': frames}, min_climb=.1, lifted_ratio=.75, min_height=.95)
        self.assertAlmostEqual(top['ratio'], 1.)
        self.assertTrue(top['lifted'])
        self.assertEqual(top['frames'], 7)  # only frames at 0.95 m and above are counted


def climb(ratio, offset=0., bottom=.3, top=.9, steps=13):
    """Hand-set reports: the tag rises `ratio` times as fast as the drone climbs."""
    heights = [bottom + (top - bottom) * i / (steps - 1) for i in range(steps)]
    return [{'drone_height': h, 'tags': [{'id': 0, 'tag_height': .05 + offset + ratio * (h - bottom)}]}
            for h in heights]


if __name__ == '__main__':
    unittest.main()
