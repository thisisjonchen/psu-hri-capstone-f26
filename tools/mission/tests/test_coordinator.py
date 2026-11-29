"""Mission planning, time limits and VERIFY branching without drones."""
import contextlib
import io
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
        pickup = by_phase(planner.pickup())
        self.assertEqual(list(pickup), ['STAGE_HEIGHT', 'STAGE', 'DESCEND', 'SWEEP', 'LIFT', 'VERIFY'])
        stage, sweep = pickup['STAGE'], pickup['SWEEP']
        self.assertEqual((stage['drone2']['x'], stage['drone2']['y']), (.5, 1.5))
        self.assertEqual((stage['drone1']['x'], sweep['drone1']['y']), (1.5, 2.15))
        self.assertAlmostEqual(sweep['drone1']['window_s'], 1.5 * .65 / .03 + 5)
        self.assertAlmostEqual(pickup['STAGE_HEIGHT']['drone1']['window_s'], 6 + 10 * .25)
        self.assertAlmostEqual(pickup['LIFT']['drone1']['window_s'], 6 + 10 * .6)
        # A retry starts from the lifted height and the end of the sweep.
        retry = by_phase(planner.pickup())
        self.assertAlmostEqual(retry['STAGE_HEIGHT']['drone1']['window_s'], 6 + 10 * .4)
        self.assertAlmostEqual(retry['STAGE']['drone1']['window_s'], 1.5 * .65 / .05 + 5)
        delivery = by_phase(planner.delivery())
        self.assertEqual((delivery['TRANSIT']['drone2']['x'], delivery['RELEASE']['drone2']['y']), (.5, 3.6))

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
        self.probabilities = []

    def estimates(self, since):
        return self.probabilities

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
        pickup = ['STAGE_HEIGHT', 'STAGE', 'DESCEND', 'SWEEP', 'LIFT', 'VERIFY']
        points = ['--payload', '1,2', '--dropoff', '1,4']
        phases, bridges = self.run_mission(points + ['--verify', 'transit'])
        self.assertEqual(phases, ['TAKEOFF'] + pickup + ['TRANSIT', 'LOWER', 'RELEASE', 'LAND'])
        self.assertEqual(bridges['drone1'].commands[-1]['action'], 'LAND')
        phases, _ = self.run_mission(points + ['--verify', 'retry', '--attempts', '2'])
        self.assertEqual(phases, ['TAKEOFF'] + pickup * 2 + ['LAND'])
        phases, _ = self.run_mission(points)
        self.assertEqual(phases, ['TAKEOFF'] + pickup + ['LAND'])
        # Without mapped tags or explicit positions, the mission lands at once.
        phases, _ = self.run_mission([])
        self.assertEqual(phases, ['LAND'])

    def test_verify_combines_both_drones_and_sources(self):
        bridges = {'drone1': FakeBridge(0.), 'drone2': FakeBridge(1.)}
        cnn = []
        coordinator = mission.Coordinator(bridges, mission.parse_args([]),
                                          cnn={'drone2': mock.Mock(since=lambda start: cnn)})
        for telemetry, images, expected in [
                (([.9, .8], [.7]), [.9, .8], 'transit'),
                (([.9], [.1]), [.2], 'land'),        # only drone1's hook caught
                (([.1, .05], [.1]), [.15], 'retry'),
                (([.9], []), [.9], 'transit'),       # drone2 on its CNN alone
                (([.9], [.1]), [.9], 'land'),        # drone2's sources disagree
                (([], [.9]), [], 'land')]:           # drone1 has no estimate
            bridges['drone1'].probabilities, bridges['drone2'].probabilities = telemetry
            cnn[:] = images
            with self.subTest(telemetry=telemetry, cnn=images), contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(coordinator.decide(), expected)
        # Two moderately confident independent sources agree more strongly than either alone.
        self.assertGreater(mission.combine({'telemetry': [.7], 'cnn': [.7]}), .8)


if __name__ == '__main__':
    unittest.main()
