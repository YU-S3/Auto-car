import json
import math
import subprocess
import sys
import unittest
from pathlib import Path

from numbered_replay import archived_geometry, first_bend_metrics, score


class ReplayCliTest(unittest.TestCase):
    def test_cli_exposes_one_live_route(self):
        command = [sys.executable, '-X', 'utf8', '-B', str(Path(__file__).with_name('numbered_replay.py'))]
        help_result = subprocess.run([*command, '--help'], capture_output=True, encoding='utf8',
                                     check=True, timeout=15)
        self.assertIn('--lab', help_result.stdout)
        self.assertIn('--audit-telemetry', help_result.stdout)
        self.assertNotIn('--route-mode', help_result.stdout)
        self.assertNotIn('--profile', help_result.stdout)
        self.assertNotIn('--table', help_result.stdout)

        retired_result = subprocess.run([*command, '--route-mode', 'numbered'], capture_output=True,
                                        encoding="utf8", timeout=15)
        self.assertEqual(retired_result.returncode, 2)
        self.assertIn('unrecognized arguments: --route-mode numbered', retired_result.stderr)


class ReplayAuditTest(unittest.TestCase):
    def test_archived_photo_score_is_preserved(self):
        archive = Path(__file__).resolve().parents[2]/'simulate/runs/archive-20261202'
        telemetry = next(archive.rglob('run-01/telemetry.json'))
        run = json.loads(telemetry.read_bytes())
        archived = json.loads(telemetry.with_name('audit.json').read_bytes())
        result = score(run, *archived_geometry(run))
        self.assertEqual({key: result[key] for key in archived}, archived)
        bend = result['first_bend']
        self.assertEqual(bend['track_turn_gate_yaw_deg'], -.2)
        self.assertIsNone(bend['pivot_command_s'])
        self.assertIsNone(bend['exit_tangent_crossing_s'])
        self.assertIsNone(bend['first_trusted_exit_s'])
        self.assertIsNone(bend['outer_wheel_saturation_fraction'])

    def test_numbered_archive_with_off_centre_markers(self):
        archive = Path(__file__).resolve().parents[2]/'simulate/runs/archive-20261130'
        telemetry = next(archive.rglob('*d481535-numbered-ec1932/run-01/telemetry.json'))
        run = json.loads(telemetry.read_bytes())
        archived = json.loads(telemetry.with_name('audit.json').read_bytes())
        result = score(run, *archived_geometry(run))
        self.assertEqual(result['gates'], archived['gates'])
        self.assertEqual(result['passed'], archived['passed'])

    def test_turn_command_and_exit_crossing_are_measured_separately(self):
        def frame(t, x, y, heading, phase, saturated=None, exit_ms=None):
            return dict(t=t, x=x, y=y, h=heading, phase=phase,
                        outer_wheel_saturated=saturated, photo_first_trusted_exit_ms=exit_ms)

        frames = [frame(0, .20, 0, math.pi, 1),
                  frame(.1, .12, 0, math.pi, 3, True),
                  frame(.2, .025, .08, math.pi/2, 3, False),
                  frame(.3, .025, .12, math.pi/2, 4, exit_ms=290),
                  frame(.4, .025, .17, math.pi/2, 1)]
        result = first_bend_metrics({'frames': frames}, [(1, 0), (0, 0), (0, 1)], 'L',
                                    dict(passed=True, gate_duration_s=.3, yaw_deg=90.))
        self.assertEqual(result['entry_longitudinal_distance_m'], .12)
        self.assertEqual(result['pivot_command_s'], .1)
        self.assertEqual(result['pivot_command_end_s'], .3)
        self.assertEqual(result['track_turn_gate_exit_s'], .4)
        self.assertEqual(result['exit_tangent_crossing_s'], .25)
        self.assertEqual(result['exit_tangent_lateral_error_m'], -.025)
        self.assertEqual(result['first_trusted_exit_s'], .29)
        self.assertEqual(result['outer_wheel_saturation_fraction'], .5)


if __name__ == '__main__':
    unittest.main()
