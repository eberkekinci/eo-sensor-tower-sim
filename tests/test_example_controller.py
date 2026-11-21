"""The teaching example controller tracks on an ideal plant and swaps in through config."""
import json
import math
import tempfile
import unittest
from pathlib import Path

from test_tracking_control import CAMERAS, CFG, MOTOR_MAX, ROOT, control_input, measurement
from test_manual_console import build
from eo_tracking.config import load_tracking_config
from eo_tracking.control import TrackingOperatorControl
from eo_tracking.controller import ControllerSetup, load_controller_settings
from eo_tracking.example_controller import ProportionalController

SPEC = 'eo_tracking.example_controller:ProportionalController'
SETTINGS_PATH = 'config/controllers/example_proportional.json'
SETTINGS = dict(load_controller_settings(ROOT, SETTINGS_PATH))
DT = .008


def make(**overrides):
    return ProportionalController(ControllerSetup({**SETTINGS, **overrides}, CFG, DT, CAMERAS, MOTOR_MAX))


def target(t, start, rate):
    return tuple(s + r*t for s, r in zip(start, rate))


def image_errors_deg(pos, bearing):
    """Image angles of a target at joint-angle bearing (same convention as the goldens)."""
    return math.degrees(pos[0]-bearing[0]), math.degrees(bearing[1]-pos[1])


class IdealPlant(unittest.TestCase):
    """Joint rate integrates to joint angle; the target moves at a constant rate."""

    def run_loop(self, step, start=(.12, -.08), rate=(.05, -.03), steps=500):
        pos, log, errors = [0., 0.], {}, []
        held = None
        for i in range(steps):
            t = round(1 + i*DT, 9)
            log[t] = tuple(pos)
            if i % 5 == 0:  # 25 fps, captured two steps before reception
                capture = round(t - 2*DT, 9)
                ex, ey = image_errors_deg(log.get(capture, tuple(pos)), target(capture, start, rate))
                held = measurement(capture, i+1, frame_seq=i+1, position_error_x=ex, position_error_y=ey,
                                   feedforward_valid=True, speed_feedforward_x=math.degrees(-rate[0]),
                                   speed_feedforward_y=math.degrees(rate[1]), received_s=t)
            rates = step(t, tuple(pos), held)
            pos[0] += rates[0]*DT
            pos[1] += rates[1]*DT
            truth = target(t + DT, start, rate)
            errors.append(max(abs(pos[0]-truth[0]), abs(pos[1]-truth[1])))
        return errors

    def test_error_converges_and_stays_bounded(self):
        controller = make()
        errors = self.run_loop(lambda t, pos, m: controller.update(
            control_input(m, now_s=t, joint_positions_rad=pos)))
        self.assertGreater(errors[0], .1)
        self.assertLess(max(errors[250:]), 2e-3)     # converged after 2 s
        self.assertLess(max(errors[100:]), errors[0])  # never grows back
        self.assertFalse(controller.status().saturated)

    def test_rates_are_clamped_to_the_caps(self):
        controller = make()
        rates = controller.update(control_input(measurement(position_error_x=60., position_error_y=-50.),
                                                now_s=.016))
        caps = SETTINGS['max_rate_rad_s']
        self.assertTrue(all(abs(r) <= c for r, c in zip(rates, caps)))
        self.assertEqual(abs(rates[0]), caps[0])
        self.assertTrue(controller.status().saturated)

    def test_bad_settings_are_refused(self):
        for change in ({'gain_per_s': [4., 0.]}, {'max_rate_rad_s': [9., 9.]}, {'use_gyro': 1},
                       {'extra': 1}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                make(**change)


class SwapThroughTower(unittest.TestCase):
    def test_config_selects_the_example_in_the_tower(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'config').mkdir()
            data = json.loads((ROOT / 'config/tracking_control.json').read_text(encoding='utf-8'))
            data['controller'] = {'class': SPEC, 'settings': SETTINGS_PATH}
            (root / 'config/tracking_control.json').write_text(json.dumps(data), encoding='utf-8')
            tracking = load_tracking_config(root)
        old = build()  # settings resolve against the project root, as in the tower
        op = TrackingOperatorControl(old.config, old.safety, old.acquisition, old.control,
                                     tracking_config=tracking)
        self.assertIsInstance(op.controller, ProportionalController)
        self.assertEqual(op.status(.008, (0., 0.))['controller'], SPEC)

        def step(t, pos, m):
            op.step(t, pos, [], [m] if m is not None and m.received_s == t else [])
            out = op.safety.update(t, *pos)
            return out.pan_rate_rad_s, out.tilt_rate_rad_s
        errors = IdealPlant.run_loop(None, step)
        self.assertLess(max(errors[250:]), 3e-3)
        self.assertEqual(op.mode, 'TRACKER')
        self.assertEqual((op.stats['controller_errors'], op.stats['controller_output_refused']), (0, 0))
        self.assertIsNotNone(op.status(5., (0., 0.))['tracking_error_deg'])
        self.assertEqual(op.rows[-1]['saturated'], False)


if __name__ == '__main__':
    unittest.main()
