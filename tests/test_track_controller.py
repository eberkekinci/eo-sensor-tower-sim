"""TrackController loading, the default PID's settings and reset events, config and status."""
import json
import math
import shutil
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from test_tracking_control import (CAMERAS, CFG, MOTOR_MAX, PID_SETTINGS, ROOT, control_input,
                                   make_pid, measurement)
from test_manual_console import build, display_status
from eo_tracking.config import (CONTROLLER_CLASS_ENV, CONTROLLER_SETTINGS_ENV,
                                controller_from_environment, load_tracking_config, with_controller)
from eo_tracking.control import TrackingOperatorControl
from eo_tracking.controller import (ControllerSetup, ControllerStatus, ResetEvent, TrackController,
                                    controller_name, describe_loop_model, load_track_controller,
                                    resolve_controller_class, validate_loop_model)
from eo_tracking.pid import TrackingPid


class Constant(TrackController):
    """Test controller: a fixed demand, no status."""
    def update(self, inp):
        return tuple(self.setup.settings['rates'])

    def reset(self, event):
        pass


class Exploding(TrackController):
    def __init__(self, setup):
        raise RuntimeError('boom')


class NotAController:
    pass


def write_root(tmp, controller, settings=None):
    root = Path(tmp)
    (root / 'config/controllers').mkdir(parents=True)
    data = json.loads((ROOT / 'config/tracking_control.json').read_text(encoding='utf-8'))
    data['controller'] = controller
    (root / 'config/tracking_control.json').write_text(json.dumps(data), encoding='utf-8')
    if settings is not None:
        (root / controller['settings']).write_text(json.dumps(settings), encoding='utf-8')
    return root


def load(root):
    return load_track_controller(root, load_tracking_config(root), step_s=.008, cameras=CAMERAS,
                                 motor_max_rate_rad_s=MOTOR_MAX)


class Loader(unittest.TestCase):
    def test_pid_alias_is_the_default_controller(self):
        self.assertIs(resolve_controller_class('pid'), TrackingPid)
        self.assertEqual(CFG.controller.spec, 'pid')
        controller = load(ROOT)
        self.assertIsInstance(controller, TrackingPid)
        self.assertEqual(controller_name(controller), 'eo_tracking.pid:TrackingPid')

    def test_module_class_spec_imports_a_subclass(self):
        self.assertIs(resolve_controller_class('eo_tracking.pid:TrackingPid'), TrackingPid)
        with tempfile.TemporaryDirectory() as tmp:
            root = write_root(tmp, {'class': 'test_track_controller:Constant',
                                    'settings': 'config/controllers/constant.json'},
                              {'rates': [.1, -.2]})
            controller = load(root)
        self.assertIsInstance(controller, Constant)
        self.assertEqual(controller.setup.settings['rates'], [.1, -.2])
        self.assertEqual(controller.setup.step_s, .008)
        self.assertEqual(controller.setup.cameras[2].width_px, 640)
        self.assertEqual(controller.setup.motor_max_rate_rad_s, MOTOR_MAX)
        with self.assertRaises(TypeError):
            controller.setup.settings['rates'] = None  # read-only view

    def test_non_subclass_and_base_class_are_refused(self):
        for spec in ('test_track_controller:NotAController', 'eo_tracking.measurement:Eom2Codec',
                     'eo_tracking.controller:TrackController', 'eo_tracking.pid:clip'):
            with self.subTest(spec=spec), self.assertRaisesRegex(
                    ValueError, 'must be a subclass of eo_tracking.controller.TrackController'):
                resolve_controller_class(spec)

    def test_import_error_is_explained(self):
        with self.assertRaisesRegex(ValueError, r"cannot import track controller module "
                                    r"'no_such_controller_pkg'.*pip install -e"):
            resolve_controller_class('no_such_controller_pkg:Mine')
        with self.assertRaisesRegex(ValueError, "has no 'Missing'"):
            resolve_controller_class('eo_tracking.pid:Missing')
        for spec in ('TrackingPid', 'eo_tracking.pid:', ':TrackingPid'):
            with self.subTest(spec=spec), self.assertRaisesRegex(ValueError, 'module:ClassName'):
                resolve_controller_class(spec)

    def test_settings_file_must_exist_and_hold_an_object(self):
        choice = {'class': 'test_track_controller:Constant', 'settings': 'config/controllers/c.json'}
        with tempfile.TemporaryDirectory() as tmp:
            root = write_root(tmp, choice)
            with self.assertRaisesRegex(ValueError, 'cannot read track controller settings'):
                load(root)
            (root / choice['settings']).write_text('[1, 2]', encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'must be a JSON object'):
                load(root)
            (root / choice['settings']).write_text('{', encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'invalid JSON'):
                load(root)

    def test_constructor_failure_becomes_a_clear_value_error(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = write_root(tmp, {'class': 'test_track_controller:Exploding',
                                    'settings': 'config/controllers/e.json'}, {})
            with self.assertRaisesRegex(ValueError, 'failed to start: RuntimeError: boom'):
                load(root)


class ControllerConfig(unittest.TestCase):
    def test_controller_block_shape_and_project_relative_path(self):
        for bad in ({'class': 'pid'}, {'class': 'pid', 'settings': 'x.json', 'extra': 1},
                    {'class': '', 'settings': 'x.json'}, {'class': 'pid', 'settings': 3},
                    {'class': 'pid', 'settings': '/etc/pid.json'},
                    {'class': 'pid', 'settings': 'C:\\pid.json'},
                    {'class': 'pid', 'settings': '\\\\server\\share\\pid.json'}, 'pid'):
            with self.subTest(controller=bad), tempfile.TemporaryDirectory() as tmp:
                with self.assertRaisesRegex(ValueError, 'controller'):
                    load_tracking_config(write_root(tmp, bad))

    def test_pid_keys_are_no_longer_shared_settings(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = write_root(tmp, {'class': 'pid', 'settings': 'config/controllers/pid.json'})
            path = root / 'config/tracking_control.json'
            path.write_text(json.dumps({**json.loads(path.read_text(encoding='utf-8')), 'kp': [8., 8.]}),
                            encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'unknown tracking control keys'):
                load_tracking_config(root)


class PidSettings(unittest.TestCase):
    def test_shipped_settings_are_the_pre_split_values(self):
        pid = make_pid()
        self.assertEqual(pid.config.kp, (8.0, 8.0))
        self.assertEqual(pid.config.max_rate_rad_s, (1.8, 1.4))
        self.assertEqual(pid.gyro_max_gap_s, CFG.gyro_max_gap_s)

    def test_invalid_settings_are_refused(self):
        cases = [({'kp': None}, 'missing or unknown'), ({'gain': 1.}, 'missing or unknown'),
                 ({'kp': [8.]}, 'requires two numbers'), ({'kp': 8.}, 'requires two numbers'),
                 ({'kd': [-1., 0.]}, 'finite and nonnegative'),
                 ({'integral_limit_rad_s': float('nan')}, 'finite and nonnegative'),
                 ({'ki': [True, 0.]}, 'finite and nonnegative'),
                 ({'kp': [0., 8.]}, 'must be positive'), ({'derivative_filter_s': 0}, 'must be positive')]
        for change, message in cases:
            settings = {**PID_SETTINGS, **change}
            if change.get('kp', ...) is None:
                del settings['kp']
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, message):
                TrackingPid(ControllerSetup(settings, CFG, .008, CAMERAS, MOTOR_MAX))
        for zero in ('ki', 'kd'):
            make_pid(**{zero: [0., 0.]})
        make_pid(deadband_px=0)

    def test_rate_caps_are_checked_against_the_motor_envelope(self):
        with self.assertRaisesRegex(ValueError, '^tracking rate caps exceed motor envelope$'):
            make_pid(max_rate_rad_s=[MOTOR_MAX[0] + .01, 1.])
        make_pid(max_rate_rad_s=list(MOTOR_MAX))

    def test_setpoint_change_keeps_output_and_every_other_event_clears(self):
        for event in ResetEvent:
            pid = make_pid()
            pid.update(control_input(measurement(), now_s=.016))
            pid.integral, output = [.1, .1], pid.output
            self.assertNotEqual(output, (0., 0.))
            pid.reset(event)
            self.assertEqual(pid.integral, [0., 0.])
            self.assertIsNone(pid.previous_error)
            self.assertEqual(pid.output, output if event is ResetEvent.SETPOINT_CHANGED else (0., 0.))

    def test_status_diagnostics_and_loop_model(self):
        pid = make_pid()
        self.assertEqual(pid.status(), ControllerStatus((0., 0.), False))
        rates = pid.update(control_input(measurement(), now_s=.016))
        self.assertEqual(pid.status(), ControllerStatus(pid.error, pid.saturated))
        values = dict(zip(TrackingPid.DIAGNOSTIC_FIELDS, pid.diagnostics()))
        self.assertEqual(len(values), len(TrackingPid.DIAGNOSTIC_FIELDS))
        self.assertTrue(all(isinstance(v, float) for v in values.values()))
        self.assertEqual((values['shaped_pan'], values['shaped_tilt']), rates)
        self.assertEqual((values['final_pan'], values['final_tilt']), pid.output)
        self.assertEqual(values['p_pan'], -8. * pid.error[0])
        self.assertEqual(values['deadband_pan'], 0.)
        model = pid.loop_model()
        self.assertEqual((model['type'], model['kp'], model['step_s']), ('pid', [8., 8.], .008))
        self.assertEqual(validate_loop_model(model), model)


class LoopModelContract(unittest.TestCase):
    LINEAR = {'type': 'linear', 'step_s': .008,
              'axes': {'pan': {'num': [-3.], 'den': [1.]}, 'tilt': {'num': [-3., 1.], 'den': [1., -.5]}}}

    def test_linear_model_is_copied_as_plain_lists(self):
        model = dict(self.LINEAR, axes={'pan': {'num': (-3,), 'den': (1,)},
                                        'tilt': self.LINEAR['axes']['tilt']})
        self.assertEqual(validate_loop_model(model)['axes']['pan'], {'num': [-3.], 'den': [1.]})
        self.assertIsNone(validate_loop_model(None))

    def test_invalid_models_are_refused(self):
        pid = make_pid().loop_model()
        bad = [
            [1, 2],
            {'type': 'lead_lag'},
            {k: v for k, v in pid.items() if k != 'kd'},
            dict(pid, extra=1),
            dict(pid, kp=[8.]),
            dict(pid, kp=[8., math.nan]),
            dict(pid, step_s=0.),
            dict(pid, kd=[True, 1.]),
            dict(self.LINEAR, axes={'pan': self.LINEAR['axes']['pan']}),
            dict(self.LINEAR, axes={'pan': {'num': [1.], 'den': [0.]},
                                    'tilt': self.LINEAR['axes']['tilt']}),
            dict(self.LINEAR, axes={'pan': {'num': [], 'den': [1.]},
                                    'tilt': self.LINEAR['axes']['tilt']}),
            dict(self.LINEAR, axes={'pan': {'num': [1.] * 40, 'den': [1.]},
                                    'tilt': self.LINEAR['axes']['tilt']}),
        ]
        for model in bad:
            with self.subTest(model=model), self.assertRaises(ValueError):
                validate_loop_model(model)

    def test_describe_reports_errors_instead_of_raising(self):
        class Raising(Constant):
            def loop_model(self):
                raise RuntimeError('no model')

        class Invalid(Constant):
            def loop_model(self):
                return {'type': 'pid'}

        setup = make_pid().setup
        self.assertEqual(describe_loop_model(Raising(setup)), (None, 'RuntimeError: no model'))
        model, error = describe_loop_model(Invalid(setup))
        self.assertIsNone(model)
        self.assertIn('missing', error)
        self.assertEqual(describe_loop_model(Constant(setup)), (None, None))
        self.assertEqual(describe_loop_model(make_pid())[0]['type'], 'pid')


class TowerIntegration(unittest.TestCase):
    def operator(self, controller=None):
        old = build()
        return TrackingOperatorControl(old.config, old.safety, old.acquisition, old.control,
                                       tracking_config=CFG, controller=controller)

    def test_status_names_the_controller_class(self):
        state = self.operator().status(.008, (0., 0.))
        self.assertEqual(state['controller'], 'eo_tracking.pid:TrackingPid')
        self.assertEqual(state['tracking_error_deg'], [0., 0.])
        self.assertIs(state['pid_saturated'], False)

    def test_controller_without_status_reports_nulls(self):
        controller = Constant(ControllerSetup({'rates': [.1, -.2]}, CFG, .008, CAMERAS, MOTOR_MAX))
        op = self.operator(controller)
        op.step(.016, (0., 0.), [], [measurement()])
        self.assertEqual(op.safety.update(.016, 0., 0.).pan_rate_rad_s, .1)
        state = op.status(.016, (0., 0.))
        self.assertEqual(state['controller'], 'test_track_controller:Constant')
        self.assertIsNone(state['tracking_error_deg'])
        self.assertIsNone(state['pid_saturated'])
        row = op.rows[-1]
        self.assertEqual((row['error_rad'], row['saturated'], row['rates_rad_s']), (None, None, (.1, -.2)))

    def test_console_shows_controller_name_and_unknown_saturation(self):
        from manual_control.status_display import dynamic_status
        text = '\n'.join(dynamic_status(
            display_status(controller='my_pkg.control:Proportional', tracking_error_deg=None,
                           pid_saturated=None), connected=True, zoom_camera=1,
            latest_notice='--', latest_warning='--'))
        self.assertIn('| Proportional --', text)
        self.assertIn('PID normal', '\n'.join(dynamic_status(
            display_status(), connected=True, zoom_camera=1, latest_notice='--',
            latest_warning='--')))



class Misbehaving(TrackController):
    """Drives the tower for `good` updates, then returns `bad` (or raises it)."""
    def __init__(self, setup, bad, good=3, reset_error=None, status=None):
        super().__init__(setup)
        self.bad, self.good, self.reset_error, self._status = bad, good, reset_error, status
        self.updates = 0

    def update(self, inp):
        self.updates += 1
        if self.updates <= self.good:
            return (.1, -.05)
        if isinstance(self.bad, Exception):
            raise self.bad
        return self.bad

    def reset(self, event):
        if self.reset_error is not None and self.updates > self.good:
            raise self.reset_error

    def status(self):
        if isinstance(self._status, Exception):
            raise self._status
        return self._status


class ErrorHandling(unittest.TestCase):
    """Controller faults stop the tower, count, report, and never crash the tower."""

    def run_tower(self, controller):
        old = build()
        op = TrackingOperatorControl(old.config, old.safety, old.acquisition, old.control,
                                     tracking_config=CFG, controller=controller)
        moving = []
        for i in range(2, 80):
            t = round(i * .008, 9)
            packets = [measurement(t, i, frame_seq=i, received_s=t)] if i % 5 == 0 else []
            op.step(t, (0., 0.), [], packets)
            out = op.safety.update(t, 0., 0.)
            moving.append((out.pan_rate_rad_s, out.tilt_rate_rad_s) != (0., 0.))
        return op, moving

    def assert_stopped(self, op, moving, counter, message):
        self.assertTrue(any(moving), 'the controller never drove the tower')
        self.assertFalse(moving[-1])
        self.assertEqual(op.safety.commanded_rates, (0., 0.))
        self.assertGreaterEqual(op.stats[counter], 1)
        self.assertRegex(op.message, message)
        self.assertEqual(op.safety.rejected_commands, 0)  # nothing invalid reached the safety layer
        self.assertEqual(op.mode, 'TRACKER')
        op.status(1., (0., 0.))  # status still encodes

    def controller(self, bad, **kwargs):
        return Misbehaving(ControllerSetup({}, CFG, .008, CAMERAS, MOTOR_MAX), bad, **kwargs)

    def test_value_error_takes_the_projection_path(self):
        op, moving = self.run_tower(self.controller(ValueError('near singular')))
        self.assert_stopped(op, moving, 'projection_unavailable', '^near singular$')
        self.assertEqual(op.stats['controller_errors'], 0)

    def test_other_exceptions_count_as_controller_errors(self):
        for error in (RuntimeError('bug'), ZeroDivisionError('division by zero'), KeyError('gain')):
            with self.subTest(error=type(error).__name__):
                op, moving = self.run_tower(self.controller(error))
                self.assert_stopped(op, moving, 'controller_errors',
                                    f'track controller update failed: {type(error).__name__}')
                self.assertEqual(op.stats['projection_unavailable'], 0)

    def test_bad_outputs_are_refused_before_the_safety_layer(self):
        cases = {'nan': ((math.nan, 0.), 'not a finite number'),
                 'infinite': ((0., math.inf), 'not a finite number'),
                 'out of envelope': ((MOTOR_MAX[0] + .001, 0.), 'outside'),
                 'negative out of envelope': ((0., -MOTOR_MAX[1] - .001), 'outside'),
                 'wrong length': ((.1, .1, .1), 'not a .pan, tilt. pair'),
                 'wrong type': ('fast', 'returned str'),
                 'None': (None, 'returned NoneType'),
                 'bool': ((True, 0.), 'not a finite number'),
                 'string element': (('0.1', 0.), 'not a finite number')}
        for name, (bad, message) in cases.items():
            with self.subTest(case=name):
                op, moving = self.run_tower(self.controller(bad))
                self.assert_stopped(op, moving, 'controller_output_refused',
                                    'track controller output refused: .*' + message)

    def test_valid_list_and_int_outputs_are_accepted(self):
        for good in ([.1, -.05], (0, 0.)):
            with self.subTest(output=good):
                op, _ = self.run_tower(self.controller(good))
                self.assertEqual(op.stats['controller_output_refused'], 0)
                self.assertEqual(op.stats['controller_errors'], 0)

    def test_failing_reset_still_stops_the_tower(self):
        op, moving = self.run_tower(self.controller(RuntimeError('bug'), reset_error=KeyError('reset')))
        self.assert_stopped(op, moving, 'controller_errors', 'reset failed: KeyError')
        self.assertGreaterEqual(op.stats['controller_errors'], 2)  # update, then reset

    def test_invalid_or_failing_status_reports_null_and_tracking_continues(self):
        for status in (ControllerStatus((math.nan, 0.), False), ControllerStatus((0., 0.), 1),
                       ControllerStatus((0.,), False), ('error', False), RuntimeError('status bug')):
            with self.subTest(status=status):
                op, moving = self.run_tower(self.controller((.1, -.05), status=status))
                self.assertTrue(moving[-1])  # status is informational: motion continues
                self.assertGreater(op.stats['controller_errors'], 0)
                state = op.status(1., (0., 0.))
                self.assertIsNone(state['tracking_error_deg'])
                self.assertIsNone(state['pid_saturated'])
                self.assertIsNone(op.rows[-1]['error_rad'])
                from eo_operator.protocol import encode_status
                encode_status(state)  # no NaN reaches the wire


class Preflight(unittest.TestCase):
    def test_run_preflight_builds_the_controller_before_webots(self):
        from eo_cli import configure
        from eo_runtime import preflight
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            shutil.copytree(ROOT / 'config', root / 'config')
            (root / 'worlds').mkdir()
            shutil.copy2(ROOT / 'worlds/single_drone.wbt', root / 'worlds/single_drone.wbt')
            (root / 'protos/generated').mkdir(parents=True)
            (root / 'protos/generated/AnimatedMavic.proto').touch()
            path = root / 'config/tracking_control.json'
            data = json.loads(path.read_text(encoding='utf-8'))
            with patch.object(configure, 'read_local', return_value={'webots_home': '/eligible'}), \
                    patch.object(preflight, 'check_controller_python'), \
                    patch.object(preflight, 'require_world_assets'), \
                    patch.object(preflight, 'require_native'), \
                    patch.object(preflight, 'require_free_endpoints'):
                preflight.check_run(root, 'single_drone')
                data['controller']['class'] = 'test_track_controller:NotAController'
                path.write_text(json.dumps(data), encoding='utf-8')
                with self.assertRaisesRegex(ValueError, 'subclass of eo_tracking.controller.TrackController'):
                    preflight.check_run(root, 'single_drone')
                data['controller']['class'] = 'pid'
                path.write_text(json.dumps(data), encoding='utf-8')
                pid_path = root / 'config/controllers/pid.json'
                pid_path.write_text(json.dumps({**PID_SETTINGS, 'max_rate_rad_s': [9., 9.]}),
                                    encoding='utf-8')
                with self.assertRaisesRegex(ValueError, 'tracking rate caps exceed motor envelope'):
                    preflight.check_run(root, 'single_drone')
                # A per-run choice is built by preflight too, before Webots starts.
                checked = preflight.check_run(
                    root, 'single_drone',
                    controller='eo_tracking.example_controller:ProportionalController',
                    controller_settings='config/controllers/example_proportional.json')
                self.assertEqual(checked['track_controller']['class'],
                                 'eo_tracking.example_controller:ProportionalController')
                with self.assertRaisesRegex(ValueError, 'give its settings file too'):
                    preflight.check_run(
                        root, 'single_drone',
                        controller='eo_tracking.example_controller:ProportionalController')


class PerRunControllerChoice(unittest.TestCase):
    EXAMPLE = 'eo_tracking.example_controller:ProportionalController'
    EXAMPLE_SETTINGS = 'config/controllers/example_proportional.json'

    def test_with_controller(self):
        self.assertIs(with_controller(CFG, None, None), CFG)
        changed = with_controller(CFG, self.EXAMPLE, self.EXAMPLE_SETTINGS)
        self.assertEqual((changed.controller.spec, changed.controller.settings),
                         (self.EXAMPLE, self.EXAMPLE_SETTINGS))
        self.assertEqual(changed.gyro_max_gap_s, CFG.gyro_max_gap_s)
        # The configured class (or its alias) keeps the configured settings.
        same = with_controller(CFG, 'eo_tracking.pid:TrackingPid', None)
        self.assertEqual(same.controller.settings, CFG.controller.settings)
        other = with_controller(CFG, None, '/elsewhere/pid.json')
        self.assertEqual((other.controller.spec, other.controller.settings),
                         (CFG.controller.spec, '/elsewhere/pid.json'))
        for spec, settings in ((self.EXAMPLE, None), ('', None), (None, ' ')):
            with self.subTest(spec=spec, settings=settings), self.assertRaises(ValueError):
                with_controller(CFG, spec, settings)

    def test_environment_reaches_the_tower_controller(self):
        environ = {CONTROLLER_CLASS_ENV: self.EXAMPLE, CONTROLLER_SETTINGS_ENV: self.EXAMPLE_SETTINGS}
        tracking = controller_from_environment(CFG, environ)
        self.assertIs(controller_from_environment(CFG, {}), CFG)
        controller = load_track_controller(ROOT, tracking, step_s=.008, cameras=CAMERAS,
                                           motor_max_rate_rad_s=MOTOR_MAX)
        self.assertEqual(controller_name(controller), self.EXAMPLE)

    def test_launcher_settings_path(self):
        from eo_cli.run_example import track_controller_settings_path
        self.assertIsNone(track_controller_settings_path(None))
        self.assertEqual(track_controller_settings_path(ROOT / self.EXAMPLE_SETTINGS),
                         self.EXAMPLE_SETTINGS)
        with tempfile.TemporaryDirectory() as tmp:
            outside = Path(tmp) / 'mine.json'
            outside.write_text('{}', encoding='utf-8')
            self.assertEqual(track_controller_settings_path(outside), str(outside.resolve()))
            with self.assertRaisesRegex(ValueError, 'is not a file'):
                track_controller_settings_path(Path(tmp) / 'missing.json')


if __name__ == '__main__':
    unittest.main()
