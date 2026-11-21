'M3 desired screen-position policy through actual M2 PID and EO safety.'
import json
import math
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch
from test_tracking_control import CAMERAS, CFG, ROOT, control_input, make_pid, measurement
from test_manual_console import build, request
from eo_tracking.control import TrackingOperatorControl
from eo_tracking.config import load_tracking_config
from eo_operator.protocol import decode, encode


class Offsets(unittest.TestCase):
    def setUp(self):
        old = build()
        self.op = TrackingOperatorControl(old.config, old.safety, old.acquisition,
                                          old.control, tracking_config=CFG)
        self.now = 0.
        self.seq = 0

    def tick(self, verb=None, *args, packet=None):
        self.now = round(self.now+.008, 9)
        self.seq += 1
        self.op.step(self.now, (0., 0.),
                     [] if verb is None else [request(self.seq, verb, *args)],
                     [] if packet is None else [replace(packet, seq=self.seq, frame_seq=self.seq,
                        sim_time_ns=round(self.now*1e9), received_s=self.now)])
        return self.op.safety.update(self.now, 0., 0.)

    def tracker(self):
        self.tick('MODE', 'TRACKER')

    def test_image_directions_tiers_and_release(self):
        self.tracker()
        for axis, sign, tier, expected in [('pan','-1','fine',[2.,0.]),
                ('tilt','-1','fast',[2.,-16.]),('pan','1','fast',[-14.,-16.]),
                ('tilt','1','fine',[-14.,-14.])]:
            self.tick('NUDGE', axis, sign, tier)
            self.assertEqual(self.op.offset_px, expected)
        for _ in range(150): self.tick()
        self.assertEqual(self.op.offset_px, [-14.,-14.])
        self.assertEqual(self.op.safety.commanded_rates, (0.,0.))

    def test_both_bounds_clamp_no_queued_travel(self):
        self.tracker()
        for sign in ('1', '-1'):
            for _ in range(30):
                self.tick('NUDGE','pan',sign,'fast')
                self.tick('NUDGE','tilt',sign,'fast')
            self.assertEqual(self.op.offset_px, [-int(sign)*160., int(sign)*128.])
        self.tick('NUDGE','pan','1','fine')
        self.assertEqual(self.op.offset_px[0], 158.)

    def test_reset_in_either_authority_leaves_mode(self):
        self.tracker()
        for mode in ('TRACKER','MANUAL'):
            self.op.offset_px = [32.,-48.]
            self.tick('MODE',mode)
            self.tick('OFFSET_RESET')
            self.assertEqual(self.op.offset_px,[0.,0.])
            self.assertEqual(self.op.mode,mode)

    def test_manual_nudge_and_stop_preserve_offset(self):
        self.op.offset_px = [16.,32.]
        self.tick('NUDGE','pan','1','fine')
        self.assertIsNotNone(self.op.target)
        self.assertEqual(self.op.offset_px,[16.,32.])
        self.tick('STOP')
        self.assertEqual(self.op.offset_px,[16.,32.])
        self.assertEqual(self.op.safety.commanded_rates,(0.,0.))

    def test_invalid_reacquire_and_authority_barrier(self):
        self.tracker()
        self.tick('NUDGE','pan','-1','fast',packet=measurement())
        self.tick(packet=measurement(tracking_valid=False))
        self.assertFalse(self.op.status(self.now,(0,0))['tracking_valid'])
        self.assertEqual(self.op.safety.commanded_rates,(0.,0.))
        self.tick(packet=measurement())
        self.assertTrue(self.op.status(self.now,(0,0))['tracking_valid'])
        self.tick('MODE','MANUAL')
        self.tick('MODE','TRACKER',packet=measurement())
        self.assertIsNone(self.op.measurement)
        self.assertEqual(self.op.offset_px,[16.,0.])

    def test_offset_cannot_refresh_expired_measurement(self):
        self.tracker()
        self.tick(packet=measurement())
        capture = self.op.measurement.sim_time_ns
        for _ in range(150): self.tick('NUDGE','pan','-1','fine')
        state = self.op.status(self.now,(0,0))
        self.assertFalse(state['tracking_valid'])
        self.assertFalse(state['metadata_fresh'])
        self.assertEqual(state['metadata_capture_ns'],capture)
        self.assertEqual(self.op.safety.commanded_rates,(0.,0.))

    def test_metadata_camera_fov_changes_reproject_same_pixels(self):
        self.tracker()
        self.op.offset_px = [160.,-128.]
        previous = None
        for camera,fov in ((1,70),(1,60),(2,40),(3,8)):
            self.tick(packet=measurement(camera_id=camera,horizontal_fov_rad=math.radians(fov)))
            state = self.op.status(self.now,(0,0))
            self.assertEqual(state['camera_id'],camera)
            self.assertEqual(state['offset_px'],[160.,-128.])
            focal = 320/math.tan(math.radians(fov)/2)
            self.assertAlmostEqual(state['offset_deg'][0],math.degrees(math.atan(160/focal)))
            if previous: self.assertLess(state['offset_deg'][0],previous)
            previous = state['offset_deg'][0]

    def test_idle_metadata_reports_selection_without_motion(self):
        self.tick(packet=measurement(camera_id=3,tracking_valid=False,horizontal_fov_rad=math.radians(8)))
        state = self.op.status(self.now,(0,0))
        self.assertEqual(state['camera_id'],3)
        self.assertFalse(state['tracking_valid'])
        self.assertTrue(state['metadata_fresh'])
        self.assertEqual(state['sim_time_s'],self.now)
        self.assertEqual(self.op.safety.commanded_rates,(0.,0.))

    def test_no_metadata_is_explicit(self):
        state = self.op.status(0.,(0,0))
        self.assertIsNone(state['camera_id'])
        self.assertIsNone(state['offset_deg'])
        self.assertFalse(state['metadata_fresh'])

    def test_setpoint_edit_clears_history_preserves_slew_start(self):
        self.tracker()
        self.op.controller.integral = [.1,.1]
        self.op.controller.derivative = [.2,.2]
        self.op.controller.output = (.4,-.3)
        self.tick('NUDGE','pan','-1','fine')
        self.assertEqual(self.op.controller.integral,[0.,0.])
        self.assertEqual(self.op.controller.derivative,[0.,0.])
        self.assertEqual(self.op.controller.output,(.4,-.3))

    def test_zero_residual_at_desired_location(self):
        for camera,fov in ((1,80),(2,30),(3,5),(3,10)):
            self.op.offset_px = [100.,-80.]
            m = measurement(camera_id=camera,horizontal_fov_rad=math.radians(fov))
            desired = self.op._desired_angles(m)
            m = replace(m,position_error_x=math.degrees(desired[0]),position_error_y=math.degrees(desired[1]))
            inp = control_input(m, now_s=.016, joint_positions_rad=(0., .7),
                                desired_angles_rad=desired, camera=CAMERAS[camera])
            self.assertEqual(make_pid().update(inp),(0.,0.))

    def test_jacobian_uses_target_ray_not_residual(self):
        from eo_tracking.motion import joint_jacobian
        desired = (.2,-.1)
        m = measurement(position_error_x=math.degrees(.3),position_error_y=math.degrees(-.2))
        with patch('eo_tracking.pid.joint_jacobian',wraps=joint_jacobian) as project:
            make_pid().update(control_input(m, now_s=.016, joint_positions_rad=(0., .7),
                                            desired_angles_rad=desired))
            from eo_tracking.motion import angles_from_ray
            actual = angles_from_ray(project.call_args.args[0])
            self.assertAlmostEqual(actual[0],.3)
            self.assertAlmostEqual(actual[1],-.2)

    def test_base_operator_control_refuses_offsets(self):
        op = build()
        op.step(.008,(0,0),[request(1,'OFFSET_RESET')],[])
        self.assertEqual(op.stats['rejected'],1)

    def test_reset_protocol_and_console(self):
        self.assertEqual(decode(encode(request(1,'OFFSET_RESET'))).verb,'OFFSET_RESET')
        from manual_control.app import Console, Key
        with patch.object(Console,'send') as send:
            console = Console('127.0.0.1',5800)
            try: console.on_key(Key('r'))
            finally: console.socket.close()
            send.assert_called_once_with('OFFSET_RESET')

    def test_bad_offset_configuration_rejected(self):
        shipped = json.loads((ROOT/'config/tracking_control.json').read_text(encoding="utf-8"))
        for name,value in [('offset_step_px',0),('offset_fast_step_px',1),
                           ('offset_bound_fraction',.5),('offset_bound_fraction',float('nan'))]:
            with tempfile.TemporaryDirectory() as tmp:
                root=Path(tmp);(root/'config').mkdir()
                data={**shipped,name:value}
                (root/'config/tracking_control.json').write_text(json.dumps(data), encoding="utf-8")
                with self.assertRaises(ValueError):load_tracking_config(root)

    def test_retired_input_mode_key_is_rejected(self):
        # Rate mode is gone: a stale input_mode key must fail loudly, not be ignored.
        shipped = json.loads((ROOT/'config/tracking_control.json').read_text(encoding="utf-8"))
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);(root/'config').mkdir()
            data={**shipped,'input_mode':'measurements'}
            (root/'config/tracking_control.json').write_text(json.dumps(data), encoding="utf-8")
            with self.assertRaisesRegex(ValueError,'unknown tracking control keys'):
                load_tracking_config(root)

if __name__ == '__main__': unittest.main()
