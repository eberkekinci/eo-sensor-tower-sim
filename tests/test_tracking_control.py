'M2 geometry, feedforward, freshness and actual EO safety integration.'
import math
import sys
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)
from eo_tracking.config import load_tracking_config
from eo_tracking.measurement import TrackingMeasurement,encode,decode
from eo_tracking.motion import *
from eo_tracking.producer import MeasurementProducer
from eo_tracking.pid import TrackingPid
from eo_tracking.control import TrackingOperatorControl
from eo_tracking.controller import ControlInput, ControllerSetup, camera_models, load_controller_settings
from eo_acquisition.config_loader import load_acquisition_config
from test_manual_console import build,request

CFG = load_tracking_config(ROOT)
ACQUISITION = load_acquisition_config(ROOT)
CAMERAS = camera_models(ACQUISITION)
MOTOR_MAX = (ACQUISITION.pan_motor.max_rate_rad_s, ACQUISITION.tilt_motor.max_rate_rad_s)
PID_SETTINGS = dict(load_controller_settings(ROOT, CFG.controller.settings))

def make_pid(**overrides):
    """The default controller from the shipped pid.json, with optional setting overrides."""
    return TrackingPid(ControllerSetup({**PID_SETTINGS, **overrides}, CFG, .008, CAMERAS, MOTOR_MAX))

def control_input(measurement, *, now_s, dt_s=.008, joint_positions_rad=(0., 0.),
                  joint_rates_rad_s=(0., 0.), gyro=(), desired_angles_rad=(0., 0.),
                  camera=CAMERAS[1], limit_shape=lambda rates: rates):
    return ControlInput(now_s, dt_s, measurement, joint_positions_rad, joint_rates_rad_s,
                        list(gyro), desired_angles_rad, camera, limit_shape)
def measurement(t=.016,seq=1,**kw):
    return replace(TrackingMeasurement(seq,seq,round(t*1e9),1,math.radians(70),True,False,False,5.,-3.,0.,0.,t),**kw)

class Geometry(unittest.TestCase):
    def test_projection_roundtrip(self):
        for x,y in ((.2,-.3),(-.5,.1),(0.,0.)):
            for actual,expected in zip(angles_from_ray(ray_from_angles(x,y)),(x,y)):
                self.assertAlmostEqual(actual,expected)
    def test_jacobian_finite_difference_all_axes_and_tilts(self):
        for tilt in (-1.,0.,.8):
            ray=ray_from_angles(.3,-.2)
            j=joint_jacobian(ray,tilt)
            for k,omega in enumerate(((-math.sin(tilt),0,math.cos(tilt)),(0,1,0))):
                a=angles_from_ray(ray); b=angles_from_ray(rotate(ray,tuple(-v*1e-7 for v in omega)))
                for i in range(2): self.assertAlmostEqual((b[i]-a[i])/1e-7,j[i][k],places=6)
            demand=(.3,-.1); rates=solve_rates(j,demand,.1)
            for row,value in zip(j,demand): self.assertAlmostEqual(sum(a*b for a,b in zip(row,rates)),value)
    def test_stationary_target_rotation_has_zero_feedforward(self):
        for omega in ((.5,0,0),(0,.5,0),(0,0,.5),(.3,.4,.5)):
            p=MeasurementProducer(CFG)
            history=[GyroPoint(i,i*8_000_000,omega) for i in range(6)]
            meta=SimpleNamespace(camera_id=1,sequence=0,sim_time_ns=0,horizontal_fov_rad=1.)
            first=p.measure(1,meta,(380,290),history)
            ray=camera_rotation(ray_from_angles(math.radians(first.position_error_x),math.radians(first.position_error_y)),history,0,40_000_000,.012)
            f=640/(2*math.tan(.5))
            second=p.measure(2,replace_meta(meta,sequence=1,sim_time_ns=40_000_000),(320-f*ray[1]/ray[0],256-f*ray[2]/ray[0]),history)
            self.assertTrue(second.feedforward_valid)
            self.assertAlmostEqual(second.speed_feedforward_x,0.,places=9)
            self.assertAlmostEqual(second.speed_feedforward_y,0.,places=9)
    def test_missing_gyro_and_camera_change_reset_ff(self):
        p=MeasurementProducer(CFG)
        meta=SimpleNamespace(camera_id=1,sequence=0,sim_time_ns=0,horizontal_fov_rad=1.)
        p.measure(1,meta,(320,256),[])
        self.assertFalse(p.measure(2,replace_meta(meta,sequence=1,sim_time_ns=40_000_000),(330,260),[]).feedforward_valid)
    def test_codec_does_not_trust_reception(self):
        m=measurement(); self.assertEqual(decode(encode(m)).received_s,0)
        for change in (dict(position_error_x=float('nan')),dict(seq=True),dict(speed_feedforward_x=1)):
            with self.assertRaises(ValueError): encode(replace(m,**change))
    def test_pid_saturation_holds_integral_and_caps_slew(self):
        p=make_pid()
        for i in range(50):
            out=p.update(control_input(measurement(),now_s=.016,limit_shape=lambda r:(0.,0.)))
            self.assertEqual(p.integral,[0.,0.]); self.assertTrue(p.saturated)
            self.assertLessEqual(abs(out[0]),p.config.max_acceleration_rad_s2[0]*.008)

def replace_meta(meta,**kw): return SimpleNamespace(**(vars(meta)|kw))

class Authority(unittest.TestCase):
    def setUp(self):
        old=build()
        self.op=TrackingOperatorControl(old.config,old.safety,old.acquisition,old.control,tracking_config=CFG)
        self.op.step(.008,(0,0),[request(1,'MODE','TRACKER')],[])
    def tick(self,t,packets=(),manual=()):
        self.op.step(t,(0,0),list(manual),list(packets))
        return self.op.safety.update(t,0,0)
    def test_image_right_commands_negative_pan_and_up_negative_tilt(self):
        out=self.tick(.016,[measurement()])
        self.assertLess(out.pan_rate_rad_s,0);self.assertLess(out.tilt_rate_rad_s,0)
    def test_disconnect_cannot_be_renewed_by_pid_ticks(self):
        self.tick(.016,[measurement()])
        self.tick(.024)
        self.assertAlmostEqual(self.op.safety.report().command_age_s,.008)
        for i in range(4,160): self.tick(i*.008)
        self.assertEqual(self.op.safety.commanded_rates,(0.,0.))
        self.assertIsNone(self.op.measurement)
    def test_replay_future_stale_do_not_refresh(self):
        self.tick(.016,[measurement()])
        for i,m in enumerate((measurement(),measurement(10,2),measurement(0,3))):
            self.tick(.024+i*.008,[m])
        self.assertEqual(self.op.measurement.seq,1)
        self.assertEqual(self.op.stats['rejected'],3)
    def test_invalid_same_frame_stops_and_resets(self):
        self.tick(.016,[measurement()])
        self.tick(.024,[measurement(seq=2,tracking_valid=False,received_s=.024)])
        self.assertIsNone(self.op.measurement)
        self.assertEqual(self.op.safety.commanded_rates,(0.,0.))
    def test_mode_barrier_consumes_measurement(self):
        self.tick(.016,[measurement()],[request(2,'MODE','MANUAL')])
        self.tick(.024,[],[request(3,'MODE','TRACKER')])
        self.assertIsNone(self.op.measurement)
    def test_ideal_plant_converges(self):
        pos=[0.,0.]
        for i in range(2,250):
            t=i*.008
            packets=[]
            if i%5==0:
                packets=[measurement(t,i,position_error_x=math.degrees(.1+pos[0]),position_error_y=math.degrees(-.06-pos[1]))]
            self.op.step(t,tuple(pos),[],packets)
            out=self.op.safety.update(t,*pos)
            pos[0]+=out.pan_rate_rad_s*.008;pos[1]+=out.tilt_rate_rad_s*.008
        self.assertLess(abs(pos[0]+.1),.003)
        self.assertLess(abs(pos[1]+.06),.003)


class AutomaticAuthority(unittest.TestCase):
    def setUp(self):
        old = build()
        self.op = TrackingOperatorControl(old.config, old.safety, old.acquisition,
                                          old.control, tracking_config=CFG)

    def step(self, time_s, packets=(), manual=()):
        self.op.step(time_s, (0., 0.), list(manual), list(packets))
        return self.op.safety.update(time_s, 0., 0.)

    def test_acquire_and_clear_change_authority_automatically(self):
        self.assertEqual(self.op.mode, 'MANUAL')
        self.step(.008, [measurement(.008, 1)])
        self.assertEqual(self.op.mode, 'TRACKER')
        self.assertIsNotNone(self.op.measurement)
        self.assertEqual(self.op.authority_reason, 'valid target acquired')
        self.step(.016, [measurement(.016, 2, tracking_valid=False)])
        self.assertEqual(self.op.mode, 'MANUAL')
        self.assertTrue(self.op.auto_tracker_armed)
        self.assertEqual(self.op.safety.commanded_rates, (0., 0.))
        self.step(.024, [measurement(.024, 3)])
        self.assertEqual(self.op.mode, 'TRACKER')

    def test_stop_latches_manual_until_clear_and_reacquire(self):
        self.step(.008, [measurement(.008, 1)])
        self.step(.016, [measurement(.016, 2)], [request(1, 'STOP')])
        self.assertEqual(self.op.mode, 'MANUAL')
        self.assertFalse(self.op.auto_tracker_armed)
        self.step(.024, [measurement(.024, 3)])
        self.assertEqual(self.op.mode, 'MANUAL')
        self.assertIsNone(self.op.measurement)
        self.step(.032, [measurement(.032, 4, tracking_valid=False)])
        self.step(.040, [measurement(.040, 5)])
        self.assertEqual(self.op.mode, 'TRACKER')

    def test_expiry_stops_without_reinterpreting_repeating_offset_keys(self):
        self.step(.008, [measurement(.008, 1)])
        self.step(.400)
        state = self.op.status(.400, (0., 0.))
        self.assertEqual(state['mode'], 'TRACKER')
        self.assertFalse(state['auto_tracker_armed'])
        self.assertEqual(self.op.safety.commanded_rates, (0., 0.))
        self.assertIn('expired', state['authority_reason'])

    def test_configured_explicit_policy_preserves_prior_mode_requirement(self):
        old = build()
        op = TrackingOperatorControl(
            replace(old.config, automatic_tracker_authority=False), old.safety,
            old.acquisition, old.control, tracking_config=CFG)
        op.step(.008, (0., 0.), [], [measurement(.008, 1)])
        self.assertEqual(op.mode, 'MANUAL')
        self.assertIsNone(op.measurement)
        self.assertEqual(op.status(.008, (0., 0.))['authority_policy'], 'EXPLICIT')

class BoundaryTests(unittest.TestCase):
    def test_full_gyro_coverage_rejects_gap(self):
        with self.assertRaises(ValueError):
            camera_rotation((1,0,0),[GyroPoint(0,0,(0,0,0)),GyroPoint(2,8_000_000,(0,0,0))],0,8_000_000,.012)
    def test_true_target_motion_is_feedforward(self):
        p=MeasurementProducer(CFG)
        h=[GyroPoint(i,i*8_000_000,(0,0,0)) for i in range(6)]
        meta=SimpleNamespace(camera_id=1,sequence=0,sim_time_ns=0,horizontal_fov_rad=1.)
        p.measure(1,meta,(320,256),h)
        focal=320/math.tan(.5)
        m=p.measure(2,replace_meta(meta,sequence=1,sim_time_ns=40_000_000),(320+focal*math.tan(.004),256),h)
        self.assertTrue(m.feedforward_valid)
        self.assertAlmostEqual(m.speed_feedforward_x,math.degrees(.1))
    def test_measurement_profile_rejects_legacy_motion(self):
        from eo_tracking.source import MeasurementProtocol,TrackingCommandSource
        from eo_network.protocols.eot1 import Eot1CommandProtocol
        from eo_network.command_source import encode_command_datagram
        from eo_network import wire
        from eo_network.protocol import ProtocolError
        p=MeasurementProtocol(Eot1CommandProtocol())
        with self.assertRaises(ProtocolError):
            p.decode(encode_command_datagram(wire.CommandKind.MOVE,1,pan_rate_rad_s=.1))
        self.assertEqual(p.decode(encode(measurement())).seq,1)
    def test_configured_measurement_codec_round_trips(self):
        from dataclasses import replace
        from eo_tracking.measurement import load_measurement_codec
        codec = load_measurement_codec(CFG.measurement_codec)
        original = measurement()
        packet = codec.encode(original)
        self.assertEqual(codec.decode(packet), replace(original, received_s=0.0))
    def test_camera_and_gyro_changes_reset_integrator(self):
        old=build();op=TrackingOperatorControl(old.config,old.safety,old.acquisition,old.control,tracking_config=CFG)
        op.mode='TRACKER'
        op._tracker(measurement(),.016,True)
        for change in (dict(camera_id=2),dict(horizontal_fov_rad=.5),dict(gyro_enabled=True)):
            op.controller.integral=[.1,.1]
            t=op.last_capture_ns/1e9+.04
            op._tracker(measurement(t,op.last_tracker_seq+1,**change),t,True)
            self.assertEqual(op.controller.integral,[0.,0.])
    def test_downstream_limit_holds_integral_and_allows_retreat(self):
        old=build();op=TrackingOperatorControl(old.config,old.safety,old.acquisition,old.control,tracking_config=CFG)
        op.mode='TRACKER'
        pos=(math.pi-.001,0.)
        op.step(.016,pos,[],[measurement(position_error_x=-5.,position_error_y=0.)])
        self.assertEqual(op.controller.integral,[0.,0.]); self.assertTrue(op.controller.saturated)
        self.assertGreater(op.controller.output[0],0.)
        self.assertLess(op.controller.output[0],.01)
    def test_codec_rejects_untrusted_received_field(self):
        import json
        data=json.loads(encode(measurement()));data['received_s']=1
        with self.assertRaises(ValueError): decode(json.dumps(data).encode())

class DelayTests(unittest.TestCase):
    def test_delayed_stationary_ray_is_propagated_before_pid(self):
        pid=make_pid(deadband_px=0.)
        h=[GyroPoint(i,i*8_000_000,(0,0,1.)) for i in range(6)]
        m=measurement(0,gyro_enabled=True,position_error_x=0.,position_error_y=0.)
        pid.update(control_input(m,now_s=.04,joint_rates_rad_s=(1.,0.),gyro=h))
        self.assertAlmostEqual(pid.error[0],.04,places=9)
        self.assertLess(pid.output[0],0.)
    def test_vehicle_rotation_is_cancelled_at_zero_error(self):
        pid=make_pid()
        h=[GyroPoint(0,16_000_000,(0,0,.1))]
        m=measurement(gyro_enabled=True,position_error_x=0.,position_error_y=0.)
        out=pid.update(control_input(m,now_s=.016,gyro=h))
        self.assertAlmostEqual(out[0],-.1)
    def test_explicit_overage_capture_cannot_start_motion(self):
        old=build();op=TrackingOperatorControl(old.config,old.safety,old.acquisition,old.control,tracking_config=CFG)
        op.mode='TRACKER'
        op.step(1.,(0,0),[],[measurement(.1,received_s=1.)])
        self.assertIsNone(op.measurement)
        self.assertEqual(op.stats['rejected'],1)


class FrameReplayTest(unittest.TestCase):
    def test_duplicate_frame_cannot_renew_with_new_packet_and_capture_time(self):
        old=build();op=TrackingOperatorControl(old.config,old.safety,old.acquisition,old.control,tracking_config=CFG)
        op.mode='TRACKER'
        op._tracker(measurement(),.016,True)
        op._tracker(measurement(.056,2,frame_seq=1),.056,True)
        self.assertEqual(op.measurement.seq,1)
        self.assertEqual(op.stats['rejected'],1)

if __name__=='__main__': unittest.main()
