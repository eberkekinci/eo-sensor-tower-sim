'Configured continuous pan; frozen earlier profiles remain bounded.'
import math
import unittest
from dataclasses import replace
from test_manual_console import build, request, ROOT
from eo_operator.control import OperatorControl
from eo_operator.config import load_operator_config,validate_pan_world
from eo_gimbal_control.commands import MovementCommand,CenterCommand
from eo_gimbal_control.safety import LimitState

class ContinuousPanTests(unittest.TestCase):
    def setUp(self):
        old=build()
        self.op=OperatorControl(replace(old.config,continuous_pan=True),old.safety,old.acquisition,old.control)
    def test_world_and_config_match(self):
        validate_pan_world(ROOT,load_operator_config(ROOT))
    def test_rates_cross_multiple_turns_both_directions(self):
        for i,pos in enumerate((-20*math.pi,-math.pi,math.pi,20*math.pi)):
            now=(i+1)*.008
            self.op.safety.submit(MovementCommand(now,i,.5,.5),now)
            output=self.op.safety.update(now,pos,math.pi/3)
            self.assertEqual(output.pan_rate_rad_s,.5)
            self.assertEqual(output.tilt_rate_rad_s,0.)
            self.assertEqual(self.op.safety.report().pan_limit_state,LimitState.OK)
    def test_nudge_beyond_old_limit(self):
        self.op.step(.008,(8*math.pi,0),[request(1,'NUDGE','pan','1','fast')],[])
        self.assertGreater(self.op.target[0],8*math.pi)
    def test_center_uses_nearest_equivalent_heading(self):
        for i,pos in enumerate((4*math.pi-.2,-4*math.pi-.2)):
            now=(i+1)*.008
            self.op.safety.submit(CenterCommand(now,i),now)
            output=self.op.safety.update(now,pos,0)
            self.assertGreater(output.pan_rate_rad_s,0.)
    def test_disconnect_still_decays_to_zero(self):
        self.op.safety.submit(MovementCommand(.008,1,.5,0),.008)
        self.op.safety.update(.008,10*math.pi,0)
        self.op.safety.update(2.,10*math.pi,0)
        self.assertEqual(self.op.safety.commanded_rates,(0.,0.))
