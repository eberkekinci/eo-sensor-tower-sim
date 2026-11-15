from __future__ import annotations
import math,sys,unittest
from pathlib import Path
from tracker.visual_servo import visual_command
class VisualServoTests(unittest.TestCase):
 def test_center_is_zero(self):
  c=visual_command(320,256,640,512,math.radians(70),.8,.8,8,.4,.3); self.assertEqual((c.pan_rate_rad_s,c.tilt_rate_rad_s),(0,0))
 def test_frozen_signs_and_limits(self):
  c=visual_command(639,511,640,512,math.radians(70),100,100,0,.4,.3); self.assertEqual((c.pan_rate_rad_s,c.tilt_rate_rad_s),(-.4,.3))
if __name__=='__main__':unittest.main()
