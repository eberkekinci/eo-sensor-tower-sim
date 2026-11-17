from __future__ import annotations
import csv,sys,tempfile,unittest
from pathlib import Path
from tracker.diagnostics import CalibrationLog
class CalibrationLogTests(unittest.TestCase):
 def test_writes_row_off_caller_path(self):
  with tempfile.TemporaryDirectory() as temporary:
   path=Path(temporary)/'log.csv'; log=CalibrationLog(path,1); log.record({'sim_time_ns':1,'frame_seq':1,'camera_id':1,'rtp_timestamp':2,'error_x_px':0,'error_y_px':0,'pan_error_rad':0,'tilt_error_rad':0,'pan_rate_rad_s':0,'tilt_rate_rad_s':0,'tracker':'csrt'}); log.close()
   with path.open(encoding="utf-8", newline="") as handle: self.assertEqual(next(csv.DictReader(handle))['frame_seq'],'1')
if __name__=='__main__':unittest.main()
