"""Bounded asynchronous CSV evidence for calibration and Session 11 scoring."""
from __future__ import annotations
import csv, queue, threading
from pathlib import Path


class _AsyncCsvLog:
 def __init__(self,path:Path,fields:tuple[str,...],capacity:int)->None:
  self.path,self.fields=path,fields
  self.queue:queue.Queue[dict[str,object]]=queue.Queue(maxsize=capacity)
  self.dropped=0; self.stop=threading.Event()
  self.thread=threading.Thread(target=self._run,name=f'tracker:log:{path.stem}',daemon=True); self.thread.start()
 def record(self,row:dict[str,object])->None:
  normalized={field:row.get(field,'') for field in self.fields}
  try:self.queue.put_nowait(normalized)
  except queue.Full:self.dropped+=1
 def _run(self)->None:
  self.path.parent.mkdir(parents=True,exist_ok=True)
  with self.path.open('w',newline='',encoding='utf-8') as handle:
   writer=csv.DictWriter(handle,fieldnames=self.fields,lineterminator='\n');writer.writeheader()
   while not self.stop.is_set() or not self.queue.empty():
    try:writer.writerow(self.queue.get(timeout=.1))
    except queue.Empty:continue
 def close(self)->None:self.stop.set();self.thread.join(2)

class CalibrationLog:
 def __init__(self,path:Path,capacity:int=2048)->None:
  self._log=_AsyncCsvLog(path,('sim_time_ns','frame_seq','camera_id','rtp_timestamp','error_x_px','error_y_px','pan_error_rad','tilt_error_rad','pan_rate_rad_s','tilt_rate_rad_s','tracker'),capacity)
 def record(self,row:dict[str,object])->None:
  self._log.record(row)
 @property
 def dropped(self)->int:return self._log.dropped
 def close(self)->None:self._log.close()


TRACKER_EVENT_FIELDS=(
 'interface_version','wall_monotonic_ns','sim_time_ns','event','state','reason',
 'camera_id','frame_seq','rtp_timestamp','tracker','gyro_mode','horizontal_fov_rad',
 'box_x_px','box_y_px','box_width_px','box_height_px','error_x_px','error_y_px',
 'pan_error_visual_rad','tilt_error_visual_rad','gyro_delta_pan_rad','gyro_delta_tilt_rad',
 'pan_error_control_rad','tilt_error_control_rad','pan_rate_cmd_rad_s','tilt_rate_cmd_rad_s',
 'command_seq','command_kind','receiver_replacements_cam1','receiver_replacements_cam2',
 'receiver_replacements_cam3','receiver_failures_cam1','receiver_failures_cam2',
 'receiver_failures_cam3','metadata_misses','imu_seq','imu_seq_gaps','imu_malformed',
)


class TrackerEventLog:
 """One stable, sparse schema covering frames, transitions, and commands."""
 def __init__(self,path:Path,interface_version:str,capacity:int)->None:
  self.interface_version=interface_version
  self._log=_AsyncCsvLog(path,TRACKER_EVENT_FIELDS,capacity)
 def record(self,row:dict[str,object])->None:
  row=dict(row);row.setdefault('interface_version',self.interface_version)
  self._log.record(row)
 @property
 def dropped(self)->int:return self._log.dropped
 def close(self)->None:self._log.close()
