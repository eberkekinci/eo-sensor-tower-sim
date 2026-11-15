"""Bounded EOT1 camera metadata receiver, joined to video by RTP timestamp."""
from __future__ import annotations
import selectors, socket, sys, threading
from dataclasses import dataclass
from pathlib import Path
from eo_network import wire  # noqa: E402

@dataclass(frozen=True)
class CameraMetadata:
 camera_id:int; rtp_timestamp:int; sim_time_ns:int; sequence:int; horizontal_fov_rad:float

class MetadataReceiver:
 def __init__(self, endpoints: dict[int,tuple[str,int]], capacity:int=128) -> None:
  self._sockets=[]; self._selector=selectors.DefaultSelector(); self._frames:dict[tuple[int,int],CameraMetadata]={}; self._lock=threading.Lock(); self._stop=threading.Event(); self._capacity=capacity; self.misses=0
  for camera_id,(host,port) in endpoints.items():
   handle=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); handle.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,1<<20); handle.bind((host,port)); handle.setblocking(False); self._sockets.append((camera_id,handle)); self._selector.register(handle,selectors.EVENT_READ,camera_id)
  self._thread:threading.Thread|None=None
 def start(self)->None:
  self._thread=threading.Thread(target=self._run,name='tracker:metadata',daemon=True); self._thread.start()
 def _run(self)->None:
  while not self._stop.is_set():
   try: ready=self._selector.select(.1)
   except OSError:
    if self._stop.is_set(): return
    raise
   for key,_ in ready:
    expected,handle=key.data,key.fileobj
    try: data=handle.recv(1024)
    except BlockingIOError: continue
    except OSError:
     if self._stop.is_set(): return
     raise
    try:
     header,payload=wire.decode(data); value=wire.decode_camera_metadata(payload)
     if header.message_type is not wire.MessageType.CAMERA_METADATA or value['camera_id']!=expected: continue
     item=CameraMetadata(expected,header.rtp_timestamp,header.sim_time_ns,header.seq,value['active_fov_rad'])
     with self._lock:
      if len(self._frames)>=self._capacity: self._frames.pop(next(iter(self._frames)))
      self._frames[(expected,header.rtp_timestamp)]=item
    except wire.WireError: continue
 def get(self,camera_id:int,rtp_timestamp:int)->CameraMetadata|None:
  with self._lock: value=self._frames.pop((camera_id,rtp_timestamp),None)
  if value is None: self.misses+=1
  return value
 def close(self)->None:
  self._stop.set()
  if self._thread:self._thread.join(.3)
  for _,handle in self._sockets: handle.close()
  self._selector.close()
