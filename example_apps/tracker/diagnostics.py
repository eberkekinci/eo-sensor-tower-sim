"""Bounded asynchronous CSV writer shared by the example clients."""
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
