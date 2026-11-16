"""Bounded CSV writer: no file writes or waits on the simulation thread."""
import csv
import json
import queue
import threading
from pathlib import Path

class CsvLog:
    def __init__(self,path,fieldnames,root):
        cfg=json.loads((Path(root)/'config/runtime.json').read_text(encoding="utf-8"))
        capacity=cfg['logging_queue_capacity'];self.join_timeout=cfg['logging_join_timeout_s']
        if type(capacity) is not int or capacity<1 or not 0<self.join_timeout<=30:raise ValueError('Invalid runtime logging bounds')
        self.path=path;self.fieldnames=fieldnames;self.queue=queue.Queue(capacity)
        self.stop=threading.Event();self.error=None;self.dropped=0
        self.thread=threading.Thread(target=self._run,name='csv:'+path.name,daemon=False);self.thread.start()
    def writerow(self,row):
        if self.error:raise RuntimeError(f'CSV writer failed for {self.path}: {self.error}')
        try:self.queue.put_nowait(dict(row))
        except queue.Full:
            self.dropped+=1
    def _run(self):
        try:
            with self.path.open('w',newline='',encoding='utf-8') as handle:
                writer=csv.DictWriter(handle,fieldnames=self.fieldnames,lineterminator='\n');writer.writeheader()
                while not self.stop.is_set() or not self.queue.empty():
                    try:row=self.queue.get(timeout=.05)
                    except queue.Empty:continue
                    writer.writerow(row)
        except Exception as error:self.error=error
    def close(self):
        self.stop.set();self.thread.join(self.join_timeout)
        if self.thread.is_alive():raise RuntimeError(f'CSV writer did not stop: {self.path}')
        if self.error:raise RuntimeError(f'CSV writer failed for {self.path}: {self.error}')
        if self.dropped:raise RuntimeError(f'CSV log incomplete: {self.path}, dropped {self.dropped} rows')
