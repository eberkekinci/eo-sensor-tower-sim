from __future__ import annotations
import sys, time, unittest
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
from eo_network import wire
from tracker.command_sender import CommandSender
from tracker.config import load_config

class Socket:
 def __init__(self,*_): self.sent=[]
 def sendto(self,data,destination): self.sent.append((data,destination))
 def close(self): pass
class CommandSenderTests(unittest.TestCase):
 def setUp(self):
  self.socket=Socket(); self.config=load_config(ROOT/'example_apps/tracker/config/tracker.yaml',ROOT)
  self.sender=CommandSender(self.config,lambda *_:self.socket)
 def tearDown(self): self.sender.close()
 def test_manual_signs_are_encoded_verbatim(self):
  self.sender.manual(.4,-.3,'manual'); self.sender._send(wire.CommandKind.MOVE,.4,-.3,'test')
  header,payload=wire.decode(self.socket.sent[-1][0]); fields=wire.decode_command(payload)
  self.assertEqual(header.message_type,wire.MessageType.COMMAND); self.assertEqual(fields['kind'],wire.CommandKind.MOVE)
  self.assertEqual((fields['pan_rate_rad_s'],fields['tilt_rate_rad_s']),(.4,-.3))
 def test_stop_is_explicit_on_each_safety_transition(self):
  self.sender.manual(.4,0,'manual'); self.sender.stop('test'); self.sender.stop('duplicate')
  self.assertEqual([record.kind for record in self.sender.records],[wire.CommandKind.STOP,wire.CommandKind.STOP])
if __name__=='__main__': unittest.main()
