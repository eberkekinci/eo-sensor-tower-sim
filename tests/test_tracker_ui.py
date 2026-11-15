from __future__ import annotations
import unittest
from pathlib import Path
import sys
try:
 import cv2
except ModuleNotFoundError:
 raise unittest.SkipTest("Optional tracker extra is not installed")
from tracker.ui import acquisition_box
class AcquisitionBoxTests(unittest.TestCase):
 def test_centered_box(self): self.assertEqual(acquisition_box(640,512,96),(272,208,96,96))
 def test_box_is_limited_to_image(self): self.assertEqual(acquisition_box(64,32,96),(16,0,32,32))
if __name__=='__main__': unittest.main()
