from __future__ import annotations
import sys, unittest
from pathlib import Path
import numpy as np
try:
 import cv2
except ModuleNotFoundError:
 raise unittest.SkipTest("Optional tracker extra is not installed")
from tracker.opencv_tracker import OpenCvTracker, TrackingBox, TrackerBoxError
class OpenCvTrackerTests(unittest.TestCase):
 def test_csrt_and_kcf_initialize_and_update(self):
  image=np.zeros((128,128,3),np.uint8); image[40:72,40:72]=255
  for algorithm in ('csrt','kcf'):
   tracker=OpenCvTracker(algorithm,16,.95); tracker.initialize(image,TrackingBox(40.0,40.0,32.0,32.0)); self.assertIsNotNone(tracker.update(image))
 def test_invalid_box_is_rejected(self):
  with self.assertRaises(TrackerBoxError): OpenCvTracker('csrt',16,.95).initialize(np.zeros((64,64,3),np.uint8),TrackingBox(0,0,4,4))
if __name__=='__main__': unittest.main()
