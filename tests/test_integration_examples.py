"""Frame identity tests for the public complete-frame consumer."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "examples"))
from client_common import FrameJoin, wire


class FrameJoinTests(unittest.TestCase):
    def setUp(self):
        self.camera = SimpleNamespace(camera_id=1, ssrc=0x0E051001, monochrome=False)
        self.join = FrameJoin([self.camera], capacity=2)

    def meta(self, stamp, **changes):
        values = dict(camera_id=1, ssrc=self.camera.ssrc, payload_type=96,
                      width_px=640, height_px=512, pixel_code=1, active_fov_rad=1.)
        values.update(changes)
        return wire.Header(wire.MessageType.CAMERA_METADATA, 1, 40_000_000, stamp, 19), values

    def frame(self, stamp, complete=True):
        return SimpleNamespace(camera_id=1, rtp_timestamp=stamp, complete=complete)

    def test_wrap_and_opposite_arrival_orders_match_only_exact_identity(self):
        self.join.add_frame(self.frame(0xFFFFFE00))
        self.join.add_metadata(*self.meta(0xFFFFFE00))
        first = list(self.join.take())
        self.assertEqual(first[0][1].rtp_timestamp, 0xFFFFFE00)
        self.join.add_metadata(*self.meta(3096))
        self.join.add_frame(self.frame(3097))
        self.assertEqual(list(self.join.take()), [])
        self.join.add_frame(self.frame(3096))
        self.assertEqual(list(self.join.take())[0][0].rtp_timestamp, 3096)

    def test_sidecar_identity_geometry_and_pixel_format_are_required(self):
        for changes in (dict(ssrc=1), dict(payload_type=97), dict(width_px=320),
                        dict(pixel_code=2), dict(active_fov_rad=float("nan"))):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.join.add_metadata(*self.meta(3600, **changes))
        self.assertEqual(len(self.join.metadata), 0)

    def test_lost_sidecar_does_not_become_nearest_or_unbounded(self):
        for stamp in (1, 2, 3):
            self.join.add_frame(self.frame(stamp))
        self.assertEqual(len(self.join.frames), 2)
        self.assertEqual(self.join.evicted, 1)
        self.join.add_metadata(*self.meta(1))
        self.assertEqual(list(self.join.take()), [])

    def test_incomplete_frame_is_never_consumed(self):
        self.join.add_metadata(*self.meta(3600))
        with self.assertRaises(ValueError):
            self.join.add_frame(self.frame(3600, complete=False))
        self.assertEqual(list(self.join.take()), [])


if __name__ == "__main__":
    unittest.main()
