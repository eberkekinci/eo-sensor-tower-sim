"""Oracle tracker: truth reassembly, the timing rule, measurements, clears and faults (offline)."""
from __future__ import annotations

import math
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)
import numpy as np

from eo_debug.analysis.truth import FrameTree, camera_mounts
from eo_network import protocol as proto
from eo_network.protocols.eot1 import Eot1TelemetryProtocol
from eo_runtime.geometry import load_tower_geometry
from eo_tracking.measurement import Eom2Codec, decode as decode_measurement
from oracle_tracker.faults import parse_faults
from oracle_tracker.oracle import Oracle

STEP_S = 0.008
WIDTH, HEIGHT, FOV = 640, 512, math.radians(70.0)
GEOMETRY = load_tower_geometry(ROOT)
MOUNT = camera_mounts(FrameTree.from_frames(GEOMETRY.frames))[1]
HEAD_ROTATION = np.eye(3)


def head_pose(step: int) -> tuple[np.ndarray, np.ndarray]:
    """The sensor head turns about z at 0.2 rad/s: the camera rotates independently of the target."""
    yaw = 0.2 * step * STEP_S
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([0.1, 0.0, 0.6]), np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def target_position(step: int, offset_y: float = 0.0) -> np.ndarray:
    return np.array([30.0, 2.0 + offset_y + 3.0 * step * STEP_S, 4.0])


def quaternion(r: np.ndarray) -> tuple[float, float, float, float]:
    from eo_debug.truth_stream import matrix_quaternion
    return matrix_quaternion(tuple(r.ravel()))


class Harness:
    def __init__(self, faults=(), seed: int = 1, target_offset=lambda step: 0.0, second_target: bool = False):
        self.sent: list[bytes] = []
        self.now = 0.0
        self.oracle = Oracle(camera_id=1, target_id=None if not second_target else "drone_a",
                             faults=parse_faults(list(faults)), seed=seed, step_s=STEP_S,
                             encode=Eom2Codec.encode, send=self.sent.append, clock=lambda: self.now)
        self.protocol = Eot1TelemetryProtocol()
        self.target_offset = target_offset
        self.second_target = second_target
        self.oracle.handle_geometry(GEOMETRY)

    def truth(self, step: int) -> None:
        position, rotation = head_pose(step)
        names = ["drone_a", "drone_b"] if self.second_target else ["single_target"]
        targets = []
        for index, name in enumerate(names):
            p = target_position(step, self.target_offset(step) + 1.5 * index)
            targets.append(proto.SceneTargetValues(name, "fleet", tuple(p), (0.0, 0.0, 0.0), (0.0, 3.0, 0.0),
                                                   (0.0, 0.0, 0.1), (0.2, 0.2, 0.1)))
        values = proto.SceneTruthValues(None, proto.WorldPoseValues(tuple(position), quaternion(rotation)),
                                        tuple(targets))
        record = proto.TelemetryRecord(proto.KIND_SCENE_TRUTH, "scene_truth", step, round(step * STEP_S * 1e9), 0,
                                       values)
        for datagram in self.protocol.encode(record):
            self.oracle.handle_truth(self.protocol.decode(datagram.payload, "scene_truth"))

    def frame(self, frame_seq: int, step: int) -> None:
        values = proto.CameraMetadataValues(1, "cam1_rgb", False, WIDTH, HEIGHT, FOV, 1, 96)
        self.oracle.handle_metadata(proto.TelemetryRecord(proto.KIND_CAMERA_METADATA, "cam1_rgb", frame_seq,
                                                          round(step * STEP_S * 1e9), 0, values))

    def run(self, steps: int, frame_every: int = 5) -> list:
        for step in range(steps):
            self.truth(step)
            if step and step % frame_every == 0:
                self.frame(step // frame_every, step)
            self.oracle.poll()
            self.now += STEP_S
        return [decode_measurement(d) for d in self.sent]


def expected_bearing(step: int, offset: float = 0.0) -> tuple[float, float]:
    """The timing rule by hand: target from row k-1 (fleet), camera from row k."""
    position, rotation = head_pose(step)
    camera_r = rotation @ MOUNT.rotation
    origin = position + rotation @ MOUNT.translation
    d = camera_r.T @ (target_position(step - 1, offset) + np.array([0.0, 0.0, 0.1]) - origin)
    return math.atan2(-d[1], d[0]), math.atan2(-d[2], d[0])


class OracleTests(unittest.TestCase):
    def test_honest_measurements_follow_the_timing_rule(self):
        measurements = Harness().run(60)
        self.assertEqual(len(measurements), 11)
        for m in measurements:
            step = round(m.sim_time_ns / 1e9 / STEP_S)
            ax, ay = expected_bearing(step)
            self.assertTrue(m.tracking_valid and m.gyro_enabled)
            self.assertEqual((m.camera_id, m.frame_seq, m.horizontal_fov_rad), (1, step // 5, FOV))
            self.assertAlmostEqual(m.position_error_x, math.degrees(ax), places=9)
            self.assertAlmostEqual(m.position_error_y, math.degrees(ay), places=9)
        self.assertEqual([m.seq for m in measurements], list(range(1, 12)))
        self.assertFalse(measurements[0].feedforward_valid)       # no previous frame yet

    def test_feedforward_is_the_los_rate_without_camera_rotation(self):
        measurements = Harness().run(60)
        m = measurements[5]
        step = round(m.sim_time_ns / 1e9 / STEP_S)
        position, rotation = head_pose(step)
        camera_r = rotation @ MOUNT.rotation
        origin_now = position + rotation @ MOUNT.translation
        before_position, before_rotation = head_pose(step - 5)
        origin_before = before_position + before_rotation @ MOUNT.translation
        centre = np.array([0.0, 0.0, 0.1])
        d1 = camera_r.T @ (target_position(step - 1) + centre - origin_now)
        d0 = camera_r.T @ (target_position(step - 6) + centre - origin_before)    # today's axes: rotation removed
        rate = [math.degrees(math.atan2(-d[1], d[0]) - math.atan2(-e[1], e[0])) / (5 * STEP_S)
                for d, e in ((d1, d0),)][0]
        self.assertTrue(m.feedforward_valid)
        self.assertAlmostEqual(m.speed_feedforward_x, rate, places=9)

    def test_clears_once_when_the_target_leaves_the_image_and_reacquires(self):
        # The target is 60 m sideways (outside the 70 deg FOV) in truth rows 25..37. Frames
        # show fleet row k-1: the frame at step 25 still sees it, those at 30 and 35 do not.
        harness = Harness(target_offset=lambda step: 60.0 if 25 <= step < 38 else 0.0)
        measurements = harness.run(60)
        valid = [m.tracking_valid for m in measurements]
        self.assertEqual(valid, [True, True, True, True, True, False, True, True, True, True])
        self.assertEqual(harness.oracle.stats.cleared, 1)
        self.assertEqual(harness.oracle.stats.out_of_image, 2)

    def test_frames_without_truth_are_skipped_after_the_wait(self):
        harness = Harness()
        harness.truth(0)
        harness.frame(2, 10)         # its truth rows 9 and 10 never arrive
        harness.now += 0.2
        harness.oracle.poll()
        self.assertEqual((harness.oracle.stats.truth_missing, len(harness.sent)), (1, 0))

    def test_default_target_is_the_only_fleet_target_and_unknown_targets_are_refused(self):
        harness = Harness()
        harness.truth(0)
        self.assertEqual(harness.oracle.target_id, "single_target")
        wrong = Oracle(camera_id=1, target_id="nope", faults=parse_faults([]), seed=1, step_s=STEP_S,
                       encode=Eom2Codec.encode, send=lambda d: None)
        with self.assertRaisesRegex(ValueError, "not a truth target"):
            wrong.handle_truth(Eot1TelemetryProtocol().decode(Eot1TelemetryProtocol().encode(
                proto.TelemetryRecord(proto.KIND_SCENE_TRUTH, "scene_truth", 0, 0, 0, proto.SceneTruthValues(
                    None, proto.WorldPoseValues((0, 0, 0), (0, 0, 0, 1)),
                    (proto.SceneTargetValues("a", "fleet", (1, 0, 0), (0, 0, 0), None, None, None),))))[0]
                .payload, "scene_truth"))



class FaultParsingTests(unittest.TestCase):
    def test_every_fault_parses_and_names_a_real_finding(self):
        from eo_debug.analysis.findings import ALL_IDS
        from oracle_tracker.faults import EXPECTED_FINDING, FAULT_NAMES
        samples = {"fov_deg": "52", "fov_scale": "0.8", "vertical_uses_height": "1", "bias_px": "8,-5",
                   "noise_px": "3", "flip": "x", "capture_shift_ms": "-24", "extra_latency_ms": "100",
                   "drop_fraction": "0.3", "ff_units": "rad", "ff_scale": "1.5", "ff_sign": "-1",
                   "ff_camera_rotation": "1", "switch_target_at_s": "12.5,drone_b"}
        self.assertEqual(set(samples), set(FAULT_NAMES))
        for name, value in samples.items():
            with self.subTest(fault=name):
                faults = parse_faults([f"{name}={value}"])
                self.assertEqual(faults.names, (name,))
                expected = EXPECTED_FINDING[name]
                self.assertTrue(expected is None or expected in ALL_IDS)
        f = parse_faults(["bias_px=8,-5", "flip=x,y", "switch_target_at_s=12.5,drone_b"])
        self.assertEqual((f.bias_px, f.flip, f.switch_target_at_s), ((8.0, -5.0), (True, True), (12.5, "drone_b")))

    def test_bad_faults_are_refused(self):
        from oracle_tracker.faults import FaultError
        for spec in (["nope=1"], ["fov_deg"], ["fov_deg=abc"], ["fov_deg=0"], ["noise_px=-1"], ["flip=z"],
                     ["drop_fraction=1.5"], ["ff_units=furlongs"], ["ff_sign=2"], ["bias_px=1"],
                     ["switch_target_at_s=5"], ["fov_deg=50", "fov_deg=60"], ["fov_deg=50", "fov_scale=0.8"],
                     ["fov_deg=nan"]):
            with self.subTest(spec=spec), self.assertRaises(FaultError):
                parse_faults(spec)


class FaultEffectTests(unittest.TestCase):
    """Each fault changes exactly what it says, through the oracle (same truth, same frames)."""

    @staticmethod
    def pair(*faults, **kwargs):
        honest = Harness(**kwargs).run(60)
        faulty = Harness(faults, **kwargs).run(60)
        return honest, faulty

    def test_geometry_faults_in_tan_space(self):
        f_true = WIDTH / (2 * math.tan(FOV / 2))
        honest, faulty = self.pair("fov_deg=52")
        f_used = WIDTH / (2 * math.tan(math.radians(52) / 2))
        for h, m in zip(honest, faulty):
            self.assertAlmostEqual(math.tan(math.radians(m.position_error_x)),
                                   math.tan(math.radians(h.position_error_x)) * f_true / f_used, places=12)
            self.assertEqual(m.horizontal_fov_rad, FOV)          # the claim stays honest
        honest, faulty = self.pair("fov_scale=0.5")
        ratio = math.tan(FOV / 4) / math.tan(FOV / 2)        # tan(used/2) / tan(actual/2)
        self.assertAlmostEqual(math.tan(math.radians(faulty[3].position_error_y)),
                               math.tan(math.radians(honest[3].position_error_y)) * ratio, places=12)
        honest, faulty = self.pair("vertical_uses_height=1")
        for h, m in zip(honest, faulty):
            self.assertAlmostEqual(m.position_error_x, h.position_error_x, places=12)
            self.assertAlmostEqual(math.tan(math.radians(m.position_error_y)),
                                   math.tan(math.radians(h.position_error_y)) * WIDTH / HEIGHT, places=12)
        honest, faulty = self.pair("bias_px=8,-5")
        for h, m in zip(honest, faulty):
            self.assertAlmostEqual(f_true * math.tan(math.radians(m.position_error_x)),
                                   f_true * math.tan(math.radians(h.position_error_x)) + 8.0, places=9)
            self.assertAlmostEqual(f_true * math.tan(math.radians(m.position_error_y)),
                                   f_true * math.tan(math.radians(h.position_error_y)) - 5.0, places=9)
        honest, faulty = self.pair("flip=x")
        for h, m in zip(honest, faulty):
            self.assertEqual((m.position_error_x, m.position_error_y), (-h.position_error_x, h.position_error_y))

    def test_noise_is_gaussian_and_seeded(self):
        from oracle_tracker.faults import reported_bearing
        rng = np.random.default_rng(4)
        faults = parse_faults(["noise_px=3"])
        f_true = WIDTH / (2 * math.tan(FOV / 2))
        u = [f_true * math.tan(math.radians(reported_bearing(faults, 0.0, 0.0, WIDTH, HEIGHT, FOV,
                                                              tuple(rng.standard_normal(2)))[0]))
             for _ in range(4000)]
        self.assertAlmostEqual(float(np.std(u)), 3.0, delta=0.15)
        a, b = Harness(["noise_px=3"], seed=7).run(60), Harness(["noise_px=3"], seed=7).run(60)
        self.assertEqual([m.position_error_x for m in a], [m.position_error_x for m in b])
        c = Harness(["noise_px=3"], seed=8).run(60)
        self.assertNotEqual([m.position_error_x for m in a], [m.position_error_x for m in c])

    def test_timing_faults(self):
        honest, shifted = self.pair("capture_shift_ms=-24")
        for h, m in zip(honest, shifted):
            self.assertEqual(m.sim_time_ns, h.sim_time_ns - 24_000_000)
            self.assertEqual((m.frame_seq, m.position_error_x), (h.frame_seq, h.position_error_x))
        late = Harness(["extra_latency_ms=100"])
        late.run(60)                       # 0.48 s of clock: frames up to 0.38 s are due
        due = len(late.sent)
        self.assertEqual(due, len(Harness().run(60)) - 2)    # the last two frames are still held
        late.now += 0.2
        late.oracle.poll()
        self.assertEqual(len(late.sent), due + 2)

    def test_drop_fraction_drops_about_p_and_is_seeded(self):
        harness = Harness(["drop_fraction=0.3"], seed=3)
        sent = harness.run(1250)
        stats = harness.oracle.stats
        valid = [m for m in sent if m.tracking_valid]
        self.assertGreater(stats.measurements, 100)
        self.assertEqual(stats.dropped + len(valid), stats.measurements)
        self.assertAlmostEqual(stats.dropped / stats.measurements, 0.3, delta=0.1)
        self.assertEqual([m.seq for m in sent], list(range(1, len(sent) + 1)))   # sequence has no holes
        again = Harness(["drop_fraction=0.3"], seed=3)
        again.run(1250)
        self.assertEqual(again.oracle.stats.dropped, stats.dropped)

    def test_feedforward_faults(self):
        honest = Harness().run(60)
        f_true = WIDTH / (2 * math.tan(FOV / 2))
        cases = {"ff_units=rad": lambda v, r: math.radians(v), "ff_units=px": lambda v, r: math.radians(v) * f_true,
                 "ff_scale=1.5": lambda v, r: 1.5 * v, "ff_sign=-1": lambda v, r: -v}
        for fault, expect in cases.items():
            faulty = Harness([fault]).run(60)
            with self.subTest(fault=fault):
                for h, m in zip(honest[1:], faulty[1:]):
                    self.assertTrue(m.feedforward_valid)
                    self.assertAlmostEqual(m.speed_feedforward_x, expect(h.speed_feedforward_x, None), places=9)
                    self.assertAlmostEqual(m.speed_feedforward_y, expect(h.speed_feedforward_y, None), places=9)
                    self.assertEqual(m.position_error_x, h.position_error_x)

    def test_camera_rotation_left_in_the_feedforward(self):
        harness = Harness(["ff_camera_rotation=1"])
        faulty = harness.run(60)
        honest = Harness().run(60)
        rows = [r for r in harness.oracle.log if r.get("ff_valid")]
        self.assertTrue(rows)
        for row, h, m in zip(rows, honest[1:], faulty[1:]):
            # The head turns left at 0.2 rad/s about z: a fixed point moves right in the image,
            # about +11.5 deg/s of apparent motion on x.
            self.assertGreater(row["rotation_x_deg_s"], 10.0)
            self.assertAlmostEqual(m.speed_feedforward_x, h.speed_feedforward_x + row["rotation_x_deg_s"], places=9)

    def test_target_switch(self):
        at = 0.25
        honest = Harness(second_target=True).run(60)
        switched = Harness([f"switch_target_at_s={at},drone_b"], second_target=True).run(60)
        for h, m in zip(honest, switched):
            if m.sim_time_ns / 1e9 < at:
                self.assertEqual(m.position_error_x, h.position_error_x)
            else:
                self.assertNotAlmostEqual(m.position_error_x, h.position_error_x, places=3)
        with self.assertRaisesRegex(ValueError, "not a truth target"):
            Harness(["switch_target_at_s=0.1,nobody"], second_target=True).run(60)

if __name__ == "__main__":
    unittest.main()
