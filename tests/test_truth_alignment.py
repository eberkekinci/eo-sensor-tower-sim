"""check_truth_alignment: detection and the per-offset analysis on synthetic data."""
import csv
import math
import random
import tempfile
import unittest
from pathlib import Path

import numpy as np

from eo_debug import TRUTH_POSE_ROW_OFFSET_STEPS, TRUTH_TARGET_ROW_OFFSET_STEPS
from eo_debug.ground_truth import truth_layout
from tools.validation import check_truth_alignment as cta

STEP = cta.STEP_S
IDENTITY = [1., 0., 0., 0., 1., 0., 0., 0., 1.]


def sky(blob_at=None):
    """Sky gradient, a static dark 'mountain' block and an optional small target."""
    image = np.tile(np.linspace(70, 95, 512)[:, None], (1, 640))
    image[300:420, 400:640] = 50.
    if blob_at is not None:
        u, v = blob_at
        image[v - 2:v + 2, u - 3:u + 3] = 20.
    return image.astype(np.uint8)


class Detection(unittest.TestCase):
    def test_moving_target_is_found_and_static_terrain_is_not(self):
        background = cta.Background(period_s=0.5, samples=9, minimum=5)
        for i in range(9):
            background.offer(i * 0.5, sky((100 + 40 * i, 120)))
        found = cta.detect(sky((331, 201)), background.median)
        self.assertIsNotNone(found)
        u, v, pixels, _ = found
        self.assertAlmostEqual(u, 330.5, places=6)   # 6x4 block covers 328..333, 199..202
        self.assertAlmostEqual(v, 200.5, places=6)
        self.assertEqual(pixels, 24)
        self.assertIsNone(cta.detect(sky(), background.median))

    def test_background_waits_for_enough_samples_and_resets(self):
        background = cta.Background(period_s=0.5, samples=9, minimum=5)
        for i in range(4):
            background.offer(i * 0.5, sky())
        self.assertIsNone(background.median)
        background.offer(2.0, sky())
        self.assertIsNotNone(background.median)
        background.reset()
        self.assertIsNone(background.median)


def rz(angle):
    c, s = math.cos(angle), math.sin(angle)
    return [c, -s, 0., s, c, 0., 0., 0., 1.]


def synthetic_run(directory, target_offset, head_offset, seed=5):
    """Truth, tower steps and camera-1 detections with known row offsets."""
    run = directory / "run"
    (run / "operator/tracking_debug").mkdir(parents=True)
    fields, _ = truth_layout(["vehicle", "sensor_head"], [cta.MEMBER], [], [])
    steps_count = round(66 / STEP)

    def pan_at(k):  # pan sweep 61..65 s, still elsewhere
        t = k * STEP
        return 0.2 * math.sin(2 * math.pi * (t - 61) / 2) if 61 <= t <= 65 else 0.

    def target_at(k):
        t = k * STEP
        y, vy = 10 * math.sin(0.4 * t), 4 * math.cos(0.4 * t)
        return (24., y, 8.), (90. if vy >= 0 else -90.), abs(vy)

    with (run / "ground_truth.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle, lineterminator="\n")
        writer.writerow(fields)
        for k in range(steps_count):
            position, yaw, speed = target_at(k)
            writer.writerow([k * STEP, 0., 0., 0., *IDENTITY, 0., 0., 0.9, *rz(pan_at(k)),
                             *position, yaw, 0., 0., speed, math.hypot(*position)])
    with (run / "operator/tracking_debug/steps.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle, lineterminator="\n")
        writer.writerow(["sim_time_s", "pan_rad", "tilt_rad", "measured_pan_rate_rad_s",
                         "measured_tilt_rate_rad_s"])
        for k in range(steps_count):
            encoder = pan_at(k + head_offset)  # truth row k + head_offset matches step k
            rate = (pan_at(k + head_offset) - pan_at(k + head_offset - 1)) / STEP
            writer.writerow([k * STEP, encoder, 0., rate, 0.])

    truth, matrix, vector = cta.load_truth(run)
    mount = cta.camera_mount(1)
    fov = math.radians(70)
    rng = random.Random(seed)
    with (directory / "detections.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle, lineterminator="\n")
        writer.writerow(cta.DETECTION_FIELDS)
        for k in range(round(1 / STEP), round(21 / STEP), 5):
            u, v = cta.project(truth[k + target_offset], matrix, vector, mount, fov)
            bias = 0.7 if float(truth[k]["single_target_yaw_deg"]) > 0 else -0.5
            writer.writerow([1, k // 5, round(k * STEP * 1e9), fov, u + bias + rng.gauss(0, .2),
                             v + 0.3 + rng.gauss(0, .2), 12, 300.])


class Analysis(unittest.TestCase):
    def test_recovers_known_offsets_despite_a_heading_dependent_bias(self):
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            synthetic_run(directory, target_offset=-1, head_offset=0)
            report = cta.analyse(directory)
        camera = report["cameras"]["1"]
        self.assertEqual(camera["best_offset"], -1)
        self.assertAlmostEqual(camera["continuous_offset_steps"], -1, delta=0.3)
        # One bias for all headings would be fooled by the heading-dependent bias.
        offsets = camera["offsets"]
        self.assertLess(offsets["-1"]["rms_after_heading_bias_px"],
                        offsets["0"]["rms_after_heading_bias_px"])
        self.assertEqual(report["head_vs_encoder"]["best_offset"], 0)
        self.assertEqual(report["cameras"]["3"]["note"], "too few detections")
        self.assertTrue(report["rule"]["consistent"])
        self.assertEqual(report["rule"]["matches_recorded_rule"],
                         (TRUTH_TARGET_ROW_OFFSET_STEPS, TRUTH_POSE_ROW_OFFSET_STEPS) == (-1, 0))

    def test_detects_a_different_offset(self):
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            synthetic_run(directory, target_offset=1, head_offset=1)
            report = cta.analyse(directory)
        self.assertEqual(report["cameras"]["1"]["best_offset"], 1)
        self.assertEqual(report["head_vs_encoder"]["best_offset"], 1)
        self.assertFalse(report["rule"]["matches_recorded_rule"])


if __name__ == "__main__":
    unittest.main()
