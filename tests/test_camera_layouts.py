"""Every consumer follows the configured camera set: 1-3 cameras, colour and presets."""
from __future__ import annotations

import importlib.util
import math
import shutil
import sys
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root  # noqa: E402
set_project_root(ROOT)
sys.path.insert(0, str(ROOT / "example_apps"))

from eo_acquisition.config_loader import (ConfigError, load_acquisition_config,  # noqa: E402
                                          require_cameras)
from eo_gimbal_control.commands import FovCommand  # noqa: E402
from eo_gimbal_control.sources import KeyboardSource, ScriptedScenario  # noqa: E402
from eo_network.config import NetworkConfigError, load_network_config  # noqa: E402
from eo_pipeline.config import for_cameras, load_pipeline_config  # noqa: E402

STEP_S = 0.008


def layout_root(test: unittest.TestCase, cameras: list[str], catalog: dict | None = None,
                network: dict | None = None) -> Path:
    """A disposable copy of config/: the one tower carries `cameras`; `catalog` and
    `network` are merged into the camera catalog and the network video entries."""
    directory = Path(tempfile.mkdtemp())
    test.addCleanup(shutil.rmtree, directory)
    shutil.copytree(ROOT / "config", directory / "config")

    def edit(name, change):
        path = directory / "config" / name
        document = yaml.safe_load(path.read_text(encoding="utf-8"))
        change(document)
        path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")

    edit("towers.yaml", lambda d: d["towers"]["tower_a"].__setitem__("cameras", cameras))
    for camera, changes in (catalog or {}).items():
        edit("sensors.yaml", lambda d: d["cameras"][camera].update(changes))
    for camera, changes in (network or {}).items():
        edit("network.yaml", lambda d: d["network"]["outbound"]["video"][camera].update(changes))
    return directory


#: A catalog edit that keeps camera 3 at 8 deg for the whole run (the pre-EOT1 v2 default).
FIXED_CAM3 = {"cam3": {"fov_commandable": False, "fov_horizontal_deg": {"fixed": 8, "min": 5, "max": 10}}}


def fov_commands(commands) -> list[tuple[int, float]]:
    return [(c.camera_id, round(math.degrees(c.fov_rad), 6)) for c in commands
            if isinstance(c, FovCommand)]


def scenario_fov(acquisition) -> tuple[list, list]:
    """(the FOV-preset phase's commands, the invalid-command phase's FOV commands)."""
    scenario = ScriptedScenario(acquisition)
    presets, invalid = [], []
    for step in range(round(60.0 / STEP_S)):
        now = step * STEP_S
        commands = scenario.poll(now)
        if 44.0 <= now < 50.0:
            presets += fov_commands(commands)
        else:
            invalid += fov_commands(commands)
    return presets, invalid


class ScenarioTests(unittest.TestCase):
    def test_default_layout_steps_all_three_cameras(self):
        presets, invalid = scenario_fov(load_acquisition_config(ROOT))
        self.assertEqual({camera for camera, _ in presets}, {1, 2, 3})
        self.assertEqual([fov for camera, fov in presets if camera == 3][:3], [6.0, 8.0, 10.0])
        # No fixed or absent camera to refuse: unknown camera 9, not a preset (65),
        # above the envelope (95).
        self.assertEqual(invalid, [(9, 60.0), (1, 65.0), (1, 95.0)])

    def test_a_fixed_camera_three_is_the_fixed_request(self):
        presets, invalid = scenario_fov(load_acquisition_config(
            layout_root(self, ["cam1", "cam2", "cam3"], catalog=FIXED_CAM3)))
        self.assertEqual({camera for camera, _ in presets}, {1, 2})
        self.assertEqual(invalid, [(3, 8.0), (9, 60.0), (1, 65.0), (1, 95.0)])

    def test_two_wide_cameras_step_both_and_the_fixed_request_names_an_absent_camera(self):
        presets, invalid = scenario_fov(load_acquisition_config(layout_root(self, ["cam1", "cam2"])))
        self.assertEqual({camera for camera, _ in presets}, {1, 2})
        self.assertEqual(invalid[0], (3, 8.0))

    def test_the_narrow_camera_alone_steps_its_own_presets(self):
        presets, invalid = scenario_fov(load_acquisition_config(layout_root(self, ["cam3"])))
        self.assertEqual({camera for camera, _ in presets}, {3})
        # Absent camera 1 is the fixed target; camera 3's envelope (5-10 deg) shapes the rest.
        self.assertEqual(invalid, [(1, 8.0), (9, 6.0), (3, 7.0), (3, 15.0)])

    def test_a_fixed_narrow_camera_alone_never_steps(self):
        presets, invalid = scenario_fov(load_acquisition_config(
            layout_root(self, ["cam3"], catalog=FIXED_CAM3)))
        self.assertEqual(presets, [])
        self.assertEqual(invalid, [(3, 8.0), (9, 8.0), (3, 7.5), (3, 15.0)])

    def test_camera_two_alone_steps_only_camera_two(self):
        presets, invalid = scenario_fov(load_acquisition_config(layout_root(self, ["cam2"])))
        self.assertEqual({camera for camera, _ in presets}, {2})
        self.assertEqual(invalid, [(1, 8.0), (9, 30.0), (2, 35.0), (2, 60.0)])

    def test_new_presets_are_stepped_and_the_not_a_preset_request_avoids_them(self):
        root = layout_root(self, ["cam1", "cam2", "cam3"], catalog={"cam1": {"fov_horizontal_deg": {
            "presets": [45, 65, 85], "default": 65, "min": 40, "max": 90}}})
        presets, invalid = scenario_fov(load_acquisition_config(root))
        self.assertEqual([fov for camera, fov in presets if camera == 1][:3], [45.0, 65.0, 85.0])
        self.assertEqual(invalid[1:], [(1, 55.0), (1, 95.0)])

    def test_keyboard_digits_step_only_carried_commandable_cameras(self):
        class Keys:
            def __init__(self, keys): self.pending = [ord(k) for k in keys]
            def getKey(self): return self.pending.pop(0) if self.pending else -1

        def pressed(acquisition, key):
            return fov_commands(KeyboardSource(Keys(key), acquisition).poll(0.0))

        default = load_acquisition_config(ROOT)
        self.assertEqual(pressed(default, "1"), [(1, 70.0)])
        self.assertEqual(pressed(default, "3"), [(3, 8.0)])
        fixed = load_acquisition_config(layout_root(self, ["cam1", "cam2", "cam3"], catalog=FIXED_CAM3))
        self.assertEqual(pressed(fixed, "3"), [])
        only_two = load_acquisition_config(layout_root(self, ["cam2"]))
        self.assertEqual(pressed(only_two, "1"), [])
        self.assertEqual(pressed(only_two, "2"), [(2, 40.0)])


class ColourTests(unittest.TestCase):
    def test_wire_colour_follows_the_catalog_output(self):
        default = load_network_config(ROOT, load_acquisition_config(ROOT).cameras)
        self.assertEqual({n: v.source_format for n, v in default.video.items()},
                         {"cam1": "bgra8_color", "cam2": "bgra8_mono", "cam3": "bgra8_mono"})
        root = layout_root(self, ["cam1", "cam2", "cam3"], catalog={"cam2": {"output": "rgb"}})
        network = load_network_config(root, load_acquisition_config(root).cameras)
        self.assertEqual(network.video["cam2"].source_format, "bgra8_color")

    def test_a_source_format_that_contradicts_the_output_is_refused(self):
        root = layout_root(self, ["cam1", "cam2", "cam3"], catalog={"cam2": {"output": "rgb"}},
                           network={"cam2": {"source_format": "bgra8_mono"}})
        with self.assertRaises(NetworkConfigError) as raised:
            load_network_config(root, load_acquisition_config(root).cameras)
        self.assertIn("output 'rgb'", str(raised.exception))
        agreeing = layout_root(self, ["cam1"], network={"cam1": {"source_format": "bgra8_color"}})
        load_network_config(agreeing, load_acquisition_config(agreeing).cameras)

    def test_an_unknown_source_format_is_refused(self):
        root = layout_root(self, ["cam1"], network={"cam1": {"source_format": "yuv"}})
        with self.assertRaises(NetworkConfigError):
            load_network_config(root, load_acquisition_config(root).cameras)


class PipelineTests(unittest.TestCase):
    def test_only_carried_cameras_keep_a_queue(self):
        config = for_cameras(load_pipeline_config(ROOT), ["cam3"])
        self.assertNotIn("cam1", config.queues)
        self.assertNotIn("cam2", config.queues)
        self.assertIn("cam3", config.queues)
        self.assertIn("payload_imu", config.queues)


class RequireCamerasTests(unittest.TestCase):
    def test_a_script_needing_an_absent_camera_is_refused_with_the_carried_set(self):
        require_cameras(ROOT, ["cam1", "cam3"], "a script")
        with self.assertRaises(ConfigError) as raised:
            require_cameras(layout_root(self, ["cam1", "cam2"]), ["cam3"], "smoke.py")
        self.assertIn("smoke.py needs cam3", str(raised.exception))
        self.assertIn("carry cam1, cam2", str(raised.exception))


class TrackerConfigTests(unittest.TestCase):
    TRACKER = ROOT / "example_apps/tracker/config/tracker.yaml"

    def test_default_layout_keeps_three_cameras_and_camera_one_in_colour(self):
        from tracker.config import load_config
        config = load_config(self.TRACKER, ROOT)
        self.assertEqual([(c.camera_id, c.monochrome, c.fov_commandable) for c in config.cameras],
                         [(1, False, True), (2, True, True), (3, True, True)])
        self.assertEqual(config.metadata_ports, {1: 5601, 2: 5603, 3: 5605})

    def test_only_carried_cameras_and_an_rgb_camera_two(self):
        from tracker.config import load_config
        root = layout_root(self, ["cam1", "cam2"], catalog={"cam2": {"output": "rgb"}})
        config = load_config(self.TRACKER, root)
        self.assertEqual([(c.name, c.monochrome) for c in config.cameras],
                         [("cam1", False), ("cam2", False)])
        self.assertEqual(config.metadata_ports, {1: 5601, 2: 5603})

    def test_a_selected_camera_the_tower_does_not_carry_is_refused_by_name(self):
        from tracker.config import TrackerConfigError, load_config
        with self.assertRaises(TrackerConfigError) as raised:
            load_config(self.TRACKER, layout_root(self, ["cam3"]))
        self.assertIn("carries cameras [3] (cam3)", str(raised.exception))


class StationTests(unittest.TestCase):
    def station(self, cameras, fixed=(3,)):
        """A station on the cameras `cameras`; those in `fixed` keep one FOV."""
        from operator_station.station import Station
        from tracker.config import load_config
        config = load_config(ROOT / "example_apps/tracker/config/tracker.yaml", ROOT)
        config = replace(config, cameras=tuple(replace(c, fov_commandable=c.camera_id not in fixed)
                                               for c in config.cameras if c.camera_id in cameras),
                         selected_camera=min(cameras))
        console = SimpleNamespace(camera=1, requests=[], local_notice=None,
                                  send=lambda *args: console.requests.append(args))
        session = SimpleNamespace(clear=lambda reason: None, state="IDLE", reason=None)
        self.notes = []
        return Station(console, session, config, algorithm="csrt", gyro_enabled=True,
                       record=lambda row: None,
                       note=lambda level, text: self.notes.append(text)), console

    def test_an_absent_camera_cannot_be_selected(self):
        station, _ = self.station((1, 2))
        self.assertEqual(station._camera(3), "refused_absent_camera")
        self.assertEqual(station.selected, 1)
        self.assertIn("carries 1 (cam1), 2 (cam2)", self.notes[-1])

    def test_zoom_on_a_tower_without_zoomable_cameras_says_so(self):
        station, console = self.station((3,))
        self.assertEqual(station._zoom(1), "refused_fixed_fov")
        self.assertEqual(console.requests, [])
        self.assertIn("no camera on this tower can zoom", self.notes[-1])

    def test_zoom_names_the_zoomable_camera(self):
        station, _ = self.station((2, 3))
        station._camera(3)
        station._zoom(1)
        self.assertIn("zoom works on camera 2", self.notes[-1])
        self.assertEqual(station.console.camera, 2)

    def test_a_zoomable_camera_three_zooms(self):
        station, console = self.station((2, 3), fixed=())
        station._camera(3)
        self.assertEqual(station._zoom(1), "zoom_in")
        self.assertEqual(console.requests[-1], ("ZOOM", "3", "1"))


@unittest.skipIf(importlib.util.find_spec("cv2") is None, "Optional tracker extra is not installed")
class DecodeTests(unittest.TestCase):
    def test_colour_follows_the_frame_not_the_camera_id(self):
        from operator_station.symbology import to_bgr
        yuyv = np.zeros((2, 2, 2), np.uint8)
        yuyv[:, :, 0], yuyv[:, :, 1] = 120, 200       # strong chroma
        colour = to_bgr(SimpleNamespace(camera_id=2, monochrome=False, yuyv=yuyv))
        mono = to_bgr(SimpleNamespace(camera_id=1, monochrome=True, yuyv=yuyv))
        self.assertGreater(int(np.ptp(colour[0, 0])), 0)
        self.assertEqual(int(np.ptp(mono[0, 0])), 0)


if __name__ == "__main__":
    unittest.main()
