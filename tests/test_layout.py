"""Vehicle layout: tower types, towers and the camera catalog."""
import copy
import sys
import unittest
from pathlib import Path
from unittest import mock

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from eo_acquisition import layout as lay  # noqa: E402
from eo_acquisition.layout import LayoutError, build_layout, merge_overrides  # noqa: E402


def shipped():
    """The shipped towers.yaml and the camera catalog part of sensors.yaml."""
    towers = yaml.safe_load((ROOT / "config/towers.yaml").read_text(encoding="utf-8"))
    sensors = yaml.safe_load((ROOT / "config/sensors.yaml").read_text(encoding="utf-8"))
    cameras = {name: {"id": section.get("id", index), **section}
               for index, (name, section) in enumerate(sensors["cameras"].items(), start=1)}
    return towers, {"cameras": cameras, "imus": {"vehicle_imu": sensors["imus"]["vehicle_imu"]}}


class LayoutTest(unittest.TestCase):
    def setUp(self):
        self.towers, self.sensors = shipped()
        self.tower = self.towers["towers"]["tower_a"]

    def refused(self, fragment, towers=None, sensors=None):
        with self.assertRaises(LayoutError) as caught:
            build_layout(towers or self.towers, sensors or self.sensors)
        self.assertIn(fragment, str(caught.exception))
        return str(caught.exception)

    def test_default_layout(self):
        layout = build_layout(self.towers, self.sensors)
        tower = layout.only_tower()
        self.assertEqual((tower.name, tower.type_name, tower.port_block), ("tower_a", "standard", 0))
        self.assertEqual((tower.device_prefix, tower.frame_prefix), ("", ""))
        self.assertEqual(tower.cameras, ("cam1", "cam2", "cam3"))
        self.assertEqual(tower.mount, lay.Mount("vehicle", (0.0, 0.0, 0.28), (0.0, 0.0, 1.0, 0.0)))
        self.assertEqual({name: spec.camera_id for name, spec in layout.cameras.items()},
                         {"cam1": 1, "cam2": 2, "cam3": 3})

    def test_legacy_documents_have_the_old_shapes(self):
        sensors, gimbal = build_layout(self.towers, self.sensors).legacy_documents()
        self.assertEqual(sorted(sensors), ["cameras", "imus", "lrf", "position_sensors"])
        self.assertNotIn("id", sensors["cameras"]["cam1"])
        self.assertEqual(gimbal["gimbal"]["tower"]["vehicle_to_tower_base_translation_m"], [0.0, 0.0, 0.28])
        self.assertEqual(gimbal["gimbal"]["motors"]["pan_motor"]["max_velocity_rad_s"], 2.0944)

    def test_a_tower_may_carry_fewer_cameras(self):
        for cameras in (["cam3"], ["cam1", "cam2"], ["cam2"]):
            with self.subTest(cameras=cameras):
                self.tower["cameras"] = cameras
                layout = build_layout(self.towers, self.sensors)
                sensors, _ = layout.legacy_documents()
                self.assertEqual(list(sensors["cameras"]), cameras)
                self.assertEqual(layout.placed_cameras(), tuple(cameras))

    def test_camera_count_and_membership(self):
        for cameras, fragment in (([], "one to 3"), (["cam1", "cam2", "cam3", "cam1"], "one to 3"),
                                  (["cam9"], "not in the camera catalog"), ("cam1", "one to 3")):
            with self.subTest(cameras=cameras):
                self.tower["cameras"] = cameras
                self.refused(fragment)

    def test_copied_towers_get_prefixes_and_blocks(self):
        self.towers["towers"]["tower_b"] = dict(copy.deepcopy(self.tower), cameras=["cam3"], port_block=1)
        self.tower["cameras"] = ["cam1", "cam2"]
        layout = build_layout(self.towers, self.sensors)
        self.assertEqual([(t.name, t.port_block, t.device_prefix, t.frame_prefix) for t in layout.towers],
                         [("tower_a", 0, "", ""), ("tower_b", 1, "tower_b/", "tower_b/")])
        self.assertEqual(layout.placed_cameras(), ("cam1", "cam2", "cam3"))
        with self.assertRaisesRegex(LayoutError, "exactly one tower, found 2"):
            layout.only_tower()

    def test_more_than_three_towers_are_refused(self):
        for name, block in (("tower_b", 1), ("tower_c", 2), ("tower_d", 3)):
            self.towers["towers"][name] = dict(copy.deepcopy(self.tower), cameras=["cam3"], port_block=block)
        self.refused("lists 4 towers; at most 3")

    def test_mount_parent_is_the_vehicle_or_an_earlier_towers_frame(self):
        for parent in ("tower_a/pan", "tower_a", "tower_a/tower_base", "tower_z/sensor_head"):
            self.tower["mount"]["parent"] = parent      # tower_a is the first tower: nothing before it
            self.refused("must be 'vehicle' or '<tower>/tower_base'")

    def add(self, name: str, parent: str, cameras: list[str], block: int) -> None:
        self.towers["towers"][name] = dict(copy.deepcopy(self.tower), cameras=cameras, port_block=block)
        self.towers["towers"][name]["mount"]["parent"] = parent

    def test_stacked_mounts_name_their_parent_frame(self):
        self.tower["cameras"] = ["cam1"]
        self.add("tower_b", "tower_a/tower_base", ["cam3"], 1)
        self.add("tower_c", "tower_b/sensor_head", ["cam2"], 2)
        layout = build_layout(self.towers, self.sensors)
        self.assertEqual([layout.mount_frame(t) for t in layout.towers],
                         ["vehicle", "tower_base", "tower_b/sensor_head"])
        self.assertEqual([t.mount.rides for t in layout.towers], [False, False, True])
        self.assertEqual([getattr(layout.parent_tower(t), "name", None) for t in layout.towers],
                         [None, "tower_a", "tower_b"])

    def test_a_riding_tower_carries_nothing_and_a_head_carries_one(self):
        self.tower["cameras"] = ["cam1"]
        self.add("tower_b", "tower_a/sensor_head", ["cam3"], 1)
        self.add("tower_c", "tower_b/tower_base", ["cam2"], 2)
        self.refused("rides another tower's sensor head; a riding tower cannot carry another tower")
        self.towers["towers"]["tower_c"]["mount"]["parent"] = "tower_a/sensor_head"
        self.refused("'tower_a/sensor_head', which already carries a tower")
        self.towers["towers"]["tower_c"]["mount"]["parent"] = "tower_a/tower_base"
        build_layout(self.towers, self.sensors)

    def test_mount_shape(self):
        self.tower["mount"]["translation_m"] = [0.0, 0.0]
        self.refused("translation_m must be a list of 3")
        self.tower["mount"]["translation_m"] = [0.0, 0.0, 0.28]
        del self.tower["mount"]["parent"]
        self.refused("must have exactly the keys")

    def test_first_tower_uses_port_block_zero(self):
        self.tower["port_block"] = 1
        self.refused("must be 0 for the first tower")

    def test_two_towers_rules_when_allowed(self):
        """The multi-tower rules, checked with the one-tower limit lifted."""
        with mock.patch.object(lay, "MAX_TOWERS", 2):
            second = dict(copy.deepcopy(self.tower), cameras=["cam3"], port_block=1)
            self.towers["towers"]["tower_b"] = second
            self.refused("already carries")                       # cam3 on both
            self.tower["cameras"] = ["cam1", "cam2"]
            second["port_block"] = 0
            self.refused("already tower 'tower_a''s block")
            second["port_block"] = 1
            layout = build_layout(self.towers, self.sensors)
            self.assertEqual(layout.towers[1].device_prefix, "tower_b/")
            self.assertEqual(layout.placed_cameras(), ("cam1", "cam2", "cam3"))

    def test_catalog_ids(self):
        self.sensors["cameras"]["cam2"]["id"] = 1
        self.refused("already camera 'cam1''s id")
        self.sensors["cameras"]["cam2"]["id"] = 4
        self.refused("must be one of [1, 2, 3]")

    def test_every_camera_may_change_fov(self):
        cameras = build_layout(self.towers, self.sensors).cameras
        self.assertTrue(all(spec.section["fov_commandable"] for spec in cameras.values()))

    def test_overrides_merge_over_the_type(self):
        self.tower["overrides"] = {"motors": {"pan_motor": {"max_velocity_rad_s": 3.0}},
                                   "limits": {"tilt": {"min_deg": -45}}}
        resolved = build_layout(self.towers, self.sensors).only_tower().resolved
        self.assertEqual(resolved["motors"]["pan_motor"]["max_velocity_rad_s"], 3.0)
        self.assertEqual(resolved["motors"]["pan_motor"]["max_torque_nm"], 20.0)
        self.assertEqual(resolved["limits"]["tilt"], {"min_deg": -45, "max_deg": 60})
        self.assertEqual(self.towers["tower_types"]["standard"]["motors"]["pan_motor"]["max_velocity_rad_s"],
                         2.0944, "the type itself must not change")

    def test_override_lists_replace(self):
        merged = merge_overrides({"a": [1, 2, 3], "b": {"c": 1}}, {"a": [4]}, "x")
        self.assertEqual(merged, {"a": [4], "b": {"c": 1}})

    def test_unknown_or_mistyped_overrides_are_refused(self):
        self.tower["overrides"] = {"motors": {"pan_motr": {}}}
        self.refused("towers.tower_a.overrides.motors.pan_motr is not a key")
        self.tower["overrides"] = {"limits": {"pan": 5}}
        self.refused("must be a mapping")
        self.tower["overrides"] = {"damping": {"pan_damping": {"x": 1}}}
        self.refused("replaces a value with a mapping")

    def test_camera_mount_override(self):
        self.tower["overrides"] = {"camera_mounts": {"cam2": {"translation_m": [0.1, 0.05, 0.0],
                                                              "rotation_axis_angle": [0, 0, 1, 0.0]}}}
        sensors, _ = build_layout(self.towers, self.sensors).legacy_documents()
        self.assertEqual(sensors["cameras"]["cam2"]["mount"]["translation_m"], [0.1, 0.05, 0.0])
        self.assertEqual(sensors["cameras"]["cam1"]["mount"]["translation_m"], [0.105, 0.0, 0.03])
        self.tower["cameras"] = ["cam1"]
        self.refused("does not carry")

    def test_tower_type_sections(self):
        del self.towers["tower_types"]["standard"]["center"]
        self.refused("missing ['center']")

    def test_unknown_tower_key_and_type(self):
        self.tower["colour"] = "red"
        self.refused("may have 'overrides'")
        del self.tower["colour"]
        self.tower["type"] = "heavy"
        self.refused("'heavy' is not a tower type")


if __name__ == "__main__":
    unittest.main()
