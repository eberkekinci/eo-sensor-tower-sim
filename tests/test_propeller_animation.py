"""Deterministic visual phase and graphics-only scope of the Mavic variant."""
import hashlib
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from world_fixtures import BUILTIN_WORLD_NAMES
ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)
from eo_scenarios.propeller_animation import load_propeller_animation, ROTORS, PropellerAnimation
from eo_scenarios.animated_mavic import SOURCE_URL, SOURCE_SHA256, transform


class AnimationTest(unittest.TestCase):
    def test_phase_is_absolute_and_opposite_between_neighbors(self):
        cfg = load_propeller_animation(ROOT)
        for t in (0., .008, .04, 1000.):
            rotations = [cfg.rotation(t, sign) for *_, sign in ROTORS]
            self.assertEqual(rotations[0][3], -rotations[1][3])
            self.assertAlmostEqual(math.sin(rotations[1][3]), math.sin(cfg.visual_speed_rad_s*t), places=10)
            self.assertEqual(cfg.rotation(t, 1), cfg.rotation(t, 1))
        self.assertNotEqual(cfg.rotation(.04, 1), cfg.rotation(0., 1))

    def test_disabled_graphics_phase_is_zero(self):
        from dataclasses import replace
        cfg = replace(load_propeller_animation(ROOT),enabled=False)
        self.assertEqual(cfg.rotation(123.4,-1),[0.,0.,1.,0.])

    def test_bad_config_fails_actionably(self):
        for bad in ({'enabled':1,'visual_speed_rad_s':18},
                    {'enabled':True,'visual_speed_rad_s':float('nan')},
                    {'enabled':True,'visual_speed_rad_s':-18},
                    {'enabled':True,'visual_speed_rad_s':18,'extra':1}):
            with tempfile.TemporaryDirectory() as folder:
                root=Path(folder);(root/'config').mkdir()
                (root/'config/propeller_animation.json').write_text(json.dumps(bad))
                with self.assertRaises(ValueError): load_propeller_animation(root)

    def test_missing_graphics_field_fails_startup(self):
        from types import SimpleNamespace
        node=SimpleNamespace(getField=lambda _:None)
        with self.assertRaisesRegex(RuntimeError,'rearLeftBladeRotation'):
            PropellerAnimation(load_propeller_animation(ROOT),[('drone',node)])

    def test_variant_changes_only_graphics_wrappers_and_asset_origins(self):
        # Reverse exactly the wrappers: every physical/device/appearance byte
        # must then match the immutable upstream source checksum.
        variant=(ROOT/'protos/generated/AnimatedMavic.proto').read_text()
        original=variant.replace('PROTO AnimatedMavic [','PROTO Mavic2Pro [')
        for field, graphics_def, _, _ in ROTORS:
            original=original.replace(f'  field SFRotation {field} 0 0 1 0\n','',1)
            start=original.index(f'\n          DEF {graphics_def} Pose {{\n')
            body=start+len(f'\n          DEF {graphics_def} Pose {{\n            rotation IS {field}\n            children [')
            close=original.index('\n            ]\n          }\n        ',body)
            original=original[:start]+original[body:close]+original[close+len('\n            ]\n          }\n        '):]
        original='\n'.join(line for line in original.split('\n') if not line.startswith(('# Graphics-only','# Upstream:','# Upstream SHA-256:','# Only slow-helix')))
        base='https://raw.githubusercontent.com/cyberbotics/webots/R2025a/'
        original=original.replace('"'+base+'projects/robots/dji/mavic/protos/Mavic2Pro/','"Mavic2Pro/')
        original=original.replace('"'+base,'"webots://')
        self.assertEqual(hashlib.sha256(original.encode()).hexdigest(),SOURCE_SHA256)
        self.assertEqual(transform(original),variant)

    def test_release_world_uses_animated_variant(self):
        expected = {"moving_cars.wbt": 1, "multi_drone.wbt": 3, "single_drone.wbt": 1}
        self.assertEqual(set(expected), set(BUILTIN_WORLD_NAMES))
        for name in BUILTIN_WORLD_NAMES:
            text = (ROOT / "worlds" / name).read_text()
            self.assertEqual(text.count(' AnimatedMavic {'), expected[name])

if __name__=='__main__':unittest.main()
