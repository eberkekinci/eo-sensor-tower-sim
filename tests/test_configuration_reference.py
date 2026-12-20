"""Catch missing ownership rows or stale defaults in the public settings audit."""
import json
from pathlib import Path
import unittest
import yaml

ROOT=Path(__file__).resolve().parents[1]

def leaves(value,path=""):
    if isinstance(value,dict):
        for key,item in value.items(): yield from leaves(item, f"{path}.{key}" if path else key)
    elif isinstance(value,list) and value and isinstance(value[0],dict):
        for i,item in enumerate(value): yield from leaves(item,f"{path}[{i}]")
    else: yield path,value

class ConfigurationReferenceTests(unittest.TestCase):
    def test_shipped_settings_have_exact_default_and_ownership_row(self):
        doc=(ROOT/"docs/reference/configuration.md").read_text(encoding="utf-8")
        # Deliberately named shipped configs: independent local scenes remain valid.
        names=("assets.json", "towers.yaml","network.yaml","operator.json","pipeline.yaml",
            "propeller_animation.json","runtime.json","sensors.yaml","simulation.yaml",
            "timing_profiles.yaml","tracking_control.json","controllers/pid.json","controllers/example_proportional.json",
            "scenarios/single_drone.yaml", "scenarios/dual_drone.yaml",
            "scenarios/multi_drone.yaml","scenarios/moving_cars.yaml")
        for path in [*(ROOT/"config"/name for name in names),ROOT/"example_apps/tracker/config/tracker.yaml"]:
            title="### "+path.relative_to(ROOT).as_posix()+"\n"
            self.assertIn(title,doc)
            section=doc.split(title,1)[1].split("\n##",1)[0]
            for key,value in leaves(yaml.safe_load(path.read_text(encoding="utf-8"))):
                with self.subTest(file=path.relative_to(ROOT).as_posix(),key=key):
                    default=json.dumps(value,ensure_ascii=False,separators=(",",":"))
                    row=next((line for line in section.splitlines() if line.startswith(f"| `{key}` |")),"")
                    self.assertIn(f"`{default}`",row)
                    self.assertEqual(len(row.split("|")),7)

if __name__ == "__main__": unittest.main()
