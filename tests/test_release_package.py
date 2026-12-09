"""Git-independent public source contents and documentation-link checks."""
from __future__ import annotations

from pathlib import Path
import re
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]


class ReleasePackageTests(unittest.TestCase):
    def test_required_public_files_exist(self) -> None:
        required = (
            "README.md", "AGENTS.md", "CLAUDE.md", "LICENSE", "NOTICE",
            "CITATION.cff", "requirements.txt", "release_allowlist.txt",
            "docs/getting-started/installation.md", "docs/getting-started/runtime-compatibility.md", "docs/reference/configuration.md",
            "docs/concepts/architecture.md", "docs/how-to/select-and-customize-scenes.md", "docs/reference/requirements.md",
            "docs/tutorials/build-a-control-client.md", "docs/reference/protocols.md",
            "docs/how-to/custom-codecs.md", "docs/tutorials/create-a-world.md", "docs/reference/frames-and-units.md",
            "docs/contributing/validation.md", "docs/concepts/time-and-paced-output.md", "docs/reference/asset-provenance.md",
            "docs/how-to/troubleshoot.md", "docs/reference/known-limits.md", "docs/reference/licensing.md",
            "tools/release/package_release.py", "templates/new_world/world.wbt.in",
            "worlds/single_drone.wbt", "worlds/multi_drone.wbt", "worlds/moving_cars.wbt", "worlds/dual_drone.wbt",
        )
        self.assertEqual([name for name in required if not (ROOT / name).is_file()], [])

    def test_relative_markdown_links_resolve(self) -> None:
        missing = []
        pattern = re.compile(r"\[[^]]*\]\(([^)]+)\)")
        for document in ROOT.rglob("*.md"):
            if any(part in {".git", ".venv", "build", "outputs", ".local"}
                   for part in document.parts):
                continue
            for target in pattern.findall(document.read_text(encoding="utf-8")):
                target = target.split("#", 1)[0]
                if not target or "://" in target or target.startswith("mailto:"):
                    continue
                if not (document.parent / target).resolve().exists():
                    missing.append(f"{document.relative_to(ROOT)} -> {target}")
        self.assertEqual(missing, [])


if __name__ == "__main__":
    unittest.main()
