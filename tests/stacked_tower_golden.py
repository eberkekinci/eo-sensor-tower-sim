"""Golden snapshot of the stacked-tower example layout (tests/data/stacked_tower_layout.yaml).

The dual golden's record (tests/dual_tower_golden.py) for the stacked example,
plus the bracket the launcher draws under the stacked tower in every shipped
world. Recorded in configurable-towers session 07b.

Regenerate only on purpose, with owner approval:
    EO_REGENERATE_GOLDENS=1 .venv/bin/python tests/stacked_tower_golden.py
"""
from __future__ import annotations

import json
import os
import sys
from pathlib import Path
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parent))
from dual_tower_golden import ROOT, snapshot as layout_snapshot  # noqa: E402

GOLDEN = ROOT / "tests/data/stacked_tower_golden.json"
LAYOUT = ROOT / "tests/data/stacked_tower_layout.yaml"


def snapshot() -> dict[str, Any]:
    return layout_snapshot(LAYOUT, brackets=True)


def main() -> int:
    if os.environ.get("EO_REGENERATE_GOLDENS") != "1":
        print("Refusing to overwrite the goldens; set EO_REGENERATE_GOLDENS=1 to regenerate.")
        return 2
    GOLDEN.write_text(json.dumps(snapshot(), allow_nan=False, indent=1, sort_keys=True) + "\n", encoding="utf-8")
    print(f"wrote {GOLDEN}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
