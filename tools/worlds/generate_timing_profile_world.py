"""Compatibility entry point; implementation: eo_runtime.world_generation."""
from pathlib import Path
import sys
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "controllers"))
from runtime_deps import bootstrap_project
bootstrap_project(ROOT)
from eo_runtime.world_generation import main

if __name__ == "__main__":
    raise SystemExit(main())
