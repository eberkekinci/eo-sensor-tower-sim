"""Analyse a --debug-tracking run against truth: python scripts/analyze_tracking.py RUN_DIR."""
from pathlib import Path
import sys
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers"))
from runtime_deps import bootstrap_project
bootstrap_project(ROOT)
from eo_cli.analyze_tracking import main
if __name__ == "__main__":
    raise SystemExit(main())
