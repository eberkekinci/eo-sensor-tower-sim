"""Operator station entry point: manual console and measurement tracker in one app."""
from pathlib import Path
import sys
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers"))
from runtime_deps import bootstrap_project
bootstrap_project(ROOT)
from eo_cli.run_operator_station import main
if __name__ == "__main__":
    raise SystemExit(main())
