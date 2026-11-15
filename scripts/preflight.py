"""Check prerequisites for one operation without starting it."""
from pathlib import Path
import sys
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers"))
from runtime_deps import bootstrap_project
bootstrap_project(ROOT)
from eo_cli.preflight import main
if __name__ == "__main__":
    raise SystemExit(main())
