"""Oracle tracker entry point: perfect measurements from the debug truth stream (see --help)."""
from pathlib import Path
import sys
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers"))
from runtime_deps import bootstrap_project
bootstrap_project(ROOT)
from eo_cli.run_oracle_tracker import main
if __name__ == "__main__":
    raise SystemExit(main())
