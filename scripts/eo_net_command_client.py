"""Compatibility entry point; implementation: eo_cli.eo_net_command_client."""
from pathlib import Path
import sys
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers"))
from runtime_deps import bootstrap_project
bootstrap_project(ROOT)
from eo_cli.eo_net_command_client import main

if __name__ == "__main__":
    raise SystemExit(main())
