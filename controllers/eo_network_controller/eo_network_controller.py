"""Webots entry point; executable name and controller arguments are stable."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
# Also preserves project-local custom codecs under controllers/.
sys.path.insert(0, str(ROOT / "controllers"))
from runtime_deps import bootstrap_project
bootstrap_project(ROOT)
from eo_runtime.controllers.network import SensorNetworkController

if __name__ == "__main__":
    SensorNetworkController().run()
