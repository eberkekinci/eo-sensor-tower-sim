"""Compatibility entry point for tools/validation/probe_moving_cars_control.py."""
from pathlib import Path
import runpy
if __name__ == "__main__":
    runpy.run_path(str(Path(__file__).resolve().parents[1] / "tools/validation/probe_moving_cars_control.py"), run_name="__main__")
