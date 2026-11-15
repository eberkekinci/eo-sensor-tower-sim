"""Bootstrap Webots system Python into this checkout's editable environment."""
from __future__ import annotations
import importlib.util
import importlib.metadata
import json
from urllib.parse import urlparse, unquote
from pathlib import Path
import site
import re
import sys

def add_project_venv_site_packages(project_root: Path) -> None:
    """Process editable .pth files and prioritize compatible project dependencies."""
    root = Path(project_root).resolve()
    version = f"python{sys.version_info.major}.{sys.version_info.minor}"
    cfg = root / ".venv/pyvenv.cfg"
    match = re.search(r"(?m)^version\s*=\s*(\d+)\.(\d+)", cfg.read_text()) if cfg.is_file() else None
    if match is None or tuple(map(int, match.groups())) != sys.version_info[:2]:
        raise RuntimeError(f"Missing compatible project .venv for {version} under {root}. "
                           "Create it with this Python version and run .venv/bin/python -m pip install -e .")
    candidates = (root / ".venv/lib" / version / "site-packages",
                  root / ".venv/Lib/site-packages")
    directory = next((p for p in candidates if p.is_dir()), None)
    if directory is None:
        raise RuntimeError(f"Missing compatible project .venv for {version} under {root}. "
                           "Create it with this Python version and run .venv/bin/python -m pip install -e .")
    site.addsitedir(str(directory))
    # addsitedir evaluates editable .pth files, but normally appends dependencies
    # after system packages. The common exact project pins must take priority.
    sys.path.remove(str(directory))
    sys.path.insert(0, str(directory))
    spec = importlib.util.find_spec("eo_runtime")
    expected = root / "src/eo_runtime/__init__.py"
    if spec is None or spec.origin is None or Path(spec.origin).resolve() != expected:
        raise RuntimeError(f"Missing or wrong editable EO install for {root}. "
                           "Run .venv/bin/python -m pip install -e . in this checkout.")

def check_python_dependencies(project_root: Path) -> None:
    """Check this editable distribution and the single common exact-pin authority."""
    try:
        distribution = importlib.metadata.distribution("eo-sensor-tower-sim")
        direct = json.loads(distribution.read_text("direct_url.json") or "{}")
        source = Path(unquote(urlparse(direct.get("url", "")).path)).resolve()
        if not direct.get("dir_info", {}).get("editable") or source != project_root.resolve():
            raise ValueError("editable source points elsewhere")
    except (importlib.metadata.PackageNotFoundError, ValueError, TypeError) as error:
        raise RuntimeError("Missing or wrong editable EO install. Run .venv/bin/python -m pip install -e . "
                           f"from {project_root}.") from error
    for line in (project_root / "requirements.txt").read_text().splitlines():
        pin = line.split("#", 1)[0].strip()
        if not pin:
            continue
        name, expected = pin.split("==")
        try:
            actual = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            actual = "missing"
        if actual != expected:
            raise RuntimeError(f"Python dependency {name}=={expected} required; found {actual}. "
                               "Run .venv/bin/python -m pip install -e .")
    try:
        __import__("yaml")
        __import__("numpy")
    except (ImportError, OSError) as error:
        raise RuntimeError(f"Python dependency cannot load: {error}. "
                           "Repair .venv with .venv/bin/python -m pip install -e .") from error

def bootstrap_project(project_root: Path) -> None:
    try:
        if sys.version_info < (3, 12):
            raise RuntimeError("Python 3.12 or newer is required; use the same Python minor version as Webots controllers.")
        add_project_venv_site_packages(project_root)
        check_python_dependencies(project_root)
        from eo_runtime.paths import set_project_root
        set_project_root(project_root)
    except (RuntimeError, OSError, ValueError) as error:
        raise SystemExit(f"Setup error: {error}") from error
