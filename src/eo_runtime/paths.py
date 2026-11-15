"""Explicit checkout context, supplied by executable entry points.

Installed code never infers assets/configuration from its location or caller CWD.
Reusable functions accepting a root may be used without setting this context.
"""
from pathlib import Path

_root: Path | None = None

def set_project_root(root: Path) -> None:
    global _root
    candidate = Path(root).expanduser().resolve()
    if not (candidate / "config/simulation.yaml").is_file():
        raise ValueError(f"Not an EO project root: {candidate}")
    if _root is not None and _root != candidate:
        raise ValueError(f"Conflicting EO project roots: {_root} and {candidate}")
    _root = candidate

def project_root() -> Path:
    if _root is None:
        raise RuntimeError("Use a project entry point, or call eo_runtime.paths.set_project_root(root) first.")
    return _root

def resolve_resource(path: str | Path, root: Path | None = None) -> Path:
    candidate = Path(path).expanduser()
    return candidate if candidate.is_absolute() else (root or project_root()) / candidate
