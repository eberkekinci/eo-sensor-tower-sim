#!/usr/bin/env python3
"""Create a reproducible source archive from the reviewed release allowlist."""
from __future__ import annotations

import argparse
import gzip
import hashlib
import io
import json
from pathlib import Path, PurePosixPath
import re
import subprocess
import tarfile

# Direct maintainer entry point uses this checkout's editable install.
import sys
_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_ROOT / "controllers"))
from runtime_deps import bootstrap_project
bootstrap_project(_ROOT)
from eo_runtime.paths import project_root
ROOT = project_root()
FORBIDDEN = re.compile(
    r"(^|/)(results|outputs|__pycache__|\.git|\.local|\.venv|\.vscode|build)(/|$)|"
    r"\.(csv|npz|log|sdp|pid|pyc)$|release_repository_start_prompt|handoff|"
    r"(^|/)(SESSION_PROMPTS|AGENTS_SESSION)\b|"
    r"^docs/(moving_cars_(?:plan|audit|milestone\d+)|system_webots_transition)\.md$",
    re.IGNORECASE,
)


def source_paths(root: Path) -> list[Path]:
    """Validate tracked and non-ignored new source files without staging them."""
    entries = [line.strip() for line in (root / "release_allowlist.txt").read_text(encoding="utf-8").splitlines()
               if line.strip() and not line.lstrip().startswith("#")]
    for entry in entries:
        path = PurePosixPath(entry)
        if path.is_absolute() or ".." in path.parts or str(path) == ".":
            raise ValueError(f"Unsafe allowlist entry: {entry!r}")
    # Never accidentally enumerate an ancestor repository for an unpacked tree.
    try:
        top = subprocess.run(["git", "rev-parse", "--show-toplevel"], cwd=root,
                             check=True, capture_output=True, text=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError) as error:
        raise ValueError("Reviewed-source export requires a Git checkout at the source root. "
                         "Normal archive setup/tests need no Git; see docs/contributing/source-packaging.md.") from error
    if Path(top).resolve() != root.resolve():
        raise ValueError("Reviewed-source export requires its own Git checkout at the source root; "
                         "refusing to enumerate an ancestor repository.")
    result = subprocess.run(
        ["git", "ls-files", "--cached", "--others", "--exclude-standard", "-z"],
        cwd=root, check=True, capture_output=True, text=True,
    )
    paths = []
    for name in sorted(set(result.stdout.split("\0")) - {""}):
        path = root / name
        if not path.exists() and not path.is_symlink():
            continue  # A tracked file deliberately removed from the working tree.
        relative = PurePosixPath(name)
        if relative.is_absolute() or ".." in relative.parts:
            raise ValueError(f"Unsafe source path: {name!r}")
        if not any(name == entry or (entry.endswith("/") and name.startswith(entry))
                   for entry in entries):
            raise ValueError(f"Source path is outside release_allowlist.txt: {name}")
        if FORBIDDEN.search(name):
            raise ValueError(f"Local artifact or development journal in release source: {name}")
        if path.is_symlink() or not path.is_file():
            raise ValueError(f"Release source must be a regular file: {name}")
        paths.append(path)
    if not paths:
        raise ValueError("No release source files found.")
    return paths


def index_modes(root: Path) -> dict[str, int]:
    """Archive modes from the Git index, so Windows and Linux exports match.

    Windows has no executable bit; the index records the reviewed 100644/100755
    mode on every OS. Untracked (new) files are absent and fall back to the
    filesystem bit, which is always 0644 on Windows.
    """
    result = subprocess.run(["git", "ls-files", "--stage", "-z"], cwd=root,
                            check=True, capture_output=True, text=True)
    modes = {}
    for record in result.stdout.split("\0"):
        if record:
            meta, name = record.split("\t", 1)
            modes[name] = 0o755 if meta.split()[0] == "100755" else 0o644
    return modes


def write_archive(root: Path, output: Path, prefix: str = "eo-sensor-tower-sim") -> dict:
    """Write sorted, normalized tar/gzip data and its SHA-256 inventory."""
    if re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9._-]*", prefix) is None:
        raise ValueError("Archive prefix must be one simple directory name.")
    paths = source_paths(root)
    output = output.resolve()
    if output.exists() or output.with_suffix(output.suffix + ".json").exists():
        raise FileExistsError(f"Refusing to overwrite release output: {output}")
    if any(output == path.resolve() for path in paths):
        raise ValueError("Archive output cannot replace a source file.")
    output.parent.mkdir(parents=True, exist_ok=True)
    modes = index_modes(root)
    inventory = []
    with output.open("xb") as raw:
        with gzip.GzipFile(filename="", fileobj=raw, mode="wb", mtime=0) as compressed:
            with tarfile.open(fileobj=compressed, mode="w|", format=tarfile.PAX_FORMAT) as archive:
                for path in paths:
                    data = path.read_bytes()
                    name = path.relative_to(root).as_posix()
                    mode = modes.get(name, 0o755 if path.stat().st_mode & 0o111 else 0o644)
                    info = tarfile.TarInfo(f"{prefix}/{name}")
                    info.size, info.mode, info.mtime = len(data), mode, 0
                    info.uid = info.gid = 0
                    info.uname = info.gname = ""
                    archive.addfile(info, io.BytesIO(data))
                    inventory.append({"path": name, "bytes": len(data), "mode": oct(mode),
                                      "sha256": hashlib.sha256(data).hexdigest()})
    report = {"archive": output.name, "prefix": prefix, "file_count": len(inventory),
              "archive_sha256": hashlib.sha256(output.read_bytes()).hexdigest(),
              "files": inventory}
    output.with_suffix(output.suffix + ".json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--output", type=Path, help="New .tar.gz output path.")
    action.add_argument("--check", action="store_true", help="Validate reviewed export source without creating an archive.")
    parser.add_argument("--prefix", default="eo-sensor-tower-sim")
    args = parser.parse_args()
    try:
        if args.check:
            print(f"Reviewed export source OK: {len(source_paths(ROOT))} files.")
            return
        result = write_archive(ROOT, args.output, args.prefix)
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        parser.exit(2, str(error) + "\n")
    print(f"Packaged {result['file_count']} files: {args.output}")
    print(f"SHA-256: {result['archive_sha256']}")


if __name__ == "__main__":
    main()
