"""Check declared Webots PROTO dependencies before a scene is started.

Walk project-local EXTERNPROTO references, then check each declared remote PROTO
in Webots' URL-keyed cache or for HTTP availability. This does not download into
the cache, inspect remote PROTO bodies, or validate meshes/textures or VRML syntax.
"""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import re
from typing import Any, Iterable
import urllib.error
import urllib.parse
import urllib.request

from eo_runtime.host import venv_python_hint, webots_cache_dir


@dataclass(frozen=True)
class AssetConfig:
    network_timeout_s: float


def load_asset_config(root: Path) -> AssetConfig:
    path = root / "config/assets.json"
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise ValueError(f"Cannot read asset-check configuration {path}: {error}") from error
    if not isinstance(raw, dict) or set(raw) != {"schema_version", "network_timeout_s"}:
        raise ValueError(f"{path}: expected only schema_version and network_timeout_s.")
    if type(raw["schema_version"]) is not int or raw["schema_version"] != 1:
        raise ValueError(f"{path}: schema_version must be 1.")
    timeout = raw["network_timeout_s"]
    if isinstance(timeout, bool) or not isinstance(timeout, (int, float)) or not math.isfinite(timeout) or not 0 < timeout <= 30:
        raise ValueError(f"{path}: network_timeout_s must be finite and in (0, 30].")
    return AssetConfig(float(timeout))


# Strings and comments are single tokens, so commented examples and string
# contents cannot accidentally become dependency declarations.
_TOKENS = re.compile(r'"(?:\\.|[^"\\])*"|\#[^\n]*|[A-Za-z_]\w*|[^\s]')


def _references(text: str, path: Path) -> list[str]:
    tokens = iter(match.group(0) for match in _TOKENS.finditer(text))
    result = []
    for token in tokens:
        if token != "EXTERNPROTO":
            continue
        next_token = next((value for value in tokens if not value.startswith("#")), None)
        if next_token is None or not next_token.startswith('"'):
            raise ValueError(f'{path}: EXTERNPROTO must be followed by a quoted URL.')
        try:
            reference = json.loads(next_token)
        except ValueError as error:
            raise ValueError(f"{path}: invalid EXTERNPROTO URL: {error}") from error
        if not reference:
            raise ValueError(f"{path}: EXTERNPROTO URL must not be empty.")
        result.append(reference)
    return result


_CONSEQUENCES = {
    "Floor": "the ground and its collision surface can be absent; the vehicle may fall",
    "Pioneer3at": "the vehicle, tower and its devices cannot load",
    "Mavic2Pro": "the aircraft cannot load",
    "AnimatedMavic": "the animated aircraft cannot load; rerun scripts/configure.py if it is missing",
    "EoSensorTower": "the sensor tower and its devices cannot load",
    "EoVehicleImu": "the vehicle IMU cannot load",
    "TexturedBackground": "the sky background can be absent",
    "TexturedBackgroundLight": "the expected scene lighting can be absent",
    "SandyGround": "the floor appearance can be absent",
}


def _consequence(reference: str) -> str:
    name = Path(urllib.parse.urlsplit(reference).path).stem
    return _CONSEQUENCES.get(name, "the corresponding PROTO node or appearance cannot load")


def _available(url: str, timeout_s: float) -> tuple[bool, str]:
    request = urllib.request.Request(url, method="HEAD")
    try:
        try:
            response = urllib.request.urlopen(request, timeout=timeout_s)
        except urllib.error.HTTPError as error:
            if error.code not in (405, 501):
                raise
            error.close()
            # Some servers do not implement HEAD. Close the response promptly;
            # do not download a full asset or write to Webots' cache.
            response = urllib.request.urlopen(
                urllib.request.Request(url, headers={"Range": "bytes=0-0"}), timeout=timeout_s)
        with response:
            return response.status in (200, 206), f"HTTP {response.status}"
    except (urllib.error.URLError, OSError) as error:
        return False, f"{type(error).__name__}: {error}"


def inspect_world_assets(
    root: Path,
    worlds: Iterable[Path],
    *,
    webots_home: Path | None = None,
    cache_dir: Path | None = None,
    allow_network: bool = True,
    timeout_s: float | None = None,
) -> dict[str, Any]:
    """Inspect selected worlds and their project-local PROTO dependencies.

    Cached PROTOs must have a Webots header. An invalid cache entry is reported
    without changing it; a successful HTTP check cannot repair that entry.
    """
    root = root.resolve()
    config = load_asset_config(root)
    timeout = config.network_timeout_s if timeout_s is None else timeout_s
    if isinstance(timeout, bool) or not isinstance(timeout, (int, float)) or not math.isfinite(timeout) or not 0 < timeout <= 30:
        raise ValueError("Asset network timeout must be finite and in (0, 30].")
    cache = (cache_dir or webots_cache_dir()).resolve()
    pending = [(Path(world).resolve(), "world") for world in worlds]
    if not pending:
        raise ValueError("Select at least one world to check.")
    visited: set[Path] = set()
    remote: dict[str, set[str]] = {}
    records: list[dict[str, Any]] = []

    def label(path: Path) -> str:
        try:
            return path.relative_to(root).as_posix()
        except ValueError:
            return str(path)

    while pending:
        path, source = pending.pop(0)
        if path in visited:
            continue
        visited.add(path)
        record: dict[str, Any] = dict(reference=label(path), source=source, kind="local")
        records.append(record)
        try:
            if not path.is_file():
                raise ValueError(f"Missing local file; {_consequence(str(path))}.")
            references = _references(path.read_text(encoding="utf-8"), path)
            record.update(ok=True, status="local")
        except (OSError, UnicodeError, ValueError) as error:
            record.update(ok=False, status="missing_or_invalid", detail=str(error))
            continue
        for reference in references:
            url, _ = urllib.parse.urldefrag(reference)
            parsed = urllib.parse.urlsplit(url)
            if parsed.scheme in ("https", "http"):
                remote.setdefault(url, set()).add(label(path))
            elif parsed.scheme == "webots":
                if webots_home is None:
                    records.append(dict(reference=reference, source=label(path), kind="local", ok=False,
                                        status="missing_or_invalid", detail="webots:// needs the selected Webots home; pass --webots-home."))
                else:
                    pending.append(((webots_home / parsed.netloc / parsed.path.lstrip("/")).resolve(), label(path)))
            elif parsed.scheme == "file" and parsed.netloc in ("", "localhost"):
                # url2pathname maps file:///C:/x to C:\x on Windows and is a plain unquote on POSIX.
                pending.append((Path(urllib.request.url2pathname(parsed.path)).resolve(), label(path)))
            elif not parsed.scheme:
                pending.append(((path.parent / urllib.parse.unquote(url)).resolve(), label(path)))
            else:
                records.append(dict(reference=reference, source=label(path), kind="local", ok=False,
                                    status="missing_or_invalid", detail=f"Unsupported EXTERNPROTO URL scheme: {parsed.scheme}."))

    for url, sources in sorted(remote.items()):
        cached = cache / hashlib.sha1(url.encode()).hexdigest()
        record = dict(reference=url, sources=sorted(sources), kind="remote", cache_path=str(cached))
        records.append(record)
        if cached.exists():
            try:
                with cached.open("rb") as handle:
                    valid = handle.read(256).lstrip(b"\xef\xbb\xbf \r\n\t").startswith(b"#VRML_SIM")
                if not valid:
                    raise ValueError("Cache entry has no Webots PROTO header.")
                record.update(ok=True, status="cached")
            except (OSError, ValueError) as error:
                record.update(ok=False, status="invalid_cache", detail=f"{error} Preserve/rename this entry before letting Webots download it again.")
        elif allow_network:
            available, detail = _available(url, float(timeout))
            record.update(ok=available, status="downloadable" if available else "unavailable", detail=detail)
        else:
            record.update(ok=False, status="not_cached", detail="Not cached; network checks disabled.")
        if not record["ok"]:
            record["consequence"] = _consequence(url)
    return dict(ok=all(record["ok"] for record in records), checked_local_files=len(visited),
                remote_dependencies=len(remote), network_allowed=allow_network,
                dependencies=records,
                scope="Declared EXTERNPROTOs in selected worlds and local PROTOs only; remote nested resources and VRML syntax are not validated.")


def require_world_assets(root: Path, worlds: Iterable[Path], *, webots_home: Path) -> dict[str, Any]:
    report = inspect_world_assets(root, worlds, webots_home=webots_home)
    if not report["ok"]:
        failures = []
        for item in report["dependencies"]:
            if not item["ok"]:
                failures.append(f"{item['reference']}: {item.get('detail', '')} {item.get('consequence', '')}")
        raise ValueError("World assets unavailable before launch:\n  " + "\n  ".join(failures)
                         + f"\nRun {venv_python_hint()} scripts/check_world_assets.py WORLD --no-network to inspect the cache. "
                         "Allow Webots to download the missing assets on a connected machine or provide its matching populated cache; see docs/how-to/check-world-assets.md.")
    return report
