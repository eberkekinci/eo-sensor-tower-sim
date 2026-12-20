#!/usr/bin/env python3
"""Verify an eligible system Webots build and prepare local generated assets."""
from pathlib import Path
import argparse
import hashlib
import json
import re
import shutil
import subprocess
import sys
import urllib.error
import urllib.request

from eo_runtime import host
from eo_runtime.paths import project_root
ROOT = project_root()
from eo_acquisition.config_loader import load_tower_acquisitions
from eo_runtime.build_policy import (
    BuildPolicy, ancestry_receipt, commit_hash, compatible_run, installed_commit, load_build_policy,
)
from eo_scenarios.animated_mavic import SOURCE_URL, SOURCE_SHA256, transform

LOCAL = ROOT / ".local/runtime.json"


def configured_build() -> BuildPolicy:
    return load_build_policy(ROOT)


def verify_webots(home: Path) -> dict:
    """Inspect actual installed identity without network access or pinning it."""
    home = Path(home).expanduser().resolve()
    identity = home / "resources/commit.txt"
    executable = host.webots_executable(home)
    if not executable.is_file() or not identity.is_file():
        raise ValueError(f"Missing Webots under {home}; see docs/getting-started/runtime-compatibility.md.")
    if host.is_windows():
        # The Windows installer does not put Webots on PATH; launch the
        # verified executable by absolute path instead.
        command = str(executable)
    else:
        command = shutil.which("webots")
        if command is None or Path(command).resolve() != executable.resolve():
            raise ValueError(f"The system webots command must resolve to {executable}; found {command!r}.")
    commit = installed_commit(home)
    result = subprocess.run([command, "--version"], capture_output=True, text=True, check=True, timeout=15)
    version = (result.stdout + "\n" + result.stderr).strip()
    match = re.search(r"Webots version:\s+(R\d{4}[a-z])(?=\s|$)", version)
    policy = configured_build()
    if match is None or match.group(1) != policy.release_family:
        raise ValueError(f"System webots --version must report {policy.release_family}: {version}")
    printed_commits = re.findall(r"\b[0-9a-f]{40}\b", version)
    if printed_commits and commit not in printed_commits:
        raise ValueError(f"webots --version commit disagrees with {identity}: {version}")
    return {"webots_home": str(home), "webots_command": command, "commit": commit,
            "release_family": match.group(1), "version": version,
            "installation_sha256": {path.relative_to(home).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
                                    for path in host.webots_fingerprint_files(home) if path.is_file()}}


def verify_ancestry(commit: str, policy: BuildPolicy, source: Path | None = None) -> dict:
    """Check inclusion of the floor once, using local Git or upstream metadata."""
    commit_hash(commit, "Installed Webots commit")
    if commit == policy.minimum_commit:
        return ancestry_receipt(policy, commit, "identity")
    if source is not None:
        source = Path(source).expanduser().resolve()
        try:
            result = subprocess.run(
                ["git", "-C", str(source), "merge-base", policy.minimum_commit, commit],
                check=True, capture_output=True, text=True,
            )
        except subprocess.CalledProcessError as error:
            raise ValueError("Cannot verify ancestry from this Webots source checkout; it must contain both commits.") from error
        if result.stdout.strip() != policy.minimum_commit:
            raise ValueError(f"Webots {commit} does not contain minimum commit {policy.minimum_commit}.")
        return ancestry_receipt(policy, commit, "local_git")
    url = (f"https://api.github.com/repos/{policy.repository}/compare/"
           f"{policy.minimum_commit}...{commit}?per_page=1")
    request = urllib.request.Request(url, headers={"Accept": "application/vnd.github+json",
                                                 "User-Agent": "eo-sensor-tower-sim"})
    try:
        with urllib.request.urlopen(request, timeout=20) as response:
            comparison = json.load(response)
    except (OSError, ValueError) as error:
        raise ValueError("Cannot verify Webots commit ancestry with upstream. Retry setup with network access "
                         "or pass --webots-source /path/to/webots-git for offline verification.") from error
    if not isinstance(comparison, dict):
        raise ValueError("Upstream commit comparison must be a JSON object.")
    base = comparison.get("base_commit")
    merge_base = comparison.get("merge_base_commit")
    if (comparison.get("status") != "ahead" or not isinstance(base, dict)
            or not isinstance(merge_base, dict)
            or base.get("sha") != policy.minimum_commit
            or merge_base.get("sha") != policy.minimum_commit):
        raise ValueError(f"Webots {commit} does not descend from minimum commit {policy.minimum_commit} "
                         f"(upstream status: {comparison.get('status', 'missing')}).")
    receipt = ancestry_receipt(policy, commit, "github_compare")
    receipt["source_url"] = url
    return receipt


def read_local() -> dict:
    if not LOCAL.is_file():
        raise ValueError(f"Run python scripts/configure.py --webots-home {example_home()} first.")
    saved = json.loads(LOCAL.read_text(encoding="utf-8"))
    if not isinstance(saved, dict) or not isinstance(saved.get("webots_home"), str):
        raise ValueError(f"Malformed .local/runtime.json; rerun python scripts/configure.py --webots-home {example_home()}.")
    actual = verify_webots(saved["webots_home"])
    if saved.get("commit") != actual["commit"]:
        raise ValueError("Installed Webots changed since setup; rerun python scripts/configure.py.")
    if actual.get("installation_sha256") and saved.get("installation_sha256") != actual["installation_sha256"]:
        raise ValueError("Installed Webots files changed or setup receipt predates identity fingerprints; "
                         f"rerun python scripts/configure.py --webots-home {example_home()}.")
    policy = configured_build()
    receipt = (ancestry_receipt(policy, actual["commit"], "identity")
               if actual["commit"] == policy.minimum_commit else saved.get("compatibility"))
    identity = {"webots_commit": actual["commit"], "webots_release_family": actual["release_family"],
                "webots_compatibility": receipt}
    if not compatible_run(identity, policy):
        raise ValueError("Local Webots compatibility evidence is missing or stale; rerun python scripts/configure.py.")
    return {**actual, "compatibility": receipt}


def example_home() -> str:
    """A typical installation folder for this OS, for hint messages."""
    return r"C:\Program Files\Webots" if host.is_windows() else "/usr/local/webots"


def find_webots_home() -> Path:
    """First-setup default: WEBOTS_HOME or a standard installation folder."""
    for candidate in host.default_webots_homes():
        if host.webots_executable(candidate).is_file():
            return candidate
    raise ValueError(f"Specify --webots-home {example_home()} on first setup "
                     "(no Webots found via WEBOTS_HOME or the standard installation folder).")


def prepare_assets():
    cached = host.webots_cache_dir()/hashlib.sha1(SOURCE_URL.encode()).hexdigest()
    local = ROOT/'.local/assets/Mavic2Pro.proto'
    data = local.read_bytes() if local.is_file() else cached.read_bytes() if cached.is_file() else urllib.request.urlopen(SOURCE_URL, timeout=30).read()
    if hashlib.sha256(data).hexdigest() != SOURCE_SHA256:
        raise ValueError('Mavic source digest differs from the approved asset. Refusing to generate it.')
    local.parent.mkdir(parents=True, exist_ok=True); local.write_bytes(data)
    output = ROOT/'protos/generated/AnimatedMavic.proto'
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(transform(data.decode('utf-8')), encoding='utf-8')
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--webots-home', type=Path,
                        help='Webots installation folder (first setup default: WEBOTS_HOME or the standard location).')
    parser.add_argument('--webots-source', type=Path, help='Optional Webots Git checkout for offline ancestry verification.')
    parser.add_argument('--check', action='store_true', help='Check cached compatibility offline without changing it.')
    args = parser.parse_args()
    try:
        config = next(iter(load_tower_acquisitions(ROOT).values()))  # vehicle-wide step: first tower
        if args.check:
            data = read_local()
            if not (ROOT/'protos/generated/AnimatedMavic.proto').is_file():
                raise ValueError('Generated Mavic asset is missing; rerun configure without --check.')
        else:
            home = args.webots_home
            if home is None:
                home = (Path(json.loads(LOCAL.read_text(encoding='utf-8'))['webots_home'])
                        if LOCAL.is_file() else find_webots_home())
            data = verify_webots(home)
            data['compatibility'] = verify_ancestry(data['commit'], configured_build(), args.webots_source)
            prepare_assets()
            LOCAL.parent.mkdir(parents=True, exist_ok=True)
            LOCAL.write_text(json.dumps(data, indent=2)+'\n', encoding='utf-8')
        print(f"Configuration OK: system Webots {data['commit']} contains minimum "
              f"{configured_build().minimum_commit}; {config.basic_time_step_ms} ms baseline.")
    except (ValueError, OSError, KeyError, TypeError, subprocess.SubprocessError) as error:
        parser.exit(2, str(error)+'\n')


if __name__ == '__main__':
    main()
