"""Webots release identity: the official release named in config/simulation.yaml."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import re
from typing import Any, Mapping

import yaml

RELEASE_PATTERN = r"R\d{4}[a-z]"


def release_name(value: Any, field: str) -> str:
    if not isinstance(value, str) or re.fullmatch(RELEASE_PATTERN, value) is None:
        raise ValueError(f"{field} must be a Webots release name such as R2027a.")
    return value


def installed_release(home: Path) -> str:
    """The release an installation declares in resources/version.txt."""
    return release_name((home / "resources/version.txt").read_text(encoding="utf-8").strip(),
                        "Installed Webots resources/version.txt")


@dataclass(frozen=True)
class BuildPolicy:
    release_family: str


def load_build_policy(root: Path) -> BuildPolicy:
    build = yaml.safe_load((root / "config/simulation.yaml").read_text(encoding="utf-8"))["simulation"]["simulator_build"]
    if build.get("policy") != "release" or build.get("channel") != "official":
        raise ValueError("config/simulation.yaml: select the official release build policy.")
    return BuildPolicy(release_name(build.get("release_family"), "simulator_build.release_family"))


def compatible_run(identity: Mapping[str, Any], policy: BuildPolicy) -> bool:
    """A recorded run is eligible when it ran on the configured release."""
    return identity.get("webots_release_family") == policy.release_family
