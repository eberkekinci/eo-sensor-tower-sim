"""Minimum-ancestor Webots compatibility, separate from measured validation."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import re
from typing import Any, Mapping

import yaml


def commit_hash(value: Any, field: str) -> str:
    if not isinstance(value, str) or re.fullmatch(r"[0-9a-f]{40}", value) is None:
        raise ValueError(f"{field} must be a full 40-digit lowercase Git commit hash.")
    return value


def installed_commit(home: Path) -> str:
    return commit_hash((home / "resources/commit.txt").read_text(encoding="utf-8").strip(), "Installed Webots commit")


@dataclass(frozen=True)
class BuildPolicy:
    release_family: str
    minimum_commit: str
    validated_commit: str
    repository: str


def load_build_policy(root: Path) -> BuildPolicy:
    build = yaml.safe_load((root / "config/simulation.yaml").read_text(encoding="utf-8"))["simulation"]["simulator_build"]
    if build.get("policy") != "minimum_commit" or build.get("channel") != "official":
        raise ValueError("config/simulation.yaml: select the official minimum_commit build policy.")
    if build.get("release_family") != "R2025a":
        raise ValueError("The release runtime family remains Webots R2025a.")
    repository = build.get("repository", "")
    if not isinstance(repository, str) or re.fullmatch(r"[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+", repository) is None:
        raise ValueError("simulator_build.repository must be a GitHub owner/repository name.")
    return BuildPolicy(
        build["release_family"], commit_hash(build.get("minimum_commit"), "minimum_commit"),
        commit_hash(build.get("validated_commit"), "validated_commit"), repository,
    )


def ancestry_receipt(policy: BuildPolicy, commit: str, method: str) -> dict[str, Any]:
    """Record a relationship only after setup has checked its ancestry."""
    return {"schema_version": 1, "repository": policy.repository,
            "minimum_commit": policy.minimum_commit, "commit": commit,
            "merge_base_commit": policy.minimum_commit,
            "status": "identical" if commit == policy.minimum_commit else "ahead",
            "method": method}


def compatible_run(identity: Mapping[str, Any], policy: BuildPolicy) -> bool:
    """Read recorded eligibility offline; never compare dates or hash ordering.

    Historical runs at the minimum remain readable without a newer receipt.
    Later builds require the matching ancestry evidence produced at setup.
    """
    commit = identity.get("webots_commit")
    family = identity.get("webots_release_family")
    if family not in (None, policy.release_family):
        return False
    if commit == policy.minimum_commit:
        return True
    proof = identity.get("webots_compatibility")
    return (family == policy.release_family and isinstance(proof, dict)
            and proof.get("schema_version") == 1
            and proof.get("repository") == policy.repository
            and proof.get("minimum_commit") == policy.minimum_commit
            and proof.get("commit") == commit
            and isinstance(commit, str) and re.fullmatch(r"[0-9a-f]{40}", commit) is not None
            and proof.get("merge_base_commit") == policy.minimum_commit
            and proof.get("status") == "ahead"
            and proof.get("method") in ("github_compare", "local_git"))
