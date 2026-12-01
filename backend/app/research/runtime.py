"""Capture execution-environment metadata for reproducible experiments."""

from __future__ import annotations

import os
import platform
import subprocess
import sys
from importlib.metadata import PackageNotFoundError, version
from typing import Any

_TRACKED_PACKAGES = ("numpy", "fastapi", "pydantic", "uvicorn")


def _git_output(*args: str) -> str | None:
    """Return a git command's trimmed output, or None outside a Git checkout."""
    try:
        result = subprocess.run(
            ("git", *args),
            check=False,
            capture_output=True,
            text=True,
            timeout=2,
        )
    except (OSError, subprocess.TimeoutExpired):
        return None
    if result.returncode != 0:
        return None
    return result.stdout.strip()


def collect_runtime_metadata() -> dict[str, Any]:
    """Capture revision, dirty state, interpreter, OS and key runtime packages."""
    revision = (
        os.environ.get("ROBOT_GIT_REVISION")
        or os.environ.get("GITHUB_SHA")
        or _git_output("rev-parse", "HEAD")
        or "unknown"
    )
    status = _git_output("status", "--porcelain")
    packages: dict[str, str | None] = {}
    for package in _TRACKED_PACKAGES:
        try:
            packages[package] = version(package)
        except PackageNotFoundError:
            packages[package] = None

    return {
        "source_revision": revision,
        "working_tree_dirty": bool(status) if status is not None else None,
        "python_version": sys.version,
        "platform": platform.platform(),
        "machine": platform.machine(),
        "packages": packages,
    }
