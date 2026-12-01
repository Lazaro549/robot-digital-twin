"""Append-only JSONL recorder for experiment episode results."""
from __future__ import annotations
import json
from collections.abc import Mapping
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

class DatasetRecorder:
    """Persist one JSON object per line so partial runs remain inspectable."""
    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)

    def record(self, payload: Mapping[str, Any]) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        row = {"recorded_at": datetime.now(UTC).isoformat(), **dict(payload)}
        with self.path.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(row, sort_keys=True, allow_nan=False) + "\n")
