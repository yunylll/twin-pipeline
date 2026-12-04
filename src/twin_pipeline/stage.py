"""What a stage is and what it gets to work with."""

from __future__ import annotations

import hashlib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

from .result import StageResult
from .spec import TwinSpec


def file_sha256(path: Path) -> str | None:
    """The sha256 of a file, or None if there is no such file."""
    path = Path(path)
    if not path.is_file():
        return None
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


@dataclass
class StageContext:
    spec: TwinSpec
    run_dir: Path
    stage_dir: Path
    results: dict[str, StageResult] = field(default_factory=dict)
    options: dict = field(default_factory=dict)
    stage_names: list[str] = field(default_factory=list)  # every stage of this pipeline, in order
    # files outside the run this stage read, {absolute path: sha256 or None if missing}; the runner copies
    # them into StageResult.inputs, and a resumed run reuses the result only while they are unchanged
    inputs: dict[str, str | None] = field(default_factory=dict)

    def output(self, stage: str, key: str) -> Path | None:
        """A file an earlier stage of this run produced, or None if that stage did not pass."""
        result = self.results.get(stage)
        if result is None or not result.passed or key not in result.outputs:
            return None
        path = Path(result.outputs[key])
        return path if path.is_absolute() else (self.run_dir / path).resolve()

    def urdf(self) -> Path | None:
        """The URDF downstream stages use: the one ingest archived, else twin.yaml's urdf."""
        return self.output("ingest", "urdf") or self.spec.urdf_path

    def track(self, *paths: Path | str | None) -> None:
        """Record files this stage read (hashed now, as read). Files inside the run are skipped: the stage that
        wrote them already accounts for its own inputs. A missing file is recorded too, so its appearing counts."""
        run_dir = self.run_dir.resolve()
        for path in paths:
            if path is None:
                continue
            path = Path(path).resolve()
            if path.is_relative_to(run_dir):
                continue
            self.inputs[str(path)] = file_sha256(path)

    def rel(self, path: Path | str) -> str:
        """How to store a path in result.json: relative to the run when inside it, else absolute."""
        path = Path(path).resolve()
        try:
            return path.relative_to(self.run_dir.resolve()).as_posix()
        except ValueError:
            return str(path)


@dataclass(frozen=True)
class Stage:
    name: str
    run: Callable[[StageContext], StageResult]
    description: str = ""
    # always: also run after an earlier stage stopped the run (e.g. the report); it sees the results so far
    # and does not change where the run stopped or its status
    always: bool = False
