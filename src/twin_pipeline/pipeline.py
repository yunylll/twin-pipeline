"""Run the stages in order, write one result.json per stage and run.json for the whole run.

Rules (docs/stage-contract.md):
  * failed / error stops the run; needs_review stops it until the user approves on a resumed run;
    stages marked always (the report) still run after a stop and see the results so far;
  * skipped does not stop it (later stages see the missing outputs and decide for themselves);
  * on --resume, a stage that passed (or was skipped as not applicable) is kept as long as nothing before it
    was re-run and the files it read (StageResult.inputs) are unchanged; --approve stages are approved there,
    and every stage after a re-run or approved one runs again.
"""

from __future__ import annotations

import json
import platform
import shutil
import sys
import time
import traceback
from datetime import datetime, timezone
from pathlib import Path

from . import __version__
from .result import STATUSES, StageResult, read_result, write_result
from .spec import TwinSpec
from .stage import Stage, StageContext, file_sha256

RUN_SCHEMA = 1
EXIT_CODES = {"succeeded": 0, "partial": 0, "failed": 1, "needs_review": 2, "incomplete": 3}


def now() -> str:
    return datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds")


def _new_run_dir(spec: TwinSpec, runs_dir: Path | None) -> Path:
    root = Path(runs_dir) if runs_dir else spec.dir / "runs"
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    candidate, index = root / spec.robot / stamp, 1
    while candidate.exists():
        index += 1
        candidate = root / spec.robot / f"{stamp}-{index}"
    return candidate


def _execute(stage: Stage, context: StageContext) -> StageResult:
    if context.stage_dir.exists():
        shutil.rmtree(context.stage_dir)
    context.stage_dir.mkdir(parents=True)
    started, clock = now(), time.monotonic()
    try:
        result = stage.run(context)
        if not isinstance(result, StageResult) or result.stage != stage.name or result.status not in STATUSES:
            raise TypeError(f"stage {stage.name} returned {result!r}; expected a StageResult for this stage with a status in {STATUSES}")
    except Exception as error:  # a crashing stage is reported, not propagated
        (context.stage_dir / "traceback.txt").write_text(traceback.format_exc(), encoding="utf-8")
        result = StageResult(stage.name, "error", reason=f"{type(error).__name__}: {error}",
                             errors=[{"code": "STAGE_CRASHED", "message": f"{type(error).__name__}: {error}"}],
                             outputs={"traceback": context.rel(context.stage_dir / "traceback.txt")})
    result.passed = result.status == "succeeded"
    result.inputs = {**context.inputs, **(result.inputs or {})}
    result.started_at, result.finished_at = started, now()
    result.duration_seconds = round(time.monotonic() - clock, 3)
    return result


def stage_entry(result: StageResult | None, name: str, *, reused: bool = False, rerun_reason: str | None = None) -> dict:
    if result is None:
        return {"name": name, "status": "not_run", "passed": False}
    row = {"name": name, "status": result.status, "passed": result.passed, "result": f"{name}/result.json"}
    if result.reason:
        row["reason"] = result.reason
    if result.status == "skipped":
        row["applicable"] = bool(result.applicable)
    if result.approved:
        row["approved"] = True
    if reused:
        row["reused"] = True
    if rerun_reason:
        row["rerun_reason"] = rerun_reason
    return row


def changed_inputs(result: StageResult) -> list[str]:
    """The files a result read that changed, appeared or went missing since (compared by sha256)."""
    return [path for path, digest in (result.inputs or {}).items() if file_sha256(Path(path)) != digest]


def _why_not_reusable(prior: StageResult | None) -> str | None:
    """None if a prior result can be kept on resume, else why the stage has to run again."""
    if prior is None:
        return "no result in the resumed run"
    if not prior.passed and not (prior.status == "skipped" and prior.applicable is False):
        return f"it was {prior.status} in the resumed run" + (" and is not approved" if prior.status == "needs_review" else "")
    changed = changed_inputs(prior)
    if changed:
        shown = ", ".join(changed[:3]) + (f" and {len(changed) - 3} more" if len(changed) > 3 else "")
        return f"input changed since it ran: {shown}"
    return None


def plan_resume(stages: list[Stage], previous: dict[str, StageResult], only: list[str] | None,
                approve: list[str] | tuple) -> dict[str, tuple[str, str | None]]:
    """For a resumed run, decide per stage up front: ("reuse", None), ("approve", None), ("run", why) or
    ("skip", None) for a stage outside --stages that cannot be reused. Raises ValueError when a stage named in
    --approve would not be approved, so nothing runs on a request that cannot be honoured."""
    plan: dict[str, tuple[str, str | None]] = {}
    rerun_after: str | None = None  # why later stages run again: an earlier stage re-runs or was approved
    for stage in stages:
        prior = previous.get(stage.name)
        if stage.name in approve:
            problem = None
            if prior is None:
                problem = "it has no result in the resumed run, so there is nothing to approve"
            elif prior.status != "needs_review":
                problem = f"it was {prior.status} in the resumed run, not needs_review"
            elif only and stage.name not in only:
                problem = "it is not in --stages"
            elif rerun_after is not None:
                problem = (f"it would run again instead ({rerun_after}), and its new review items need a new look; "
                           f"resume without --approve {stage.name}, then approve the new result")
            elif changed_inputs(prior):
                problem = (f"{_why_not_reusable(prior)}; resume without --approve {stage.name} so it runs again, "
                           f"then approve the new result")
            if problem:
                raise ValueError(f"--approve {stage.name}: {problem}")
            if prior.passed:  # approved before: keep it
                plan[stage.name] = ("reuse", None)
            else:
                plan[stage.name] = ("approve", None)
                rerun_after = f"{stage.name} was approved"
            continue
        why = rerun_after or _why_not_reusable(prior)
        if only and stage.name not in only:
            plan[stage.name] = ("skip", None) if why else ("reuse", None)
            continue
        if why is None:
            plan[stage.name] = ("reuse", None)
        else:
            plan[stage.name] = ("run", why)
            rerun_after = rerun_after or f"{stage.name} re-runs"
    return plan


def overall_status(entries: list[dict], subset: bool) -> str:
    statuses = [row["status"] for row in entries]
    if "failed" in statuses or "error" in statuses:
        return "failed"
    if any(row["status"] == "needs_review" and not row["passed"] for row in entries):
        return "needs_review"
    if any(row["status"] == "skipped" and row.get("applicable") for row in entries):
        return "incomplete"
    if "not_run" in statuses:
        return "partial" if subset else "incomplete"
    return "succeeded"


def run_pipeline(spec: TwinSpec, *, runs_dir: Path | None = None, only: list[str] | None = None, resume: Path | None = None,
                 approve: list[str] | tuple = (), options: dict | None = None, stages: list[Stage] | None = None) -> dict:
    """Run the pipeline for one twin and return the run summary (also written to run.json)."""
    if stages is None:
        from .stages import all_stages
        stages = all_stages()
    names = [stage.name for stage in stages]
    for label, requested in (("--stages", only or []), ("--approve", approve)):
        unknown = [name for name in requested if name not in names]
        if unknown:
            raise ValueError(f"{label}: unknown stage(s) {', '.join(unknown)}; stages are {', '.join(names)}")
    if approve and resume is None:
        raise ValueError("--approve needs --resume: approve a stage after reading the review items of an existing run")

    previous: dict[str, StageResult] = {}
    if resume is not None:
        run_dir = Path(resume).resolve()
        summary_path = run_dir / "run.json"
        if not summary_path.exists():
            raise ValueError(f"--resume: {run_dir} has no run.json")
        old = json.loads(summary_path.read_text(encoding="utf-8"))
        if old.get("spec_sha256") != spec.sha256:
            raise ValueError(f"--resume: twin.yaml changed since run {run_dir.name}; start a new run instead")
        # a result.json whose stage run.json lists as not_run is left from an earlier invocation, before an
        # upstream stage ran again: it does not belong to this run any more
        listed = {row.get("name"): row.get("status") for row in old.get("stages") or []}
        for name in names:
            path = run_dir / name / "result.json"
            if path.exists() and listed.get(name, "?") != "not_run":
                previous[name] = read_result(path)
        started = old.get("started_at") or now()
    else:
        run_dir = _new_run_dir(spec, runs_dir).resolve()
        run_dir.mkdir(parents=True)
        shutil.copy2(spec.path, run_dir / "twin.yaml")
        started = now()

    plan = plan_resume(stages, previous, only, approve) if resume is not None else {}

    results: dict[str, StageResult] = {}
    entries: list[dict] = []
    stopped_at = None
    for stage in stages:
        if stopped_at is not None and not stage.always:
            entries.append(stage_entry(None, stage.name))
            continue
        action, why = plan.get(stage.name, ("run", None))
        if only and stage.name not in only and resume is None:
            action = "skip"
        if action == "skip":
            entries.append(stage_entry(None, stage.name))
            continue
        if action in ("reuse", "approve"):
            prior = previous[stage.name]
            if action == "approve":
                prior.passed, prior.approved, prior.approved_at = True, True, now()
                write_result(run_dir / stage.name / "result.json", prior)
            results[stage.name] = prior
            entries.append(stage_entry(prior, stage.name, reused=True))
            continue
        context = StageContext(spec, run_dir, run_dir / stage.name, results, dict(options or {}), list(names))
        result = _execute(stage, context)
        write_result(run_dir / stage.name / "result.json", result)
        results[stage.name] = result
        entries.append(stage_entry(result, stage.name, rerun_reason=why))
        stops = result.status in ("failed", "error") or (result.status == "needs_review" and not result.passed)
        if stops and stopped_at is None:
            stopped_at = stage.name

    status = overall_status(entries, subset=bool(only))
    summary = {
        "schema_version": RUN_SCHEMA,
        "robot": spec.robot,
        "spec_path": str(spec.path),
        "spec_sha256": spec.sha256,
        "run_dir": str(run_dir),
        "status": status,
        "passed": status == "succeeded",
        "stopped_at": stopped_at,
        "started_at": started,
        "finished_at": now(),
        "stages": entries,
        "environment": {"twin_pipeline": __version__, "python": sys.version.split()[0], "platform": platform.platform()},
    }
    (run_dir / "run.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return summary
