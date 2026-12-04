import json
from pathlib import Path

import pytest

from twin_pipeline.cli import main
from twin_pipeline.pipeline import run_pipeline
from twin_pipeline.result import StageResult, read_result
from twin_pipeline.spec import load_spec
from twin_pipeline.stage import Stage

EXAMPLE = Path(__file__).resolve().parents[1] / "examples" / "arm_demo" / "twin.yaml"


@pytest.fixture
def spec():
    return load_spec(EXAMPLE)


def test_default_pipeline_on_example(spec, tmp_path):
    summary = run_pipeline(spec, runs_dir=tmp_path)
    run_dir = Path(summary["run_dir"])
    assert (run_dir / "run.json").exists() and (run_dir / "twin.yaml").exists()
    rows = {row["name"]: row for row in summary["stages"]}
    assert [row["name"] for row in summary["stages"]] == ["detect", "export", "ingest", "mjcf", "smoke", "report"]
    for name in ("detect", "export", "ingest"):
        assert rows[name]["status"] == "skipped" and rows[name]["applicable"] is False
    assert rows["mjcf"]["status"] == "succeeded" and (run_dir / "mjcf" / "model.xml").exists()
    assert rows["smoke"]["status"] == "succeeded" and rows["report"]["status"] == "succeeded"
    assert summary["status"] == "succeeded" and summary["passed"] is True
    assert read_result(run_dir / "mjcf" / "result.json").stage == "mjcf"


def fake(name, status, log, **kwargs):
    def run(context):
        log.append(name)
        if status == "crash":
            raise RuntimeError("boom")
        if status == "succeeded":
            path = context.stage_dir / "out.txt"
            path.write_text(name)
            return StageResult.succeeded(name, outputs={"out": context.rel(path)})
        if status == "failed":
            return StageResult.failed(name, "BAD", "it went wrong")
        if status == "needs_review":
            return StageResult.needs_review(name, [{"item": "previews", "reason": "look at them"}])
        return StageResult.skipped(name, "nothing", **kwargs)
    return Stage(name, run)


def test_failure_stops_the_run(spec, tmp_path):
    log = []
    stages = [fake("a", "succeeded", log), fake("b", "failed", log), fake("c", "succeeded", log)]
    summary = run_pipeline(spec, runs_dir=tmp_path, stages=stages)
    assert log == ["a", "b"]
    assert summary["status"] == "failed" and summary["stopped_at"] == "b"
    assert summary["stages"][2]["status"] == "not_run"


def test_crash_is_reported(spec, tmp_path):
    summary = run_pipeline(spec, runs_dir=tmp_path, stages=[fake("a", "crash", [])])
    result = read_result(Path(summary["run_dir"]) / "a" / "result.json")
    assert result.status == "error" and result.errors[0]["code"] == "STAGE_CRASHED"
    assert (Path(summary["run_dir"]) / "a" / "traceback.txt").exists()
    assert summary["status"] == "failed"


def test_outputs_flow_to_later_stages(spec, tmp_path):
    seen = {}

    def consumer(context):
        seen["path"] = context.output("a", "out")
        seen["missing"] = context.output("a", "nope")
        return StageResult.succeeded("b")

    summary = run_pipeline(spec, runs_dir=tmp_path, stages=[fake("a", "succeeded", []), Stage("b", consumer)])
    assert summary["status"] == "succeeded" and summary["passed"] is True
    assert seen["path"].read_text() == "a" and seen["missing"] is None


def test_review_then_approve_on_resume(spec, tmp_path):
    log = []
    stages = [fake("a", "succeeded", log), fake("b", "needs_review", log), fake("c", "succeeded", log)]
    first = run_pipeline(spec, runs_dir=tmp_path, stages=stages)
    assert first["status"] == "needs_review" and log == ["a", "b"]
    with pytest.raises(ValueError, match="--approve needs --resume"):
        run_pipeline(spec, runs_dir=tmp_path, stages=stages, approve=["b"])
    second = run_pipeline(spec, resume=Path(first["run_dir"]), stages=stages, approve=["b"])
    assert log == ["a", "b", "c"]
    assert second["status"] == "succeeded"
    rows = {row["name"]: row for row in second["stages"]}
    assert rows["a"].get("reused") and rows["b"]["approved"]


def test_resume_reruns_after_a_failure(spec, tmp_path):
    log = []
    first = run_pipeline(spec, runs_dir=tmp_path, stages=[fake("a", "succeeded", log), fake("b", "failed", log)])
    fixed = [fake("a", "succeeded", log), fake("b", "succeeded", log)]
    second = run_pipeline(spec, resume=Path(first["run_dir"]), stages=fixed)
    assert log == ["a", "b", "b"] and second["status"] == "succeeded"


def test_applicable_skip_is_incomplete(spec, tmp_path):
    stages = [fake("a", "skipped", [], applicable=False), fake("b", "skipped", [], applicable=True)]
    assert run_pipeline(spec, runs_dir=tmp_path, stages=stages)["status"] == "incomplete"
    stages = [fake("a", "skipped", [], applicable=False), fake("b", "succeeded", [])]
    assert run_pipeline(spec, runs_dir=tmp_path, stages=stages)["status"] == "succeeded"


def test_always_stage_runs_after_a_stop(spec, tmp_path):
    log, seen = [], {}

    def report(context):
        log.append("report")
        seen["results"] = sorted(context.results)
        return StageResult.succeeded("report")

    stages = [fake("a", "failed", log), fake("b", "succeeded", log), Stage("report", report, always=True)]
    summary = run_pipeline(spec, runs_dir=tmp_path, stages=stages)
    assert log == ["a", "report"] and seen["results"] == ["a"]
    assert summary["status"] == "failed" and summary["stopped_at"] == "a"
    assert [row["status"] for row in summary["stages"]] == ["failed", "not_run", "succeeded"]


def test_subset_run_is_partial(spec, tmp_path):
    stages = [fake("a", "succeeded", []), fake("b", "succeeded", [])]
    assert run_pipeline(spec, runs_dir=tmp_path, stages=stages, only=["a"])["status"] == "partial"
    with pytest.raises(ValueError, match="unknown stage"):
        run_pipeline(spec, runs_dir=tmp_path, stages=stages, only=["z"])


def test_cli(tmp_path, capsys):
    assert main(["validate", str(EXAMPLE)]) == 0
    assert "OK: arm_demo" in capsys.readouterr().out
    assert main(["run", str(EXAMPLE), "--runs-dir", str(tmp_path)]) == 0
    out = json.loads(capsys.readouterr().out)
    assert out["status"] == "succeeded"
    assert main(["stages"]) == 0


def test_not_applicable_skip_is_kept_on_resume_and_approve_applies(spec, tmp_path):
    log = []
    stages = [fake("cad", "skipped", log, applicable=False), fake("a", "succeeded", log), fake("b", "needs_review", log),
              fake("c", "succeeded", log)]
    first = run_pipeline(spec, runs_dir=tmp_path, stages=stages)
    assert first["status"] == "needs_review" and log == ["cad", "a", "b"]
    second = run_pipeline(spec, resume=Path(first["run_dir"]), stages=stages, approve=["b"])
    assert log == ["cad", "a", "b", "c"] and second["status"] == "succeeded"
    rows = {row["name"]: row for row in second["stages"]}
    assert rows["cad"]["reused"] and rows["a"]["reused"] and rows["b"]["approved"]
    assert rows["c"]["rerun_reason"] == "b was approved"


def test_approve_that_cannot_be_honoured_is_refused_up_front(spec, tmp_path):
    log = []
    stages = [fake("a", "failed", log), fake("b", "needs_review", log), fake("c", "needs_review", log)]
    first = run_pipeline(spec, runs_dir=tmp_path, stages=stages)
    run_dir = Path(first["run_dir"])
    with pytest.raises(ValueError, match="--approve b: it has no result in the resumed run"):
        run_pipeline(spec, resume=run_dir, stages=stages, approve=["b"])
    with pytest.raises(ValueError, match="--approve a: it was failed in the resumed run, not needs_review"):
        run_pipeline(spec, resume=run_dir, stages=stages, approve=["a"])
    assert log == ["a"]  # nothing ran on a refused request

    stages = [fake("a", "succeeded", log), fake("b", "needs_review", log), fake("c", "needs_review", log)]
    second = run_pipeline(spec, resume=run_dir, stages=stages)  # a re-runs, b ends in review again
    assert second["stopped_at"] == "b"
    rows = {row["name"]: row for row in second["stages"]}
    assert rows["a"]["rerun_reason"] == "it was failed in the resumed run" and rows["b"]["rerun_reason"] == "a re-runs"
    with pytest.raises(ValueError, match="--approve b: it is not in --stages"):
        run_pipeline(spec, resume=run_dir, stages=stages, approve=["b"], only=["a"])
    approved = run_pipeline(spec, resume=run_dir, stages=stages, approve=["b"])
    assert approved["stopped_at"] == "c" and {row["name"]: row for row in approved["stages"]}["b"]["approved"]
    again = run_pipeline(spec, resume=run_dir, stages=stages, approve=["b", "c"])  # b was approved before: kept
    assert again["status"] == "succeeded"


def test_changed_input_reruns_the_stage_and_old_results_still_load(spec, tmp_path):
    source = tmp_path / "source.txt"
    source.write_text("v1")
    log = []

    def reader(context):
        log.append("read")
        context.track(source, context.run_dir / "a" / "out.txt", tmp_path / "absent.txt")
        return StageResult.succeeded("read")

    stages = [fake("a", "succeeded", log), Stage("read", reader), fake("c", "succeeded", log)]
    first = run_pipeline(spec, runs_dir=tmp_path / "runs", stages=stages)
    run_dir = Path(first["run_dir"])
    inputs = read_result(run_dir / "read" / "result.json").inputs
    assert inputs == {str(source.resolve()): inputs[str(source.resolve())], str((tmp_path / "absent.txt").resolve()): None}

    run_pipeline(spec, resume=run_dir, stages=stages)
    assert log == ["a", "read", "c"]  # nothing changed: all reused
    source.write_text("v2")
    second = run_pipeline(spec, resume=run_dir, stages=stages)
    assert log == ["a", "read", "c", "read", "c"]
    rows = {row["name"]: row for row in second["stages"]}
    assert rows["read"]["rerun_reason"] == f"input changed since it ran: {source.resolve()}"
    (tmp_path / "absent.txt").write_text("appeared")
    run_pipeline(spec, resume=run_dir, stages=stages)
    assert log[-2:] == ["read", "c"]

    # a result.json written before the inputs field existed still loads and is reused
    path = run_dir / "read" / "result.json"
    data = json.loads(path.read_text(encoding="utf-8"))
    del data["inputs"]
    path.write_text(json.dumps(data), encoding="utf-8")
    assert read_result(path).inputs == {}
    before = len(log)
    run_pipeline(spec, resume=run_dir, stages=stages)
    assert len(log) == before


def test_result_left_from_before_an_upstream_rerun_is_not_reused(spec, tmp_path):
    source = tmp_path / "source.txt"
    source.write_text("v1")
    log = []

    def reader(context):
        log.append("a")
        context.track(source)
        return StageResult.succeeded("a")

    stages = [Stage("a", reader), fake("b", "succeeded", log)]
    first = run_pipeline(spec, runs_dir=tmp_path / "runs", stages=stages)
    run_dir = Path(first["run_dir"])
    source.write_text("v2")
    subset = run_pipeline(spec, resume=run_dir, stages=stages, only=["a"])  # a re-runs; b's old result is stale now
    assert subset["status"] == "partial" and log == ["a", "b", "a"]
    full = run_pipeline(spec, resume=run_dir, stages=stages)
    assert log == ["a", "b", "a", "b"]
    assert {row["name"]: row for row in full["stages"]}["b"]["rerun_reason"] == "no result in the resumed run"
