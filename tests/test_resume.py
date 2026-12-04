"""Resume and approve with the real stages on a copy of the demo twin (no cad section)."""

import json
import shutil
from pathlib import Path

import pytest

from twin_pipeline.cli import main
from twin_pipeline.pipeline import run_pipeline
from twin_pipeline.result import read_result
from twin_pipeline.spec import load_spec

pytest.importorskip("mujoco")

EXAMPLE = Path(__file__).resolve().parents[1] / "examples" / "arm_demo"
STRONG = "default: {type: position, kp: 300.0, kv: 10.0,"
WEAK = "default: {type: position, kp: 5.0, kv: 1.0,"


def copy_example(tmp_path: Path, *, weak: bool = False) -> Path:
    folder = tmp_path / "arm_demo"
    shutil.copytree(EXAMPLE, folder, ignore=shutil.ignore_patterns("runs"))
    path = folder / "twin.yaml"
    if weak:
        text = path.read_text(encoding="utf-8")
        assert STRONG in text
        path.write_text(text.replace(STRONG, WEAK), encoding="utf-8")
    return path


def rows(summary: dict) -> dict:
    return {row["name"]: row for row in summary["stages"]}


def test_approve_smoke_without_cad_section(tmp_path):
    spec = load_spec(copy_example(tmp_path, weak=True))
    first = run_pipeline(spec, runs_dir=tmp_path / "runs")
    assert first["status"] == "needs_review" and first["stopped_at"] == "smoke"
    run_dir = Path(first["run_dir"])

    second = run_pipeline(spec, resume=run_dir, approve=["smoke"])
    stages = rows(second)
    for name in ("detect", "export", "ingest"):  # not applicable: kept, and they do not force a re-run
        assert stages[name]["status"] == "skipped" and stages[name]["applicable"] is False and stages[name]["reused"]
    assert stages["mjcf"]["reused"] and "rerun_reason" not in stages["mjcf"]
    assert stages["smoke"]["status"] == "needs_review" and stages["smoke"]["passed"] and stages["smoke"]["approved"]
    assert stages["report"]["status"] == "succeeded" and not stages["report"].get("reused")
    assert stages["report"]["rerun_reason"] == "smoke was approved"
    assert second["status"] == "succeeded" and second["stopped_at"] is None
    smoke = read_result(run_dir / "smoke" / "result.json")
    assert smoke.approved and smoke.approved_at and smoke.passed


def test_approve_smoke_through_the_cli(tmp_path, capsys):
    twin = copy_example(tmp_path, weak=True)
    assert main(["run", str(twin), "--runs-dir", str(tmp_path / "runs")]) == 2
    run_dir = json.loads(capsys.readouterr().out)["run_dir"]
    assert main(["run", str(twin), "--resume", run_dir, "--approve", "smoke"]) == 0
    assert json.loads(capsys.readouterr().out)["status"] == "succeeded"


def test_approve_refused_for_a_stage_that_is_not_in_review(tmp_path):
    spec = load_spec(copy_example(tmp_path))
    first = run_pipeline(spec, runs_dir=tmp_path / "runs")
    assert first["status"] == "succeeded"
    before = (Path(first["run_dir"]) / "run.json").read_text(encoding="utf-8")
    with pytest.raises(ValueError, match="--approve smoke: it was succeeded in the resumed run, not needs_review"):
        run_pipeline(spec, resume=Path(first["run_dir"]), approve=["smoke"])
    assert (Path(first["run_dir"]) / "run.json").read_text(encoding="utf-8") == before  # nothing ran


def test_resume_keeps_stages_whose_inputs_are_unchanged(tmp_path):
    spec = load_spec(copy_example(tmp_path))
    first = run_pipeline(spec, runs_dir=tmp_path / "runs")
    run_dir = Path(first["run_dir"])
    mjcf = read_result(run_dir / "mjcf" / "result.json")
    urdf = str((tmp_path / "arm_demo" / "urdf" / "arm_demo.urdf").resolve())
    assert list(mjcf.inputs) == [urdf] and len(mjcf.inputs[urdf]) == 64
    assert list(read_result(run_dir / "smoke" / "result.json").inputs) == [urdf]

    second = run_pipeline(spec, resume=run_dir)
    assert all(row.get("reused") for row in second["stages"]) and second["status"] == "succeeded"


def test_resume_reruns_from_a_stage_whose_input_changed(tmp_path):
    twin = copy_example(tmp_path)
    spec = load_spec(twin)
    first = run_pipeline(spec, runs_dir=tmp_path / "runs")
    run_dir = Path(first["run_dir"])
    built = (run_dir / "mjcf" / "result.json").read_text(encoding="utf-8")

    urdf = twin.parent / "urdf" / "arm_demo.urdf"
    urdf.write_text(urdf.read_text(encoding="utf-8") + "\n<!-- edited after the run -->\n", encoding="utf-8")
    second = run_pipeline(spec, resume=run_dir)
    stages = rows(second)
    assert stages["detect"]["reused"] and not stages["mjcf"].get("reused")
    assert stages["mjcf"]["rerun_reason"] == f"input changed since it ran: {urdf.resolve()}"
    assert stages["smoke"]["rerun_reason"] == "mjcf re-runs" and not stages["smoke"].get("reused")
    assert second["status"] == "succeeded"
    assert (run_dir / "mjcf" / "result.json").read_text(encoding="utf-8") != built


def write_tetrahedron(path: Path, size: float) -> None:
    import numpy as np

    from twin_pipeline.mjcf import stl

    vertices = np.array([[0, 0, 0], [size, 0, 0], [0, size, 0], [0, 0, size]], dtype=float)
    faces = np.array([[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]])
    stl.write_stl(path, stl.triangles(vertices, faces))


def test_mesh_inputs_are_recorded_and_checked(tmp_path):
    twin = copy_example(tmp_path)
    urdf = twin.parent / "urdf" / "arm_demo.urdf"
    mesh = twin.parent / "urdf" / "part.stl"
    write_tetrahedron(mesh, 0.1)
    text = urdf.read_text(encoding="utf-8")
    start = text.index("<visual>")
    geometry_start = text.index("<geometry>", start)
    geometry_end = text.index("</geometry>", geometry_start) + len("</geometry>")
    urdf.write_text(text[:geometry_start] + '<geometry><mesh filename="part.stl"/></geometry>' + text[geometry_end:], encoding="utf-8")
    spec = load_spec(twin)
    first = run_pipeline(spec, runs_dir=tmp_path / "runs")
    assert first["status"] == "succeeded"
    run_dir = Path(first["run_dir"])
    assert str(mesh.resolve()) in read_result(run_dir / "mjcf" / "result.json").inputs

    mesh.write_bytes(mesh.read_bytes() + b"\n")
    stages = rows(run_pipeline(spec, resume=run_dir))
    assert stages["mjcf"]["rerun_reason"] == f"input changed since it ran: {mesh.resolve()}"


def test_approve_refused_when_an_earlier_stage_reruns(tmp_path):
    twin = copy_example(tmp_path, weak=True)
    spec = load_spec(twin)
    first = run_pipeline(spec, runs_dir=tmp_path / "runs")
    assert first["status"] == "needs_review"
    urdf = twin.parent / "urdf" / "arm_demo.urdf"
    urdf.write_text(urdf.read_text(encoding="utf-8") + "\n<!-- edited -->\n", encoding="utf-8")
    with pytest.raises(ValueError, match=r"--approve smoke: it would run again instead \(mjcf re-runs\)"):
        run_pipeline(spec, resume=Path(first["run_dir"]), approve=["smoke"])
