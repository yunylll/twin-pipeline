"""Resume with the CAD stages against the fake solidworks-urdf-tool: detect and ingest record what they read."""

from pathlib import Path

import pytest

from test_cad import result, rows, run, starts, twin  # noqa: F401  (twin is a fixture)
from twin_pipeline.pipeline import run_pipeline
from twin_pipeline.spec import load_spec

pytest.importorskip("mujoco")


def test_cad_stages_record_their_inputs(twin, tmp_path):  # noqa: F811
    folder, _ = twin
    first = run(folder, tmp_path)
    model, config = (folder / "source" / "robot.SLDASM").resolve(), (folder / "export-config.json").resolve()
    assert set(result(first, "detect").inputs) == {str(model), str(config)}
    published = (folder / "urdf" / "arm_demo_description" / "urdf" / "arm_demo_description.urdf").resolve()
    assert list(result(first, "ingest").inputs) == [str(published)]


def test_changed_model_reruns_detect_and_refuses_the_approval(twin, tmp_path):  # noqa: F811
    folder, tool = twin
    first = run(folder, tmp_path)
    assert first["stopped_at"] == "ingest"
    spec = load_spec(folder / "twin.yaml")
    (folder / "source" / "robot.SLDASM").write_bytes(b"assembly v2")
    with pytest.raises(ValueError, match=r"--approve ingest: it would run again instead \(detect re-runs\)"):
        run_pipeline(spec, resume=Path(first["run_dir"]), approve=["ingest"])
    assert len(starts(tool)) == 2  # refused before anything ran

    second = run_pipeline(spec, resume=Path(first["run_dir"]))
    detect = rows(second)["detect"]
    assert not detect.get("reused") and detect["rerun_reason"].startswith("input changed since it ran: ")
    assert "robot.SLDASM" in detect["rerun_reason"]
    assert result(second, "detect").metrics["export_needed"]
