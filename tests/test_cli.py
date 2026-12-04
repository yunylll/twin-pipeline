import json
from pathlib import Path

import pytest

from twin_pipeline import stages
from twin_pipeline.cli import main
from twin_pipeline.stage import Stage


@pytest.fixture
def spec(tmp_path):
    path = tmp_path / "twin.yaml"
    path.write_text("schema_version: 1\nrobot: demo\nurdf: demo.urdf\n", encoding="utf-8")
    return path


def assert_cli_error(capsys, *fragments):
    result = capsys.readouterr()
    assert result.out == ""
    assert len(result.err.splitlines()) == 1
    for fragment in fragments:
        assert fragment in result.err


@pytest.mark.parametrize(("kind", "message"), [
    ("missing", "was not found"),
    ("directory", "got a directory"),
    ("invalid_utf8", "expected UTF-8 text"),
])
def test_validate_bad_spec_file(tmp_path, capsys, kind, message):
    path = tmp_path / "twin.yaml"
    if kind == "directory":
        path.mkdir()
    elif kind == "invalid_utf8":
        path.write_bytes(b"\xff")

    assert main(["validate", str(path)]) == 1
    assert_cli_error(capsys, str(path), message)


def test_validate_unreadable_spec(spec, capsys, monkeypatch):
    def deny_read(self, *args, **kwargs):
        raise PermissionError(13, "Permission denied", str(self))

    monkeypatch.setattr(Path, "read_text", deny_read)
    assert main(["validate", str(spec)]) == 1
    assert_cli_error(capsys, str(spec), "could not read YAML file", "Permission denied")


def test_validate_duplicate_keys(spec, capsys):
    with spec.open("a", encoding="utf-8") as stream:
        stream.write("home: {}\nhome: {}\n")

    assert main(["validate", str(spec)]) == 1
    assert_cli_error(capsys, str(spec), "home: key given twice (lines 4 and 5)")


def test_validate_malformed_urdf(spec, capsys):
    urdf = spec.with_name("demo.urdf")
    urdf.write_text("<robot", encoding="utf-8")

    assert main(["validate", str(spec)]) == 1
    assert_cli_error(capsys, str(urdf), "expected valid XML", "line 1, column 0")


def test_run_resume_reports_file_error(spec, tmp_path, capsys):
    resume = tmp_path / "run"
    (resume / "run.json").mkdir(parents=True)

    assert main(["run", str(spec), "--resume", str(resume)]) == 1
    assert_cli_error(capsys, "twin run:", repr(str(resume / "run.json")))


def test_run_records_unexpected_stage_error(spec, tmp_path, capsys, monkeypatch):
    def crash(context):
        raise RuntimeError("stage failed unexpectedly")

    monkeypatch.setattr(stages, "all_stages", lambda: [Stage("example", crash)])

    assert main(["run", str(spec), "--runs-dir", str(tmp_path / "runs")]) == 1
    captured = capsys.readouterr()
    assert captured.err == ""
    summary = json.loads(captured.out)
    assert summary["status"] == "failed"
    result = json.loads((Path(summary["run_dir"]) / "example" / "result.json").read_text(encoding="utf-8"))
    assert result["errors"][0]["code"] == "STAGE_CRASHED"
