import copy
from pathlib import Path

import pytest
import yaml

from twin_pipeline.spec import SpecError, check_against_urdf, load_spec, validate_data
from twin_pipeline.urdf import read_urdf

EXAMPLE = Path(__file__).resolve().parents[1] / "examples" / "arm_demo" / "twin.yaml"


@pytest.fixture
def data():
    return yaml.safe_load(EXAMPLE.read_text(encoding="utf-8"))


def write(tmp_path, data):
    folder = tmp_path / "twin"
    (folder / "urdf").mkdir(parents=True)
    (folder / "urdf" / "arm_demo.urdf").write_bytes((EXAMPLE.parent / "urdf" / "arm_demo.urdf").read_bytes())
    path = folder / "twin.yaml"
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    return path


def errors_of(tmp_path, data):
    with pytest.raises(SpecError) as caught:
        load_spec(write(tmp_path, data))
    return caught.value.errors


def test_example_is_valid():
    spec = load_spec(EXAMPLE)
    assert spec.robot == "arm_demo"
    assert spec.urdf_path.exists()
    assert spec.source_of("elbow_joint", "lower") == "assumed"
    assert spec.source_of("elbow_joint", "effort") is None
    assert spec.limits("elbow_joint", read_urdf(spec.urdf_path)) == (-2.0, 2.0)
    assert spec.limits("pitch_joint", read_urdf(spec.urdf_path)) == (-1.57, 1.57)


@pytest.mark.parametrize(("yaml_text", "key", "lines"), [
    ("home: {}\nother: 0\n'home': {}\n", "home", "1 and 3"),
    ("joints:\n  hinge:\n    effort: 1\n    effort: 2\n", "effort", "3 and 4"),
    ("assumptions: [{id: first, id: second}]\n", "id", "1 and 1"),
    ("&key home: {}\nother: 0\n*key: {}\n", "home", "1 and 3"),
    ("? !!str {=: home}\n: {}\nhome: {}\n", "home", "1 and 3"),
    ("home: {<<: {hinge: 0, hinge: 1}}\n", "hinge", "1 and 1"),
    ("home:\n  <<: {first: 0}\n  <<: {second: 0}\n", "'<<'", "2 and 3"),
])
def test_duplicate_yaml_keys(tmp_path, yaml_text, key, lines):
    path = tmp_path / "twin.yaml"
    path.write_text(yaml_text, encoding="utf-8")
    with pytest.raises(SpecError) as caught:
        load_spec(path)
    assert caught.value.path == path
    assert f"{key}: key given twice (lines {lines})" in caught.value.errors[0]


def test_yaml_merge_preserves_explicit_overrides(tmp_path):
    path = tmp_path / "twin.yaml"
    path.write_text(
        "schema_version: 1\nrobot: demo\nurdf: demo.urdf\n"
        "joints:\n  first: &defaults {effort: 1, source: assumed}\n"
        "  second: &merged {<<: *defaults, effort: 2}\n  third: {<<: *merged, effort: 3}\n",
        encoding="utf-8",
    )
    spec = load_spec(path)
    assert spec.joint_override("second") == {"effort": 2, "source": "assumed"}
    assert spec.joint_override("third") == {"effort": 3, "source": "assumed"}


def test_report_handles_a_run_copy_with_duplicate_keys(tmp_path):
    from twin_pipeline.report.collect import from_run_dir

    (tmp_path / "run.json").write_text('{"robot": "demo", "status": "failed"}', encoding="utf-8")
    (tmp_path / "twin.yaml").write_text("robot: demo\nhome: {}\nhome: invalid\n", encoding="utf-8")
    report = from_run_dir(tmp_path)
    assert report.robot == "demo"
    assert report.status == "failed"
    assert report.notes == ["twin.yaml could not be read: no provenance table"]


def test_unknown_top_level_key(data):
    data["colision"] = {}
    assert any("unknown key(s) 'colision'" in e for e in validate_data(data))


def test_schema_version_and_robot_name(data):
    data["schema_version"] = 2
    data["robot"] = "2 arms"
    errors = validate_data(data)
    assert any(e.startswith("schema_version: expected 1") for e in errors)
    assert any(e.startswith("robot:") for e in errors)


def test_urdf_or_cad_required(data):
    del data["urdf"]
    assert any(e.startswith("urdf: required") for e in validate_data(data))
    data["cad"] = {"model": "C:/robot.SLDASM"}
    assert validate_data(data) == []


def test_joint_values_need_provenance(data):
    del data["joints"]["elbow_joint"]["source"]
    errors = validate_data(data)
    assert any("joints.elbow_joint: lower, upper need a provenance" in e for e in errors)
    data["joints"]["elbow_joint"]["sources"] = {"lower": "measured", "upper": "cad"}
    assert validate_data(data) == []


def test_bad_joint_values(data):
    data["joints"]["elbow_joint"].update(lower=1.0, upper=0.0, source="guessed")
    data["joints"]["finger_joint"]["effort"] = -1
    errors = validate_data(data)
    assert any("lower 1.0 is above upper 0.0" in e for e in errors)
    assert any(e.startswith("joints.elbow_joint.source: expected one of cad") for e in errors)
    assert any(e.startswith("joints.finger_joint.effort: expected a number > 0") for e in errors)


def test_stage_sections_are_validated(data):
    data["meshes"]["max_faces"] = 0
    data["collision"]["default"] = "hull"
    data["smoke"]["sweep_fraction"] = 1.5
    errors = validate_data(data)
    assert any(e.startswith("meshes.max_faces") for e in errors)
    assert any(e.startswith("collision.default") for e in errors)
    assert any(e.startswith("smoke.sweep_fraction") for e in errors)


def test_urdf_cross_check(tmp_path, data):
    data["joints"]["elbo_joint"] = {"upper": 1.0, "source": "assumed"}
    data["joints"]["yaw_joint"] = {"lower": -1.0, "source": "assumed"}
    data["home"]["elbow_joint"] = 2.2
    data["home"]["tool_joint"] = 0.0
    data["actuators"]["joints"]["tool_joint"] = {"type": "position", "kp": 1.0, "source": "assumed"}
    errors = errors_of(tmp_path, data)
    assert any("joints.elbo_joint: no joint 'elbo_joint' in the URDF; did you mean elbow_joint" in e for e in errors)
    assert any("joints.yaw_joint: the URDF joint is continuous" in e for e in errors)
    assert any("home.elbow_joint: 2.2 is outside the effective limits [-2.0, 2.0]" in e for e in errors)
    assert any("home.tool_joint: the URDF joint is fixed" in e for e in errors)
    assert any("actuators.joints.tool_joint" in e for e in errors)


def test_missing_urdf_is_not_cross_checked_yet(tmp_path, data):
    data["urdf"] = "urdf/not_exported_yet.urdf"
    spec = load_spec(write(tmp_path, data))
    assert not spec.urdf_path.exists()


def test_malformed_urdf_xml(tmp_path, data):
    path = write(tmp_path, data)
    urdf = path.parent / data["urdf"]
    urdf.write_text("<robot", encoding="utf-8")
    with pytest.raises(SpecError) as caught:
        load_spec(path)
    assert caught.value.path == path
    assert str(urdf) in caught.value.errors[0]
    assert "line 1, column 0" in caught.value.errors[0]


@pytest.mark.parametrize(("joint_xml", "message"), [
    ('<child link="tip"/>', '<parent> is missing'),
    ('<parent link="base"/>', '<child> is missing'),
    ('<parent/><child link="tip"/>', '<parent>: expected a non-empty link attribute, got None'),
    ('<parent link="base"/><child link="tip"/><limit lower="low"/>', "<limit> lower: expected a number, got 'low'"),
    ('<parent link="base"/><child link="tip"/><mimic multiplier="bad"/>', "<mimic> multiplier: expected a number, got 'bad'"),
])
def test_bad_urdf_joint(tmp_path, data, joint_xml, message):
    path = write(tmp_path, data)
    urdf = path.parent / data["urdf"]
    urdf.write_text(f'<robot><joint name="hinge" type="revolute">{joint_xml}</joint></robot>', encoding="utf-8")
    with pytest.raises(ValueError) as caught:
        read_urdf(urdf)
    assert "URDF joint 'hinge'" in str(caught.value)
    assert message in str(caught.value)
    with pytest.raises(SpecError) as spec_error:
        load_spec(path)
    assert spec_error.value.errors == [f"urdf: {urdf}: {caught.value}"]


def test_zero_offset_shifts_urdf_limits_only(data):
    from twin_pipeline.spec import TwinSpec
    data["joints"]["pitch_joint"] = {"zero_offset": 0.1, "source": "assumed"}
    data["joints"]["elbow_joint"]["zero_offset"] = 0.5
    spec = TwinSpec(EXAMPLE, data)
    urdf = read_urdf(EXAMPLE.parent / "urdf" / "arm_demo.urdf")
    lower, upper = spec.limits("pitch_joint", urdf)  # URDF [-1.57, 1.57] in the twin's coordinate
    assert lower == pytest.approx(-1.67) and upper == pytest.approx(1.47)
    assert spec.limits("elbow_joint", urdf) == (-2.0, 2.0)  # twin.yaml limits are already in the twin's coordinate
    data["home"]["pitch_joint"] = 1.5
    assert any("home.pitch_joint: 1.5 is outside the effective limits" in e for e in check_against_urdf(spec, urdf))


def test_override_merged_with_urdf_limits(data):
    spec_data = copy.deepcopy(data)
    spec_data["joints"]["pitch_joint"] = {"lower": 2.0, "source": "assumed"}
    from twin_pipeline.spec import TwinSpec
    spec = TwinSpec(EXAMPLE, spec_data)
    errors = check_against_urdf(spec, read_urdf(EXAMPLE.parent / "urdf" / "arm_demo.urdf"))
    assert any("effective lower 2.0 is above effective upper 1.57" in e for e in errors)
