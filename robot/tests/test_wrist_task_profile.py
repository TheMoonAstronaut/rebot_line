"""Exercise the bound task entry and reject actual mixed configurations before IO."""
from pathlib import Path

import pytest
import yaml

from rebot_line_robot.perception.observe import WristObserver, read_config
from rebot_line_robot.wrist_task_profile import WristTaskProfile, task_runtime_evidence


ROOT = Path(__file__).resolve().parents[2]
PROFILE = ROOT / "robot/configs/tasks/soft_banana_inside_box.yaml"


def profile_copy(tmp_path, **changes):
    data = read_config(PROFILE)
    for key in ("arm", "camera", "workspace", "skill", "gripper"):
        data[key] = str((PROFILE.parent / data[key]).resolve())
    data.update(changes)
    path = tmp_path / "task.yaml"
    path.write_text(yaml.safe_dump(data))
    return path


def test_snapshot_keeps_model_binding_and_one_insertion_source_after_relocation(tmp_path):
    task = WristTaskProfile.load(PROFILE)
    paths = task.snapshot(tmp_path / "snapshot")
    observer = WristObserver(paths["skill"], replay=tmp_path / "not_opened.npz",
                             arm_profile=paths["arm"], camera_profile=paths["camera"])
    skill = read_config(paths["skill"])
    assert "insertion_depth_m" not in skill["grasp_preview"]
    assert observer.grasp_preview_config["insertion_depth_m"] == skill["scene_clearance"]["insertion_candidates_m"][0]
    evidence = task_runtime_evidence(observer, paths["skill"], paths["workspace"], task.target)
    assert evidence["models"]["finger_geometry_urdf"]["path"].endswith("assemblies/ReBot_Arm_RS_soft.urdf")
    assert evidence["control_tcp_frame"] == "gripper_end"
    assert evidence["grasp"]["contact_point_tool_x_m"] == .020
    assert evidence["calibration"]["contact_reference"]["status"] == "estimated_unverified"
    assert evidence["operating_joint_limits_deg"]["joint1"] == [-80, 80]
    with pytest.raises(FileExistsError):
        task.snapshot(tmp_path / "snapshot")


def test_standard_fingers_cannot_be_mixed_into_soft_task(tmp_path):
    path = profile_copy(tmp_path, arm=str(ROOT / "robot/configs/arm_rs.yaml"))
    with pytest.raises(ValueError, match="finger geometry differs"):
        WristTaskProfile.load(path)


def test_insertion_cannot_silently_differ_between_preview_and_execution(tmp_path):
    skill = read_config(ROOT / "robot/configs/skills/wrist_soft_banana_inside_box.yaml")
    for key in ("model", "text_encoder"):
        skill["yolo"][key] = str((ROOT / "robot/configs/skills" / skill["yolo"][key]).resolve())
    skill["grasp_preview"]["insertion_depth_m"] = .008
    path = tmp_path / "skill.yaml"
    path.write_text(yaml.safe_dump(skill))
    with pytest.raises(ValueError, match="insertion disagrees"):
        WristTaskProfile.load(profile_copy(tmp_path, skill=str(path)))


@pytest.mark.parametrize("key", ["skill", "workspace", "arm", "camera"])
def test_planner_receipt_rejects_modified_snapshot_inputs(tmp_path, key):
    task = WristTaskProfile.load(PROFILE)
    paths = task.snapshot(tmp_path / "snapshot")
    data = read_config(paths[key])
    if key == "skill":
        data["grasp_preview"]["contact_point_tool_x_m"] = .012
    elif key == "workspace":
        data["safety"]["table_z"] = 0.
    elif key == "arm":
        data["operating_joint_limits_deg"]["joint1"] = [-90, 90]
    else:
        data["optical_frame"] = "another_optical_frame"
    paths[key].write_text(yaml.safe_dump(data))
    observer = WristObserver(paths["skill"], replay=tmp_path / "not_opened.npz",
                             arm_profile=paths["arm"], camera_profile=paths["camera"])
    with pytest.raises(ValueError, match=f"runtime {key} config differs"):
        task_runtime_evidence(observer, paths["skill"], paths["workspace"], task.target)


@pytest.mark.parametrize("extra", [["--target", "yellow banana"], ["--arm-config", "arm.yaml"]])
def test_formal_entry_rejects_individual_overrides_before_constructing_drive(tmp_path, monkeypatch, extra):
    from rebot_line_robot import ready_session
    def forbidden(*args, **kwargs):
        pytest.fail("invalid task arguments reached hardware construction")
    monkeypatch.setattr(ready_session, "RsSixAxisDrive", forbidden)
    with pytest.raises(SystemExit) as raised:
        ready_session.main(["--task-profile", str(PROFILE), "--live", "--pick-place",
                            "--record-dir", str(tmp_path / "capture"), *extra])
    assert raised.value.code == 2


def test_formal_entry_binds_snapshot_before_drive_construction(tmp_path, monkeypatch):
    from rebot_line_robot import ready_session
    class ReachedHardwareBoundary(Exception): pass
    def boundary(hw_path, names):
        assert hw_path == ROOT / "sdk/reBotArm_control_py/config/rebotarm_rs.yaml"
        assert names == [f"joint{i}" for i in range(1, 7)]
        receipt = read_config(tmp_path / "capture-config/skill.yaml")["task_profile"]
        assert receipt["target"] == "yellow banana"
        assert receipt["models"]["finger_geometry_urdf"]["path"].endswith("ReBot_Arm_RS_soft.urdf")
        assert not (tmp_path / "capture").exists()
        raise ReachedHardwareBoundary
    monkeypatch.setattr(ready_session, "RsSixAxisDrive", boundary)
    with pytest.raises(ReachedHardwareBoundary):
        ready_session.main(["--task-profile", str(PROFILE), "--live", "--pick-place",
                            "--record-dir", str(tmp_path / "capture")])


def test_loaded_transport_rejects_uncommissioned_slide_before_drive_construction(tmp_path, monkeypatch, capsys):
    from rebot_line_robot import ready_session

    def forbidden(*args, **kwargs):
        pytest.fail("uncommissioned transport reached hardware construction")

    monkeypatch.setattr(ready_session, "RsSixAxisDrive", forbidden)
    slide = tmp_path / "slide.yaml"
    slide.write_text(yaml.safe_dump(dict(commissioned=False, registration_id="test", frame_id="line_x")))
    camera = tmp_path / "top.yaml"
    camera.write_text(yaml.safe_dump(dict(commissioned=True, registration_id="test", frame_id="line_x")))
    with pytest.raises(SystemExit) as raised:
        ready_session.main(["--task-profile", str(PROFILE), "--live", "--pick-place", "--execute-once",
                            "--record-dir", str(tmp_path / "capture"), "--transport-profile", str(slide),
                            "--transport-directory", str(tmp_path), "--transport-top-calibration", str(camera)])
    assert raised.value.code == 2
    assert "loaded_transport_not_commissioned" in capsys.readouterr().err
