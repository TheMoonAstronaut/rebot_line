from pathlib import Path

import numpy as np
import pytest
import yaml

from rebot_line_robot.perception.observe import read_config
from rebot_line_robot.skills.wrist_pick_and_place.object_relative_grasp import (
    apply_template, cylinder_lid_frame, load_template, relative_from_demonstration,
)
from rebot_line_robot.skills.wrist_pick_and_place.support_surface import validate_placement

CONFIG = Path(__file__).resolve().parents[1] / "configs/skills/wrist_place_on_top.yaml"


def test_demonstrated_relative_pose_reconstructs_recorded_encoder_pose():
    import pinocchio as pin
    from rebot_line_robot.sdk_trajectory_preview import PreviewKinematics
    settings = read_config(CONFIG)["cylinder_top_grasp"]
    relative, _ = load_template(settings, CONFIG)
    template = read_config((CONFIG.parent / settings["template_file"]).resolve())
    profile = CONFIG.parent.parent / "arm_rs_cola_top.yaml"
    arm = read_config(profile)
    model = pin.buildModelFromUrdf(str((profile.parent / arm["urdf"]).resolve()))
    actual = PreviewKinematics(model, arm["base_frame"], arm["wrist_frame"]).fk(np.array(template["reference_joint_q_rad"]))
    center = [.4587380382062979, -.16825548621330977, .14716096595330747]
    normal = [.008014855865811748, -.03406844212393556, .999387364006919]
    frame = cylinder_lid_frame(center, normal)
    np.testing.assert_allclose(apply_template(frame, relative), actual, atol=1e-12)
    np.testing.assert_allclose(relative_from_demonstration(center, normal, actual), relative, atol=1e-12)


def test_template_follows_object_translation_and_rotation():
    relative, _ = load_template(read_config(CONFIG)["cylinder_top_grasp"], CONFIG)
    frame = cylinder_lid_frame([.4, -.1, .17], [0, 0, 1])
    first = apply_template(frame, relative)
    turn = np.eye(4); angle = np.deg2rad(35)
    turn[:2, :2] = [[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]]
    turn[:3, 3] = [-.04, .06, .025]
    moved_frame = turn @ frame
    for yaw in (0, -15, 30):
        np.testing.assert_allclose(apply_template(moved_frame, relative, yaw),
                                   turn @ apply_template(frame, relative, yaw), atol=1e-12)
    assert np.linalg.norm(first[:3, 3] - apply_template(moved_frame, relative)[:3, 3]) > .05


@pytest.mark.parametrize("bad_matrix", [np.zeros((4, 4)), np.diag([1., 1, -1, 1]), np.full((4, 4), np.nan)])
def test_bad_template_rejected_before_motion(tmp_path, bad_matrix):
    config = read_config(CONFIG)
    path = tmp_path / "bad.yaml"
    path.write_text(yaml.safe_dump({"schema_version": 1, "object_frame": "lid_center_radial_x_normal_z",
                                    "object_from_tcp": bad_matrix.tolist()}))
    config["cylinder_top_grasp"]["template_file"] = str(path)
    with pytest.raises(ValueError):
        validate_placement(config, "red soda can", config_path=CONFIG)


def test_missing_template_rejected_before_motion(tmp_path):
    config = read_config(CONFIG)
    config["cylinder_top_grasp"]["template_file"] = str(tmp_path / "missing.yaml")
    with pytest.raises(ValueError, match="cannot read grasp template"):
        validate_placement(config, "red soda can", config_path=CONFIG)


def test_proper_rotation_with_old_downward_plane_semantics_is_rejected(tmp_path):
    config = read_config(CONFIG)
    relative, _ = load_template(config["cylinder_top_grasp"], CONFIG)
    relative[:3, :3] = [[0, 0, 1], [0, 1, 0], [-1, 0, 0]]
    file = tmp_path / "wrong-plane.yaml"
    file.write_text(yaml.safe_dump({"schema_version": 1, "object_frame": "lid_center_radial_x_normal_z",
                                   "object_from_tcp": relative.tolist()}))
    config["cylinder_top_grasp"]["template_file"] = str(file)
    with pytest.raises(ValueError, match="XY plane"):
        validate_placement(config, "red soda can", config_path=CONFIG)
