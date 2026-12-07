import json
from pathlib import Path
import runpy
import subprocess
import sys

import cv2
import numpy as np
import pinocchio as pin
import pytest
import yaml

from rebot_line_robot.geometry import fixed_transform
from rebot_line_robot.perception.observe import read_config
from rebot_line_robot.sdk_trajectory_preview import PreviewKinematics


ROOT = Path(__file__).resolve().parents[2]
ANALYZE = runpy.run_path(str(ROOT / "robot/scripts/commissioning/analyze_grasp_demonstration.py"))["analyze"]


def teaching_record(tmp_path, *, moving=False, frame_t=10.):
    arm_path = ROOT / "robot/configs/arm_rs_cola_top.yaml"
    camera_path = ROOT / "robot/configs/cameras/d405.yaml"
    arm, camera = read_config(arm_path), read_config(camera_path)
    model = pin.buildModelFromUrdf(str((arm_path.parent / arm["urdf"]).resolve()))
    kin = PreviewKinematics(model, arm["base_frame"], arm["wrist_frame"])
    q = np.array([0., 1.3, 1.74, -1.39, 0., 0., 2.])
    transform = kin.fk(q[:6]) @ fixed_transform(camera_path.parent / camera["wrist_urdf"],
                                                arm["wrist_frame"], camera["optical_frame"])
    K = np.array([[400., 0., 80.], [0., 400., 60.], [0., 0., 1.]])
    v, u = np.indices((120, 160))
    rays = np.stack(((u - 80) / 400, (v - 60) / 400, np.ones_like(u)), axis=-1)
    rays_world = rays @ transform[:3, :3].T
    plane_z = kin.fk(q[:6])[2, 3] + .025
    depth = ((plane_z - transform[2, 3]) / rays_world[:, :, 2]).astype(np.float32)
    names = arm["joint_names"] + ["gripper"]
    (tmp_path / "keyframes").mkdir()
    (tmp_path / "metadata.json").write_text(json.dumps({"joint_names": names,
        "host_monotonic_start_s": 9., "recording_id": "original-recording/capture"}))
    (tmp_path / "keyframes/frame-000010.json").write_text(json.dumps({"host_receipt_t_s": frame_t}))
    np.savez(tmp_path / "keyframes/frame-000010.npz", depth_m=depth, K=K, frame_t_s=frame_t)
    cv2.imwrite(str(tmp_path / "lid.png"), np.full(depth.shape, 255, np.uint8))
    rows = []
    for index, t in enumerate([9.98, 10.02]):
        values = q.copy()
        if moving and index == 1:
            values[5] += .01
        rows.append({"joint_samples": [{"joint": name, "request_t_s": t - .001,
            "reply_t_s": t + .001, "q_rad": float(value)} for name, value in zip(names, values)]})
    (tmp_path / "joint-sweeps.jsonl").write_text("".join(json.dumps(row) + "\n" for row in rows))
    return arm_path, camera_path, q, plane_z


def test_teaching_analysis_uses_bracketed_encoders_and_transforms_the_observed_plane(tmp_path):
    arm, camera, q, z = teaching_record(tmp_path)
    report = ANALYZE(tmp_path, "frame-000010", tmp_path / "lid.png", arm, camera)
    np.testing.assert_allclose(report["q_rad"], q)
    np.testing.assert_allclose(report["fitted_lid_normal_base"], [0, 0, 1], atol=1e-5)
    assert report["lid_center_base_m"][2] == pytest.approx(z, abs=1e-6)
    assert report["recording_id"] == "original-recording/capture"


@pytest.mark.parametrize("moving,frame_t,reason", [(True, 10., "moving"), (False, 10.2, "bracketed")])
def test_teaching_analysis_refuses_moving_or_unbracketed_frames(tmp_path, moving, frame_t, reason):
    arm, camera, _, _ = teaching_record(tmp_path, moving=moving, frame_t=frame_t)
    with pytest.raises(ValueError, match=reason):
        ANALYZE(tmp_path, "frame-000010", tmp_path / "lid.png", arm, camera)


def test_export_preserves_the_recording_id_when_reference_is_in_a_candidate_directory(tmp_path):
    original = ROOT / ".agents/skills/rebot-grasp-teaching/assets/baseline/grasp-reference.json"
    reference = json.loads(original.read_text()); reference["recording_id"] = "original-recording/capture"
    candidate = tmp_path / "candidate"; candidate.mkdir()
    path = candidate / "reference.json"; path.write_text(json.dumps(reference))
    output = candidate / "template.yaml"
    subprocess.run([sys.executable, "-m", "rebot_line_robot.commissioning.extract_grasp_template",
                    "--reference", str(path), "--output", str(output)], check=True, capture_output=True)
    assert yaml.safe_load(output.read_text())["source"]["recording"] == "original-recording/capture"
