"""Inspect a stationary teaching keyframe with an explicit lid-interior mask. Offline only."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import pinocchio as pin

from rebot_line_robot.geometry import fixed_transform
from rebot_line_robot.perception.observe import read_config
from rebot_line_robot.sdk_trajectory_preview import PreviewKinematics


def analyze(record_dir, keyframe, mask_path, arm_path, camera_path):
    arm, camera = read_config(arm_path), read_config(camera_path)
    metadata = json.loads((record_dir / "metadata.json").read_text())
    frame_meta = json.loads((record_dir / "keyframes" / (keyframe + ".json")).read_text())
    from rebot_line_robot.commissioning.leader_capture import teaching_provenance
    provenance = teaching_provenance(metadata, frame_meta)
    timestamp = frame_meta["host_receipt_t_s"]
    names = metadata["joint_names"]
    if names[:6] != arm["joint_names"]:
        raise ValueError("recorded joint order differs from the arm profile")
    series = {name: [] for name in names}
    for line in (record_dir / "joint-sweeps.jsonl").read_text().splitlines():
        row = json.loads(line)
        for sample in row.get("joint_samples", []):
            if "q_rad" in sample:
                series[sample["joint"]].append(((sample["request_t_s"] + sample["reply_t_s"]) / 2,
                                                sample["q_rad"]))
        if row.get("source") == "passive_only":
            for name, sample in row.get("latest", {}).items():
                if name in series and sample is not None:
                    series[name].append((sample["t_s"], sample["q_rad"]))
    q, brackets = [], {}
    for name in names:
        samples = np.asarray(sorted(set(series[name])), dtype=float)
        if samples.ndim != 2 or samples.shape[1] != 2 or not np.isfinite(samples).all():
            raise ValueError(f"missing finite feedback for {name}")
        after = int(np.searchsorted(samples[:, 0], timestamp))
        if not 0 < after < len(samples):
            raise ValueError(f"frame is not bracketed by {name} samples")
        a, b = samples[after - 1], samples[after]
        if max(timestamp - a[0], b[0] - timestamp) > .10:
            raise ValueError(f"frame/feedback skew exceeds 100 ms for {name}")
        if abs(b[1] - a[1]) > .003:
            raise ValueError(f"keyframe is moving for {name}; choose a held teaching pose")
        q.append(float(np.interp(timestamp, [a[0], b[0]], [a[1], b[1]])))
        brackets[name] = {"before_s": float(a[0]), "after_s": float(b[0]), "span_rad": float(abs(b[1] - a[1]))}
    model = pin.buildModelFromUrdf(str((arm_path.parent / arm["urdf"]).resolve()))
    kin = PreviewKinematics(model, arm["base_frame"], arm["wrist_frame"])
    tcp = kin.fk(np.asarray(q[:6]))
    optical = tcp @ fixed_transform(camera_path.parent / camera["wrist_urdf"],
                                    arm["wrist_frame"], camera["optical_frame"])
    with np.load(record_dir / "keyframes" / (keyframe + ".npz"), allow_pickle=False) as frame:
        depth, K = frame["depth_m"], frame["K"]
        if abs(float(frame["frame_t_s"]) - timestamp) > .001:
            raise ValueError("RGB-D and keyframe metadata timestamps differ")
    mask = cv2.imread(str(mask_path), cv2.IMREAD_GRAYSCALE)
    if mask is None or mask.shape != depth.shape:
        raise ValueError("inspected lid-interior mask must match the recorded image size")
    valid = (mask > 0) & np.isfinite(depth) & (depth > .07) & (depth < .65)
    v, u = np.nonzero(valid); z = depth[v, u]
    if len(z) < 120:
        raise ValueError("insufficient observed lid depth")
    points = np.c_[(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z]
    points = points @ optical[:3, :3].T + optical[:3, 3]
    rng = np.random.default_rng(19)
    working = points[rng.choice(len(points), min(2400, len(points)), replace=False)]
    best = np.zeros(len(working), bool)
    for _ in range(180):
        a, b, c = working[rng.choice(len(working), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        if np.linalg.norm(normal) < 1e-8:
            continue
        normal /= np.linalg.norm(normal)
        inside = np.abs((working - a) @ normal) < .003
        if inside.sum() > best.sum():
            best = inside
    if best.sum() < max(100, .75 * len(working)):
        raise ValueError("lid-interior mask lacks a dominant measured plane")
    center = working[best].mean(0)
    _, _, axes = np.linalg.svd(working[best] - center, full_matrices=False)
    normal = axes[-1]
    if normal[2] < 0:
        normal = -normal
    if normal[2] < np.cos(np.deg2rad(15)) or np.any(np.ptp(working[best, :2], axis=0) < .015):
        raise ValueError("lid tilt or observed span is outside the supported cylinder template")
    return {**provenance, "keyframe": keyframe,
            "recording_id": metadata.get("recording_id", record_dir.resolve().name),
            "host_t_s": timestamp, "seconds_from_record_start": timestamp - metadata["host_monotonic_start_s"],
            "q_rad": q, "joint_names": names, "joint_frame_alignment": "software midpoint-time interpolation",
            "joint_brackets": brackets, "tcp_base_matrix_nominal_urdf": tcp.tolist(),
            "lid_center_base_m": center.tolist(), "fitted_lid_normal_base": normal.tolist(),
            "lid_fit_inliers": int(best.sum()), "lid_fit_samples": len(working),
            "lid_mask_source": str(mask_path.resolve()),
            "tool_XY_plane_to_lid_deg": float(np.rad2deg(np.arccos(np.clip(abs(tcp[:3, 2] @ normal), 0, 1))))}


def main():
    root = Path(__file__).resolve().parents[3]
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--record-dir", type=Path, required=True)
    p.add_argument("--keyframe", required=True)
    p.add_argument("--lid-mask", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--arm-profile", type=Path, default=root / "robot/configs/arm_rs_cola_top.yaml")
    p.add_argument("--camera-profile", type=Path, default=root / "robot/configs/cameras/d405.yaml")
    args = p.parse_args()
    if args.output.exists():
        p.error("output must be a new file")
    report = analyze(args.record_dir, args.keyframe, args.lid_mask, args.arm_profile.resolve(), args.camera_profile.resolve())
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x") as output:
        json.dump(report, output, indent=2)
    print(json.dumps({"source": "offline_demonstration", "output": str(args.output.resolve()),
                      "keyframe": args.keyframe, "plane_angle_deg": report["tool_XY_plane_to_lid_deg"]}))


if __name__ == "__main__":
    main()
