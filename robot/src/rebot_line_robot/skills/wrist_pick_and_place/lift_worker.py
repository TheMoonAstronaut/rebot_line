"""Isolate wrist capture, inference and IK from the live CAN control process."""

import argparse
from contextlib import redirect_stdout
from dataclasses import replace
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np

from .lift_sequence import EMPTY_PICKUP_LOWER, EMPTY_RETURN_STAGES, LiftLeg
from .observation_pose import plan_observation_pose
from ...perception.observe import WristObserver, read_config
from .pick_place_preflight import prepare_pick_and_place, prepare_transport_release
from ...line_docking.transport import PLACEMENT_STAGES
from ...ready_motion import JointPath
from ...sdk_trajectory_preview import PreviewKinematics


LIFT_STAGES = ("pregrasp", "grasp", "lift", "lower", "retreat", "return_to_mechanical_zero")
PLACE_STAGES = ("pregrasp", "grasp", "lift", "transfer", "lower", "retreat", "return_to_mechanical_zero")
TRANSPORT_PICK_STAGES = ("pregrasp", "grasp", "lift", "transfer")
OBSERVATION_STAGES = ("backup_observation", "return_to_mechanical_zero")
BACKUP_OBSERVATION_READY = "backup_observation_plan_passed"
THREAD_LIMITS = {name: "1" for name in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS")}


def prepare_live_lift(
    arm: Path, config: Path, camera: Path, wrc: Path, held_q: np.ndarray, *, place: bool = False,
    observation: bool = False, allow_backup: bool = False, record_dir: Path | None = None,
    target: str = "yellow banana", transport_payload=None, transport_pick=False,
):
    command = [
        sys.executable, "-m", __name__, "--arm-profile", str(arm), "--config", str(config),
        "--camera-profile", str(camera), "--wrc-config", str(wrc), "--held-q", json.dumps(held_q.tolist()),
        "--target", target,
    ]
    if transport_pick:
        command.append("--transport-pick")
    elif place:
        command.append("--place")
    if observation:
        command.append("--backup-observation")
    if transport_payload is not None:
        command.extend(("--transport-payload", json.dumps(transport_payload, allow_nan=False)))
    if allow_backup:
        command.append("--allow-backup")
    if record_dir is not None:
        command.extend(("--record-dir", str(record_dir.resolve())))
    env = {**os.environ, **THREAD_LIMITS, "YOLO_OFFLINE": "true"}
    run = subprocess.run(command, env=env, capture_output=True, text=True, timeout=12)
    if run.returncode != 0:
        raise RuntimeError(f"lift worker failed: {run.stderr.strip().splitlines()[-1:] or run.returncode}")
    payload = json.loads(run.stdout)
    report = payload["report"]
    if report.get("source") != "live_d405":
        raise RuntimeError("live lift requires a fresh D405 frame from the worker")
    if report.get("target", "").strip().casefold() != target.strip().casefold():
        raise RuntimeError("lift worker returned a plan for a different target")
    expected = ("transport_release_preflight_passed" if transport_payload is not None else
                "observation_pose_preview_passed" if observation else
                "trajectory_preflight_passed" if place or transport_pick else "lift_plan_passed")
    automatic_backup = place and allow_backup and report["status"] == BACKUP_OBSERVATION_READY
    if report["status"] != expected and not automatic_backup:
        return report, {}, None
    legs = reconstruct_plan(payload["legs"], held_q, arm, wrc, place=place, observation=observation or automatic_backup,
                            transport_release=transport_payload is not None, transport_pick=transport_pick)
    load = None
    if report.get("payload") is not None:
        from ...payload_gravity import PayloadGravity, validate_payload
        from reBotArm_control_py.kinematics import load_robot_model
        configured = read_config(config)
        validate_payload(configured)
        for key in ("mass_kg", "mass_uncertainty_kg", "source"):
            if report["payload"].get(key) != configured.get("payload", {}).get(key):
                raise RuntimeError("worker payload differs from the current task configuration")
        profile = read_config(arm)
        model = load_robot_model(str((arm.parent / profile["urdf"]).resolve()))
        load = PayloadGravity(model, profile["wrist_frame"], report["payload"]["mass_kg"],
                              report["payload"]["center_tcp_m"])
    elif read_config(config).get("payload") is not None and report["status"] == expected:
        raise RuntimeError("worker omitted the current task payload")
    return report, legs, load


def prepare_place_plan(observer, config, wrc, held_q, save_capture, *, allow_backup, target="yellow banana",
                       transport_pick=False):
    if not allow_backup:
        return prepare_pick_and_place(observer, target, config, wrc, held_q=held_q, save_capture=save_capture,
                                      transport_pick=transport_pick)

    sample = observer.capture_replay() if observer.replay is not None else observer.capture_live()
    detections = observer.detector.detect(sample.frame.bgr) if sample.base_from_optical is not None else None
    report, legs = prepare_pick_and_place(observer, target, config, wrc, held_q=held_q, save_capture=save_capture,
                                          sample=sample, detections=detections, transport_pick=transport_pick)
    if report["status"] != "no_pick_and_place_with_verified_clearance" or not report["observation_fallback"]["eligible"]:
        return report, legs

    edge = report["observation_fallback"].get("cause") == "target_near_image_edge"
    pitch = read_config(config)["observation_fallback"].get("edge_pitch_offset_deg") if edge else None
    backup_path_options = {"pitch_offset_deg": pitch} if pitch is not None else {}
    backup, backup_legs = plan_observation_pose(observer, target, config, wrc, held_q=held_q,
                                               sample=sample, detections=detections, **backup_path_options)
    report["backup_plan"] = backup
    if backup["status"] != "observation_pose_preview_passed":
        return report, {}

    target_visibility = backup["projected_visibility"]["target"]
    box = backup["projected_visibility"]["box"]
    box_view_ok = (box["backup"]["visible_fraction"] >= .98 if edge
                   else box["backup"]["distance_p10_px"] >= box["recorded"]["distance_p10_px"])
    if (target_visibility["backup"]["distance_p10_px"] <= target_visibility["recorded"]["distance_p10_px"]
            or target_visibility["backup"]["visible_fraction"] < target_visibility["recorded"]["visible_fraction"]
            or not box_view_ok):
        backup["status"] = "observation_visibility_not_improved"
        return report, {}
    report["status"] = BACKUP_OBSERVATION_READY
    return report, backup_legs


def reconstruct_plan(
    encoded: dict, held_q: np.ndarray, arm_profile: Path, wrc_config: Path, *, place: bool = False,
    observation: bool = False, transport_release: bool = False, transport_pick=False,
) -> dict[str, LiftLeg]:
    # Load the configured project SDK before WRC's adapter.
    from reBotArm_control_py.kinematics import load_robot_model
    from wrc_demo.config import Cfg
    from wrc_demo.safety.harness import SafetyHarness, SafetyLimits

    stages = (PLACEMENT_STAGES if transport_release else OBSERVATION_STAGES if observation else
              TRANSPORT_PICK_STAGES + EMPTY_RETURN_STAGES if transport_pick else
              PLACE_STAGES + EMPTY_RETURN_STAGES if place else LIFT_STAGES)
    if place and EMPTY_PICKUP_LOWER in encoded:
        stages = (*stages, EMPTY_PICKUP_LOWER)
    if set(encoded) != set(stages):
        raise ValueError("lift worker did not return all required trajectory stages")
    arm = read_config(arm_profile)
    model = load_robot_model(str((arm_profile.parent / arm["urdf"]).resolve()))
    from ...operating_limits import apply_operating_limits
    apply_operating_limits(model, arm)
    kinematics = PreviewKinematics(model, arm["base_frame"], arm["wrist_frame"])
    limits = SafetyLimits.from_config(Cfg(read_config(wrc_config)["safety"]))
    cap = float(arm["ready_pose"]["commissioning_max_joint_velocity_rad_s"])
    legs = {}
    previous = held_q
    for name in stages:
        if name == EMPTY_RETURN_STAGES[0]:
            previous = legs["grasp"].path.points[-1]
        if name == EMPTY_PICKUP_LOWER:
            previous = legs['lift'].path.points[-1]
        raw = encoded[name]
        path = JointPath(raw["points"], raw["period_s"])
        if not np.array_equal(path.points[0], previous):
            raise ValueError(f"discontinuous lift worker trajectory at {name}")
        if name == EMPTY_PICKUP_LOWER and not np.array_equal(path.points[-1], legs['grasp'].path.points[-1]):
            raise ValueError('empty pickup rollback must end at the checked grasp pose')
        if np.max(np.abs(np.diff(path.points, axis=0))) / path.period_s > cap + 1e-12:
            raise ValueError(f"lift worker trajectory exceeds the commissioning cap at {name}")
        to_zero = name.endswith("return_to_mechanical_zero")
        stage_limits = replace(limits, joint_margin=0.0) if to_zero else limits
        legs[name] = LiftLeg(path, SafetyHarness(stage_limits, kinematics))
        previous = path.points[-1]
        if to_zero and np.any(previous):
            raise ValueError("lift worker trajectory must end at mechanical zero")
    return legs


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arm-profile", type=Path, required=True)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--camera-profile", type=Path, required=True)
    parser.add_argument("--wrc-config", type=Path, required=True)
    parser.add_argument("--held-q", required=True)
    parser.add_argument("--target", default="yellow banana", help="exact configured object label")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--place", action="store_true", help="plan the full wrist pick and place")
    mode.add_argument("--transport-pick", action="store_true", help="plan the pickup and carry pose at the pick dock")
    mode.add_argument("--backup-observation", action="store_true", help="plan an observation-only wrist move")
    mode.add_argument("--transport-payload", help="checked tool-frame envelope for a post-docking drop")
    parser.add_argument("--allow-backup", action="store_true", help="allow one checked backup observation when the grasp band is occluded")
    parser.add_argument("--replay", type=Path, help="exercise the worker without a live camera")
    parser.add_argument("--record-dir", type=Path, help="new directory for the exact RGB-D frame and plan")
    args = parser.parse_args()
    if args.record_dir is not None and not (args.place or args.transport_pick or args.backup_observation
                                           or args.transport_payload is not None):
        parser.error("--record-dir requires a placement or observation plan")
    if args.allow_backup and not (args.place or args.transport_pick):
        parser.error("--allow-backup requires a pick-and-place or transport pickup plan")

    os.nice(8)
    import cv2
    import torch

    cv2.setNumThreads(1)
    torch.set_num_threads(1)
    torch.set_num_interop_threads(1)
    with redirect_stdout(sys.stderr):
        observer = WristObserver(args.config, replay=args.replay, camera_profile=args.camera_profile, arm_profile=args.arm_profile,
                                 pick_target=args.target if args.place or args.transport_pick or args.backup_observation
                                 or args.transport_payload else None)
        target = validate_target(args.target, observer.yolo.classes)
        _ = observer.detector  # Warm the detector before sampling the live frame.
        held_q = np.asarray(json.loads(args.held_q))
        capture = None
        if args.record_dir is not None:
            args.record_dir.mkdir(parents=True)
            capture = args.record_dir / "wrist-scene.npz"
            if args.replay is not None:
                shutil.copyfile(args.replay, capture)
                capture = None
        if args.transport_payload is not None:
            report, legs = prepare_transport_release(observer, target, args.config, args.wrc_config, held_q,
                                                     json.loads(args.transport_payload), save_capture=capture)
        elif args.transport_pick:
            report, legs = prepare_place_plan(observer, args.config, args.wrc_config, held_q, capture,
                                              allow_backup=args.allow_backup, target=target, transport_pick=True)
        elif args.place:
            report, legs = prepare_place_plan(observer, args.config, args.wrc_config, held_q, capture,
                                             allow_backup=args.allow_backup, target=target)
        elif args.backup_observation:
            report, legs = plan_observation_pose(observer, target, args.config, args.wrc_config,
                                                 held_q=held_q, save_capture=capture)
        else:
            from ...commissioning.lift_preflight import prepare_lift_trial

            report, legs, _ = prepare_lift_trial(observer, target, args.config, args.wrc_config, held_q=held_q)
    report["target"] = target
    payload = {
        "report": report,
        "legs": {name: {"period_s": leg.path.period_s, "points": leg.path.points.tolist()} for name, leg in legs.items()},
    }
    if args.record_dir is not None:
        report["record_dir"] = str(args.record_dir.resolve())
        record = {**payload, "held_q_rad": held_q.tolist()}
        (args.record_dir / "preflight.json").write_text(json.dumps(record, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps(payload, allow_nan=False))
    return 0


def validate_target(target: str, labels) -> str:
    normalized = target.strip().casefold()
    for label in labels:
        if label.casefold() == normalized and normalized != "box":
            return label
    raise ValueError("target must be an exact configured detector label other than box")


if __name__ == "__main__":
    raise SystemExit(main())
