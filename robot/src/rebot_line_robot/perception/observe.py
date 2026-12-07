"""Observe one live D405 or replayed RGB-D frame and locate detected instances."""

import argparse
from contextlib import redirect_stdout
from dataclasses import dataclass, replace
from functools import cached_property
import json
from pathlib import Path
import sys
from xml.etree.ElementTree import ParseError

import numpy as np
import yaml

from ..geometry import base_from_wrist, fixed_transform
from ..joint_feedback import STATIC_HOST_BRACKET, JointReadWindow, static_pose
from .localization import DepthWindow, locate_mask
from .realsense import capture_d405
from .rgbd import RgbdFrame, WristPose, load_replay, save_frame
from .yolo import YoloConfig, YoloDetector


def base_transform(
    frame: RgbdFrame,
    pose: WristPose | None,
    camera_profile: Path,
    arm_profile: Path,
    max_skew_s: float,
) -> tuple[np.ndarray | None, str]:
    if pose is None or frame.frame_t_s is None:
        return None, "no_synchronized_pose"
    static_bracket = frame.timestamp_kind == "host_receipt" and pose.method == STATIC_HOST_BRACKET
    if frame.timestamp_kind != "synchronized_capture" and not static_bracket:
        return None, "no_synchronized_pose"
    if not np.isfinite([frame.frame_t_s, pose.t_s]).all():
        return None, "invalid_timestamp"
    if abs(frame.frame_t_s - pose.t_s) > max_skew_s:
        return None, "pose_too_far_from_frame"
    transform, status = nominal_base_transform(frame, pose, camera_profile, arm_profile)
    return transform, "nominal_urdf_static_replay" if transform is not None and static_bracket else status


def nominal_base_transform(
    frame: RgbdFrame, pose: WristPose, camera_profile: Path, arm_profile: Path,
) -> tuple[np.ndarray | None, str]:
    camera = read_config(camera_profile)
    arm = read_config(arm_profile)
    if frame.camera_model != camera["model"] or frame.optical_frame != camera["optical_frame"]:
        return None, "camera_profile_mismatch"
    if camera.get("serial") is not None and frame.serial != str(camera["serial"]):
        return None, "camera_serial_mismatch"
    if pose.joint_names != arm["joint_names"]:
        return None, "joint_order_mismatch"
    if pose.q_rad.shape != (len(arm["joint_names"]),) or not np.isfinite(pose.q_rad).all():
        return None, "invalid_joint_pose"

    wrist_from_optical = fixed_transform(
        camera_profile.parent / camera["wrist_urdf"], arm["wrist_frame"], camera["optical_frame"],
    )
    base_from_mount = base_from_wrist(
        (arm_profile.parent / arm["urdf"]).resolve(), arm["base_frame"], arm["wrist_frame"],
        pose.joint_names, pose.q_rad,
    )
    return base_from_mount @ wrist_from_optical, "nominal_urdf"


def read_config(path: Path) -> dict:
    with path.open(encoding="utf-8") as file:
        result = yaml.safe_load(file)
    if not isinstance(result, dict):
        raise ValueError(f"expected a configuration mapping in {path}")
    return result


@dataclass(frozen=True)
class LiveWristFrame:
    frame: RgbdFrame
    base_from_optical: np.ndarray | None
    base_status: str
    feedback: dict | None = None
    joints_rad: np.ndarray | None = None


class WristObserver:
    """Observe a configured source, reusing one lazily loaded detector."""

    def __init__(
        self, config: Path, *, replay: Path | None = None,
        camera_profile: Path | None = None, arm_profile: Path | None = None,
        pick_target: str | None = None,
    ) -> None:
        self.config_path = config.resolve()
        if camera_profile is None and (replay is None or arm_profile is not None):
            raise ValueError("--camera-profile is required for live or pose-paired observation")
        self.replay = replay
        self.camera_profile = camera_profile
        self.arm_profile = arm_profile
        self.yolo = YoloConfig.load(config)
        settings = read_config(config)
        focus_pick_target = settings["yolo"].get("focus_pick_target", False)
        if not isinstance(focus_pick_target, bool):
            raise ValueError("yolo.focus_pick_target must be a boolean")
        self.detector_config = self.yolo
        inside_box = settings.get("placement", {}).get("mode", "inside_box") == "inside_box"
        if pick_target is not None and focus_pick_target and inside_box:
            target = pick_target.strip().casefold()
            labels = tuple(label for label in self.yolo.classes if label.casefold() in {target, "box"})
            if target == "box" or len(labels) != 2 or {label.casefold() for label in labels} != {target, "box"}:
                raise ValueError("focused detection requires a configured target and box")
            self.detector_config = replace(
                self.yolo, classes=labels,
                class_confidence={label: value for label, value in self.yolo.class_confidence.items() if label in labels},
                text_prompts={label: value for label, value in self.yolo.text_prompts.items() if label in labels},
                require_complete_labels=tuple(label for label in self.yolo.require_complete_labels if label in labels),
            )
        self.grasp_preview_config = dict(settings.get("grasp_preview", {}))
        # Bound tasks declare insertion only once. A standalone endpoint preview
        # uses the first full-path candidate; explicit legacy preview values remain valid.
        if "insertion_depth_m" not in self.grasp_preview_config and settings.get("scene_clearance", {}).get("insertion_candidates_m"):
            self.grasp_preview_config["insertion_depth_m"] = settings["scene_clearance"]["insertion_candidates_m"][0]
        self.gripper_rs_config = settings.get("gripper_rs", {})
        self.box_place_preview_config = settings.get("box_place_preview", {})
        localization = settings["localization"]
        self.limits = DepthWindow(
            float(localization["min_depth_m"]), float(localization["max_depth_m"]),
            int(localization["min_depth_pixels"]),
        )
        self.max_skew = float(localization["max_pose_skew_s"])
        if not 0 <= self.max_skew < float("inf"):
            raise ValueError("max_pose_skew_s must be finite and nonnegative")
        if replay is None and arm_profile is not None:
            self.max_static_distance = float(localization["max_static_sample_distance_s"])
            self.max_static_change = float(localization["max_static_joint_change_rad"])
            if any(not 0 < limit < float("inf") for limit in (self.max_static_distance, self.max_static_change)):
                raise ValueError("static feedback limits must be finite and positive")

    @cached_property
    def detector(self) -> YoloDetector:
        return YoloDetector(self.detector_config)

    def capture_replay(self) -> LiveWristFrame:
        if self.replay is None:
            raise ValueError("replay capture requires a recorded frame")
        frame, pose = load_replay(self.replay)
        if self.arm_profile is None:
            return LiveWristFrame(frame, None, "not_requested")
        transform, status = base_transform(frame, pose, self.camera_profile, self.arm_profile, self.max_skew)
        return LiveWristFrame(frame, transform, status, joints_rad=pose.q_rad if pose is not None and transform is not None else None)

    def capture_live(self, *, capture=None) -> LiveWristFrame:
        if self.replay is not None:
            raise ValueError("live wrist capture requires the real camera source")
        if capture is None:
            camera = read_config(self.camera_profile)

            def capture(window=None):
                return capture_d405(camera, pose_sampling=window)

        if self.arm_profile is None:
            return LiveWristFrame(capture(), None, "no_synchronized_pose")

        arm = read_config(self.arm_profile)
        joint_names = arm["joint_names"]
        window = JointReadWindow(self.arm_profile.parent / arm["hardware_config"], joint_names)
        frame = capture(window)
        if window.error is not None or window.before is None or window.after is None:
            return LiveWristFrame(frame, None, "joint_feedback_unavailable", {"error": window.error, "source": window.source})

        q, status, diagnostics = static_pose(
            window.before, window.after, frame.frame_t_s, self.max_static_distance, self.max_static_change,
        )
        diagnostics["source"] = window.source
        if q is None:
            return LiveWristFrame(frame, None, status, diagnostics)
        transform, status = nominal_base_transform(
            frame, WristPose(q, joint_names, frame.frame_t_s), self.camera_profile, self.arm_profile,
        )
        return LiveWristFrame(
            frame, transform, "nominal_urdf_static" if transform is not None else status, diagnostics, q,
        )

    def save_live_capture(self, path: Path, sample: LiveWristFrame) -> None:
        pose = None
        if sample.base_status == "nominal_urdf_static":
            names = read_config(self.arm_profile)["joint_names"]
            pose = WristPose(sample.joints_rad, names, sample.frame.frame_t_s, STATIC_HOST_BRACKET)
        save_frame(path, sample.frame, pose)

    def observe(self, target: str | None = None, *, save_capture: Path | None = None) -> tuple[dict, RgbdFrame]:
        requested = target.strip().casefold() if target is not None else None
        if requested is not None and requested not in {label.casefold() for label in self.yolo.classes}:
            raise ValueError(f"target {target!r} is not in the configured detector vocabulary")

        feedback = None
        if self.replay is None:
            sample = self.capture_live()
            frame, transform = sample.frame, sample.base_from_optical
            base_status, feedback = sample.base_status, sample.feedback
            source = "live_d405"
            if save_capture is not None:
                self.save_live_capture(save_capture, sample)
        else:
            sample = self.capture_replay()
            frame, transform, base_status = sample.frame, sample.base_from_optical, sample.base_status
            source = "rgbd_replay"

        objects = []
        for detection in self.detector.detect(frame.bgr):
            if requested is not None and detection.label.casefold() != requested:
                continue
            position, pixels = locate_mask(frame, detection.mask, self.limits)
            item = {
                "label": detection.label,
                "confidence": detection.confidence,
                "bbox_xyxy": detection.bbox_xyxy,
                "valid_depth_pixels": pixels,
                "status": "localized" if position is not None else "insufficient_depth",
                "camera_xyz_m": position.tolist() if position is not None else None,
            }
            if transform is not None and position is not None:
                item["base_xyz_m"] = (transform[:3, :3] @ position + transform[:3, 3]).tolist()
            objects.append(item)

        selection = "scene"
        if requested is not None:
            selection = "no_match" if not objects else "one_candidate" if len(objects) == 1 else "ambiguous"
        return {
            "source": source,
            "camera_model": frame.camera_model,
            "camera_serial": frame.serial,
            "optical_frame": frame.optical_frame,
            "frame_t_s": frame.frame_t_s if frame.frame_t_s is not None and np.isfinite(frame.frame_t_s) else None,
            "timestamp_kind": frame.timestamp_kind,
            "base_transform_status": base_status,
            "joint_feedback": feedback,
            "selection": selection,
            "detections": objects,
        }, frame


def add_source_options(parser: argparse.ArgumentParser) -> None:
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--replay", type=Path, help="color-aligned RGB-D NPZ recording")
    source.add_argument("--live", action="store_true", help="capture from a connected D405")
    parser.add_argument("--config", type=Path, required=True, help="grasp skill YAML")
    parser.add_argument("--camera-profile", type=Path, help="camera profile YAML")
    parser.add_argument("--arm-profile", type=Path, help="enable arm coordinates for static live or synchronized replay")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    add_source_options(parser)
    parser.add_argument("--save-frame", type=Path, help="save a live frame for replay")
    parser.add_argument("--target", help="filter by one exact detector class name")
    args = parser.parse_args()
    if args.save_frame and not args.live:
        parser.error("--save-frame requires --live")

    try:
        observer = WristObserver(
            args.config, replay=args.replay, camera_profile=args.camera_profile, arm_profile=args.arm_profile,
        )
        with redirect_stdout(sys.stderr):
            result, _ = observer.observe(args.target, save_capture=args.save_frame)
    except (ImportError, KeyError, OSError, ParseError, RuntimeError, TypeError, ValueError, yaml.YAMLError) as exc:
        parser.exit(1, f"{parser.prog}: {exc}\n")
    json.dump(result, sys.stdout, allow_nan=False)
    sys.stdout.write("\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
