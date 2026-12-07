"""Aligned, rectified color and depth in meters."""

from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class RgbdFrame:
    bgr: np.ndarray
    depth_m: np.ndarray
    intrinsics: np.ndarray
    optical_frame: str | None = None
    camera_model: str | None = None
    frame_t_s: float | None = None
    timestamp_kind: str | None = None
    serial: str | None = None
    capture_metadata: dict | None = None

    def __post_init__(self) -> None:
        if self.bgr.ndim != 3 or self.bgr.shape[-1] != 3 or self.bgr.dtype != np.uint8 or not self.bgr.size:
            raise ValueError("rgb must be a non-empty uint8 BGR image")
        if self.depth_m.shape != self.bgr.shape[:2] or self.depth_m.dtype.kind != "f":
            raise ValueError("depth_m must be floating-point meters on the color pixel grid")
        k = self.intrinsics
        if k.shape != (3, 3) or not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0:
            raise ValueError("K must be a finite pinhole intrinsic matrix")
        if not np.allclose(k[2], [0, 0, 1]) or not np.allclose([k[0, 1], k[1, 0]], 0):
            raise ValueError("K must use a rectified, zero-skew pixel grid")


@dataclass(frozen=True)
class WristPose:
    q_rad: np.ndarray
    joint_names: list[str]
    t_s: float
    method: str | None = None


def load_replay(path: Path) -> tuple[RgbdFrame, WristPose | None]:
    """Read WRC's RGB-D recording format, with optional synchronized pose."""
    with np.load(path, allow_pickle=False) as payload:
        frame = RgbdFrame(
            payload["rgb"], payload["depth_m"], payload["K"],
            optical_frame=payload["optical_frame"].item() if "optical_frame" in payload else None,
            camera_model=payload["camera_model"].item() if "camera_model" in payload else None,
            frame_t_s=float(payload["frame_t_s"].item()) if "frame_t_s" in payload else None,
            timestamp_kind=payload["timestamp_kind"].item() if "timestamp_kind" in payload else None,
            serial=payload["serial"].item() if "serial" in payload else None,
            capture_metadata=json.loads(payload["capture_metadata_json"].item()) if "capture_metadata_json" in payload else None,
        )
        pose = None
        pose_keys = {"q_rad", "joint_names", "pose_t_s"}
        if pose_keys.intersection(payload.files):
            if not pose_keys.issubset(payload.files):
                raise ValueError("replay pose requires q_rad, joint_names and pose_t_s")
            pose = WristPose(
                payload["q_rad"], payload["joint_names"].tolist(), float(payload["pose_t_s"].item()),
                payload["pose_method"].item() if "pose_method" in payload else None,
            )
        return frame, pose


def save_frame(path: Path, frame: RgbdFrame, pose: WristPose | None = None) -> None:
    metadata = {
        "camera_model": frame.camera_model, "serial": frame.serial,
        "optical_frame": frame.optical_frame, "frame_t_s": frame.frame_t_s,
        "timestamp_kind": frame.timestamp_kind,
    }
    if pose is not None:
        metadata.update(q_rad=pose.q_rad, joint_names=pose.joint_names, pose_t_s=pose.t_s, pose_method=pose.method)
    if frame.capture_metadata is not None:
        metadata["capture_metadata_json"] = json.dumps(frame.capture_metadata, allow_nan=False)
    with path.open("wb") as file:
        np.savez_compressed(
            file, rgb=frame.bgr, depth_m=frame.depth_m, K=frame.intrinsics,
            **{key: value for key, value in metadata.items() if value is not None},
        )
