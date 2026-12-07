"""Locate a previously detected destination from a fresh stationary top-camera frame."""

import json
from pathlib import Path

import cv2
import numpy as np

from ..perception.rgbd import load_replay
from ..perception.yolo import Detection
from .vision import observe_objects


def track_box(frame, reference_dir: Path, calibration):
    reference, _ = load_replay(reference_dir / "frame.npz")
    saved = json.loads((reference_dir / "objects.json").read_text())
    anchors = [d for d in saved["detections"] if d["label"] == "box"]
    observations = [o for o in saved["observations"] if o["label"] == "box" and o["status"] == "unique"]
    if saved.get("source") != "live_top" or len(anchors) != 1 or len(observations) != 1:
        raise ValueError("box tracking needs one previously detected live destination")
    anchor = observations[0]
    if (anchor.get("source") != "live_top" or anchor["captured_at_s"] != reference.frame_t_s
            or frame.frame_t_s is None or anchor["camera_serial"] != frame.serial
            or anchor["registration_id"] != calibration["registration_id"]
            or calibration.get("projection_mode") != "reference_plane" or frame.frame_t_s <= reference.frame_t_s
            or reference.bgr.shape != frame.bgr.shape or not np.allclose(reference.intrinsics, frame.intrinsics)):
        raise ValueError("box tracking reference does not match the live camera or calibrated plane")

    x1, y1, x2, y2 = np.rint(anchors[0]["bbox_xyxy"]).astype(int)
    border = 32
    height, width = frame.bgr.shape[:2]
    if not (0 <= x1-border < x1 < x2 < x2+border <= width
            and 0 <= y1-border < y1 < y2 < y2+border <= height):
        raise ValueError("confirmed box has no room for a fresh local search")
    patch = reference.bgr[y1:y2, x1:x2]
    search = frame.bgr[y1-border:y2+border, x1-border:x2+border]
    scores = cv2.matchTemplate(search, patch, cv2.TM_CCOEFF_NORMED)
    _, quality, _, (u, v) = cv2.minMaxLoc(scores)
    dx, dy = u - border, v - border
    if quality < 0.90 or abs(dx) == border or abs(dy) == border or not np.isfinite(quality):
        raise ValueError(f"fresh image does not match the confirmed box (score {quality:.3f})")
    # A second distinct peak means the translated center is ambiguous.
    scores[max(0, v - 8):v + 9, max(0, u - 8):u + 9] = -1
    if float(scores.max()) >= quality-0.04:
        raise ValueError("confirmed box translation is ambiguous in the new frame")

    # The reference detector supplies the physical feature. Template translation
    # updates that feature in the new frame before the existing X projection.
    anchor_x, anchor_y = np.rint(anchor["mask_center_uv"]).astype(int)
    if not (x1 <= anchor_x < x2 and y1 <= anchor_y < y2):
        raise ValueError("confirmed box center is outside its original detection")
    center_x, center_y = anchor_x + dx, anchor_y + dy
    center = np.zeros((height, width), dtype=bool)
    center[center_y, center_x] = True
    detection = Detection("box", min(anchor["confidence"], quality), (x1 + dx, y1 + dy, x2 + dx, y2 + dy), center)
    observed = observe_objects(frame, [detection], calibration, source="live_top")
    result = next(o for o in observed["observations"] if o["label"] == "box")
    if result.get("geometry_signature") != anchor.get("geometry_signature"):
        raise ValueError("tracked box calibration changed since the confirming detection")
    return {**result, "tracking_score": quality, "method": "confirmed_box_template_translation"}
