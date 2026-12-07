"""Read-only top-camera capture and offline scene localization; no motion imports."""

import argparse
from contextlib import redirect_stdout
import json
from pathlib import Path
import sys

import cv2
import numpy as np

from .localization import DepthWindow, locate_mask
from .observe import read_config
from .orbbec import open_gemini305
from .rgbd import load_replay, save_frame
from .yolo import YoloConfig, YoloDetector
from .destination_search import detect_with_destination_search


def line_transform(frame, profile):
    """Only a commissioned, identity-matched fixed top camera may yield line X."""
    if profile is None or profile.get("calibrated") is not True:
        return None, "not_calibrated"
    if (frame.optical_frame != profile.get("optical_frame") or frame.serial != profile.get("serial")):
        raise ValueError("line calibration camera identity mismatch")
    if not profile.get("line_frame") or not profile.get("evidence"):
        raise ValueError("line calibration requires frame name and calibration evidence")
    matrix = np.asarray(profile["line_from_optical"], dtype=float)
    if (matrix.shape != (4, 4) or not np.isfinite(matrix).all()
            or not np.allclose(matrix[3], [0, 0, 0, 1])
            or not np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(matrix[:3, :3]), 1, atol=1e-6)):
        raise ValueError("line_from_optical must be a finite rigid transform")
    return matrix, "calibrated_fixed_top_camera"


def analyze(frame, detections, settings, *, source, calibration=None):
    limits = settings["localization"]
    window = DepthWindow(limits["min_depth_m"], limits["max_depth_m"], limits["min_depth_pixels"])
    transform, status = line_transform(frame, calibration)
    objects = []
    destination_candidates = []
    region = settings.get("destination_region")
    if region is not None:
        roi = np.asarray(region["roi_normalized_xyxy"], dtype=float)
        fraction = float(region["minimum_mask_fraction_inside"])
        if (roi.shape != (4,) or not np.isfinite(roi).all() or np.any(roi < 0) or np.any(roi > 1)
                or not (roi[0] < roi[2] and roi[1] < roi[3]) or not 0 < fraction <= 1):
            raise ValueError("destination ROI must be normalized xyxy with a valid mask fraction")
        h, w = frame.depth_m.shape
    for index, detection in enumerate(detections):
        position, count = locate_mask(frame, detection.mask, window)
        v, u = np.nonzero(detection.mask)
        item = {
            "id": index, "label": detection.label, "confidence": detection.confidence,
            "bbox_xyxy": detection.bbox_xyxy, "mask_center_uv": [float(np.mean(u)), float(np.mean(v))],
            "valid_depth_pixels": count, "status": "coarse_surface_position" if position is not None else "insufficient_depth",
            "camera_xyz_m": position.tolist() if position is not None else None,
            "line_xyz_m": None, "line_x_m": None,
        }
        if position is not None and transform is not None:
            point = transform[:3, :3] @ position + transform[:3, 3]
            item.update(line_xyz_m=point.tolist(), line_x_m=float(point[0]))
        if region is not None and detection.label == region["label"]:
            inside = (u >= roi[0] * w) & (u <= roi[2] * w) & (v >= roi[1] * h) & (v <= roi[3] * h)
            item["destination_roi_mask_fraction"] = float(np.mean(inside))
            if np.mean(inside) >= fraction:
                destination_candidates.append(index)
        objects.append(item)
    return {
        "source": source, "camera_model": frame.camera_model, "serial": frame.serial,
        "optical_frame": frame.optical_frame, "frame_t_s": frame.frame_t_s,
        "timestamp_kind": frame.timestamp_kind, "capture_metadata": frame.capture_metadata,
        "line_transform_status": status,
        "line_frame": calibration.get("line_frame") if transform is not None else None,
        "base_transform_status": "no_synchronized_slide_or_base_marker",
        "destination": {
            "status": "not_configured" if region is None else "no_match" if not destination_candidates
                      else "one_candidate" if len(destination_candidates) == 1 else "ambiguous",
            "candidate_ids": destination_candidates,
            "identity_method": "operator_confirmed_tabletop_roi" if region else None,
        },
        "selection": {label: ("no_match" if (n := sum(x["label"] == label for x in objects)) == 0
                              else "one_candidate" if n == 1 else "ambiguous")
                      for label in settings["yolo"]["classes"]},
        "position_definition": "median_visible_mask_surface_not_cap_center_or_person_ground_position",
        "detections": objects,
    }


def write_analysis(output, stem, frame, detections, report):
    image = frame.bgr.copy()
    colors = {"water bottle": (0, 190, 255), "white sheet of paper": (0, 210, 0), "person": (255, 120, 0)}
    for index, detection in enumerate(detections):
        color = colors.get(detection.label, (0, 0, 255))
        image[detection.mask] = (0.7 * image[detection.mask] + 0.3 * np.asarray(color)).astype(np.uint8)
        x1, y1, x2, y2 = map(int, detection.bbox_xyxy)
        cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)
        cv2.putText(image, f'{index}: {detection.label} {detection.confidence:.3f}',
                    (max(0, x1), max(18, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, .45, color, 1)
        cv2.imwrite(str(output / f"{stem}-mask-{index}.png"), detection.mask.astype(np.uint8) * 255)
    cv2.imwrite(str(output / f"{stem}-detections.jpg"), image)
    depth = np.clip(frame.depth_m / 3 * 255, 0, 255).astype(np.uint8)
    preview = cv2.applyColorMap(depth, cv2.COLORMAP_TURBO)
    preview[frame.depth_m <= 0] = 0
    cv2.imwrite(str(output / f"{stem}-depth.jpg"), preview)
    (output / f"{stem}-scene.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--live", action="store_true")
    source.add_argument("--replay", type=Path)
    parser.add_argument("--camera-profile", type=Path)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--line-profile", type=Path)
    parser.add_argument("--x-profile", type=Path, help="scalar X observation profile; parked base only")
    parser.add_argument("--frames", type=int, default=3)
    parser.add_argument("--output", type=Path, required=True, help="new evidence directory")
    parser.add_argument("--capture-only", action="store_true")
    args = parser.parse_args()
    if args.live and args.camera_profile is None:
        parser.error("--live requires --camera-profile")
    if not 1 <= args.frames <= 100:
        parser.error("--frames must be in [1, 100]")
    if args.capture_only and args.replay:
        parser.error("--capture-only requires --live")
    if args.line_profile and args.x_profile:
        parser.error("--line-profile and --x-profile are mutually exclusive")
    settings = read_config(args.config)
    calibration = read_config(args.line_profile) if args.line_profile else None
    x_model = None
    if args.x_profile:
        from .line_x import LineXModel
        x_model = LineXModel.load(args.x_profile)
    args.output.mkdir(parents=True, exist_ok=False)
    import yaml
    (args.output / "scene-config.yaml").write_text(yaml.safe_dump(settings, allow_unicode=True, sort_keys=False))
    if args.camera_profile:
        (args.output / "camera-profile.yaml").write_text(args.camera_profile.read_text())
    if calibration is not None:
        (args.output / "line-profile.yaml").write_text(yaml.safe_dump(calibration, allow_unicode=True, sort_keys=False))
    if args.x_profile:
        (args.output / "x-profile.json").write_text(args.x_profile.read_text())
    recordings = []
    # Camera is released before model loading/inference; no CAN is touched.
    with redirect_stdout(sys.stderr):
        if args.live:
            with open_gemini305(read_config(args.camera_profile)) as capture:
                for index in range(args.frames):
                    frame = capture()
                    path = args.output / f"frame-{index:03d}.npz"
                    save_frame(path, frame)
                    cv2.imwrite(str(path.with_suffix(".jpg")), frame.bgr)
                    cv2.imwrite(str(path.with_suffix(".png")), frame.bgr)
                    recordings.append(path)
        else:
            recordings.append(args.replay)
        reports = []
        if not args.capture_only:
            detector = YoloDetector(YoloConfig.load(args.config))
            for path in recordings:
                frame, _ = load_replay(path)
                detections, destination_search = detect_with_destination_search(detector, frame.bgr, settings)
                source_name = "live_gemini305" if args.live else "rgbd_replay"
                if x_model is not None:
                    from .line_x import observe_line_x
                    report = observe_line_x(frame, detections, x_model, settings, source=source_name)
                else:
                    report = analyze(frame, detections, settings, source=source_name, calibration=calibration)
                report["recording"] = str(path.resolve())
                report["destination_search"] = destination_search
                write_analysis(args.output, path.stem, frame, detections, report)
                reports.append(report)
    summary = {"source": "live_gemini305" if args.live else "rgbd_replay", "arm_motion": False,
               "recordings": [str(p.resolve()) for p in recordings], "reports": len(reports)}
    (args.output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
