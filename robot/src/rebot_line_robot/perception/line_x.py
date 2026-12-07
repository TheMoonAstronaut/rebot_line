"""Read-only scalar X observations. Internal geometry never commands motion."""

from dataclasses import dataclass
import json
from pathlib import Path

import cv2
import numpy as np

from .rgbd import RgbdFrame


@dataclass(frozen=True)
class LineXModel:
    profile: dict

    def __post_init__(self):
        p = self.profile
        if p.get("version") != 1 or not isinstance(p.get("commissioned"), bool):
            raise ValueError("X profile requires version 1 and explicit commissioned status")
        for key in ("coordinate_frame", "camera_model", "serial", "optical_frame", "evidence"):
            if not isinstance(p.get(key), str) or not p[key]:
                raise ValueError(f"X profile requires {key}")
        for key, shape in (("axis_camera_unit", (3,)), ("origin_camera_m", (3,)),
                           ("K", (3, 3)), ("H_board_m_from_rectified_pixel", (3, 3)),
                           ("axis_board_xy_unit", (2,)), ("origin_board_xy_m", (2,))):
            value = np.asarray(p[key], dtype=float)
            if value.shape != shape or not np.isfinite(value).all():
                raise ValueError(f"invalid X profile {key}")
        if not np.isclose(np.linalg.norm(p["axis_camera_unit"]), 1, atol=1e-6):
            raise ValueError("X camera axis must be unit length")
        if not np.isclose(np.linalg.norm(p["axis_board_xy_unit"]), 1, atol=1e-6):
            raise ValueError("X board axis must be unit length")
        if abs(np.linalg.det(p["H_board_m_from_rectified_pixel"])) < 1e-12:
            raise ValueError("X table homography must be invertible")
        image = p.get("image_wh")
        if (not isinstance(image, list) or len(image) != 2
                or any(isinstance(v, bool) or not isinstance(v, int) or v <= 0 for v in image)):
            raise ValueError("X profile requires positive image dimensions")
        minimum, maximum = p["depth_window_m"]
        if not 0 < minimum < maximum < float("inf") or p["minimum_depth_pixels"] < 1:
            raise ValueError("invalid coarse depth range for X projection")
        base = p["base_reference"]
        if base.get("mode") == "static_visual_roi":
            if base.get("valid_only_while_slide_parked") is not True:
                raise ValueError("static base reference requires a parked slide")
            roi = np.asarray(base["roi_normalized_xyxy"], dtype=float)
            if (roi.shape != (4,) or not np.isfinite(roi).all() or np.any(roi < 0) or np.any(roi > 1)
                    or not (roi[0] < roi[2] and roi[1] < roi[3])):
                raise ValueError("invalid parked base ROI")
        elif base.get("mode") == "aruco_marker":
            if base.get("dictionary") != "DICT_4X4_50":
                raise ValueError("base X marker requires DICT_4X4_50")
            if isinstance(base.get("marker_id"), bool) or not isinstance(base.get("marker_id"), int) or not 0 <= base["marker_id"] < 50:
                raise ValueError("base X marker ID must be in [0, 49]")
            for key in ("marker_length_m", "base_center_x_minus_marker_center_x_m"):
                value = base.get(key)
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value):
                    raise ValueError(f"base X marker requires measured {key}")
            if base["marker_length_m"] <= 0:
                raise ValueError("base X marker length must be positive")
        else:
            raise ValueError("unknown base X observation mode")

    @classmethod
    def load(cls, path: Path):
        return cls(json.loads(path.read_text()))

    def check_frame(self, frame: RgbdFrame):
        p = self.profile
        if (frame.camera_model != p["camera_model"] or frame.serial != p["serial"]
                or frame.optical_frame != p["optical_frame"]):
            raise ValueError("X profile camera identity mismatch")
        if list(frame.bgr.shape[1::-1]) != p["image_wh"] or not np.allclose(frame.intrinsics, p["K"], atol=1e-5):
            raise ValueError("X profile rectified pixel grid mismatch")
        if frame.frame_t_s is None or not np.isfinite(frame.frame_t_s) or not frame.timestamp_kind:
            raise ValueError("X observations require a finite timestamp and named clock kind")

    def surface_x(self, frame: RgbdFrame, mask):
        """Project coarse depth onto ONE axis; no full XYZ task result is constructed."""
        self.check_frame(frame)
        if mask.shape != frame.depth_m.shape or mask.dtype != np.bool_:
            raise ValueError("X mask must match rectified color pixels")
        interior = cv2.erode(mask.astype(np.uint8), np.ones((3, 3), np.uint8),
                             borderType=cv2.BORDER_CONSTANT, borderValue=0)
        minimum, maximum = self.profile["depth_window_m"]
        z = frame.depth_m
        v, u = np.nonzero(interior & np.isfinite(z) & (z >= minimum) & (z <= maximum))
        if len(u) < self.profile["minimum_depth_pixels"]:
            return None, len(u)
        k = frame.intrinsics
        axis = np.asarray(self.profile["axis_camera_unit"])
        origin = np.asarray(self.profile["origin_camera_m"])
        values = z[v, u] * (axis[0] * (u - k[0, 2]) / k[0, 0]
                           + axis[1] * (v - k[1, 2]) / k[1, 1] + axis[2]) - axis @ origin
        return float(np.median(values)), len(values)

    def table_x(self, frame: RgbdFrame, uv):
        """Only for a physical tabletop point; independent of measured depth."""
        self.check_frame(frame)
        point = np.asarray(uv, dtype=float)
        if point.shape != (2,) or not np.isfinite(point).all():
            raise ValueError("X tabletop point requires two finite image coordinates")
        q = np.asarray(self.profile["H_board_m_from_rectified_pixel"]) @ np.r_[point, 1]
        if abs(q[2]) < 1e-9:
            raise ValueError("X tabletop projection is at infinity")
        return float((q[:2] / q[2] - self.profile["origin_board_xy_m"]) @ self.profile["axis_board_xy_unit"])


def observe_line_x(frame, detections, model: LineXModel, settings, *, source):
    model.check_frame(frame)
    p = model.profile
    h, w = frame.depth_m.shape
    base = base_observation_x(frame, model)
    base_x = base["x_m"]
    persons = [d for d in detections if d.label == "person"]
    person_x, person_pixels = None, 0
    person_status = "no_match" if not persons else "ambiguous" if len(persons) > 1 else "one_candidate"
    if len(persons) == 1:
        person_x, person_pixels = model.surface_x(frame, persons[0].mask)
        if person_x is None:
            person_status = "insufficient_depth_for_coarse_x"
    region = settings.get("destination_region")
    white = []
    if region:
        rx1, ry1, rx2, ry2 = region["roi_normalized_xyxy"]
        for detection in detections:
            if detection.label != region["label"]:
                continue
            v, u = np.nonzero(detection.mask)
            if not len(u):
                continue
            inside = (u >= rx1 * w) & (u <= rx2 * w) & (v >= ry1 * h) & (v <= ry2 * h)
            if np.mean(inside) >= region["minimum_mask_fraction_inside"]:
                white.append(model.table_x(frame, [float(np.mean(u)), float(np.mean(v))]))
    white_status = "not_configured" if region is None else "no_match" if not white else "one_candidate" if len(white) == 1 else "ambiguous"
    return {
        "source": source, "camera_model": frame.camera_model, "serial": frame.serial,
        "coordinate_frame": p["coordinate_frame"], "frame_t_s": frame.frame_t_s,
        "timestamp_kind": frame.timestamp_kind, "observation_only": True,
        "x_calibration_status": "commissioned_geometry" if p["commissioned"] else "candidate_pending_field_validation",
        "person": {"status": person_status, "x_m": person_x, "valid_depth_pixels": person_pixels,
                   "method": "coarse_mask_surface_axis_projection"},
        "white_area": {"status": white_status, "x_m": white[0] if len(white) == 1 else None,
                       "method": "RGB_table_plane_mapping"},
        "base": base,
        "person_relative_base_x_m": person_x - base_x if person_x is not None and base_x is not None else None,
    }


def base_observation_x(frame, model: LineXModel):
    """A fiducial and person use the SAME RGB frame timestamp; no pose interpolation."""
    model.check_frame(frame)
    p, base = model.profile, model.profile["base_reference"]
    if base["mode"] == "static_visual_roi":
        h, w = frame.depth_m.shape
        x1, y1, x2, y2 = base["roi_normalized_xyxy"]
        mask = np.zeros((h, w), bool)
        mask[int(y1 * h):int(y2 * h), int(x1 * w):int(x2 * w)] = True
        x, pixels = model.surface_x(frame, mask)
        return {"status": "parked_roi_candidate" if x is not None else "insufficient_depth",
                "x_m": x, "valid_depth_pixels": pixels, "valid_only_while_slide_parked": True}
    parameters = cv2.aruco.DetectorParameters()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    parameters.cornerRefinementWinSize = 3
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), parameters)
    corners, ids, _ = detector.detectMarkers(frame.bgr)
    matches = [] if ids is None else [c.reshape(4, 2) for c, i in zip(corners, ids.ravel()) if i == base["marker_id"]]
    result = {"status": "marker_not_found" if not matches else "ambiguous_marker" if len(matches) > 1 else "marker_candidate",
              "x_m": None, "marker_id": base["marker_id"], "method": "aruco_same_frame",
              "valid_only_while_slide_parked": False}
    if len(matches) != 1:
        return result
    image = matches[0].astype(np.float64)
    side = np.linalg.norm(image - np.roll(image, -1, axis=0), axis=1)
    if min(side) < 24:
        return {**result, "status": "marker_too_small"}
    half = base["marker_length_m"] / 2
    obj = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]], np.float64)
    ok, rotations, translations, errors = cv2.solvePnPGeneric(
        obj, image, frame.intrinsics, np.zeros(8), flags=cv2.SOLVEPNP_IPPE_SQUARE,
    )
    if not ok:
        return {**result, "status": "marker_pose_unavailable"}
    for rv, tv, error in zip(rotations, translations, errors):
        R = cv2.Rodrigues(rv)[0]
        if (np.isfinite(tv).all() and np.all((obj @ R.T + tv.ravel())[:, 2] > 0)
                and np.isfinite(error).all() and float(np.ravel(error)[0]) <= 1.5):
            x = (np.asarray(p["axis_camera_unit"]) @ (tv.ravel() - p["origin_camera_m"])
                 + base["base_center_x_minus_marker_center_x_m"])
            return {**result, "status": "marker_observed", "x_m": float(x),
                    "reprojection_coordinate_rmse_px": float(np.ravel(error)[0])}
    return {**result, "status": "marker_pose_rejected"}
