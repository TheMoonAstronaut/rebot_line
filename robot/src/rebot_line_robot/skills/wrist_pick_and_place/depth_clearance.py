"""Check a planned wrist path against depth observed around the pick and drop."""

from dataclasses import dataclass, replace
from functools import lru_cache
from pathlib import Path
from xml.etree import ElementTree as ET

import cv2
import numpy as np

from ...geometry import fixed_transform
from ...perception.localization import mask_surface_points
from ...perception.observe import read_config
from ...perception.rgbd import RgbdFrame
from ...sdk_trajectory_preview import PreviewKinematics


def points_in_base(sample, mask, limits) -> np.ndarray:
    optical = mask_surface_points(sample.frame, mask, limits)
    transform = sample.base_from_optical
    return optical @ transform[:3, :3].T + transform[:3, 3]


def _corners(lo, hi) -> np.ndarray:
    return np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])


@lru_cache(maxsize=64)
def _finger_visual_vertices(urdf: Path, modified_ns: int, side: str, include_metal: bool) -> np.ndarray:
    """Read the selected URDF's actual finger shapes, including mesh origins/scale."""
    import coal
    import pinocchio as pin

    link = ET.parse(urdf).getroot().find(f"link[@name='gripper_{side}']")
    if link is None:
        raise ValueError('the configured RS finger link is missing')
    parts = []
    for visual in link.findall('visual'):
        material = visual.find('material')
        if not include_metal and material is not None and material.get('name') == 'rs_anodized_silver':
            continue
        mesh = visual.find('geometry/mesh')
        if mesh is None:
            raise ValueError('RS finger clearance requires mesh visual geometry')
        path = (urdf.parent / mesh.attrib['filename']).resolve()
        scale = np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
        origin = visual.find('origin')
        values = {} if origin is None else origin.attrib
        xyz = np.fromstring(values.get('xyz', '0 0 0'), sep=' ')
        rpy = np.fromstring(values.get('rpy', '0 0 0'), sep=' ')
        if (any(v.shape != (3,) or not np.isfinite(v).all() for v in (scale, xyz, rpy))
                or np.any(scale <= 0)):
            raise ValueError('invalid RS finger mesh scale/origin')
        vertices = np.asarray(coal.MeshLoader().load(str(path), scale).vertices())
        parts.append(vertices @ pin.rpy.rpyToMatrix(rpy).T + xyz)
    if not parts:
        raise ValueError('the configured RS finger has no selected visual meshes')
    points = np.concatenate(parts)
    if not np.isfinite(points).all():
        raise ValueError('nonfinite RS finger mesh vertices')
    return points


def _rs_finger_sweep_vertices(model, wrist: str, urdf: Path, opening_m: float | None, parts: tuple[str, ...]) -> list[np.ndarray]:
    import pinocchio as pin

    data = model.createData()
    q = pin.neutral(model)
    wrist_id = model.getFrameId(wrist)
    fingers = []
    for side in ("left", "right"):
        finger_id = model.getFrameId(f"gripper_{side}")
        if finger_id >= model.nframes:
            raise ValueError("the configured RS finger frame is missing")
        joint = model.joints[model.frames[finger_id].parentJoint]
        vertices = _finger_visual_vertices(urdf.resolve(), urdf.stat().st_mtime_ns, side, 'cnc' in parts)
        lower = model.lowerPositionLimit[joint.idx_q]
        upper = model.upperPositionLimit[joint.idx_q]
        if opening_m is not None:
            upper = min(upper, lower + opening_m / 2)
        endpoints = []
        for position in (lower, upper):
            q[joint.idx_q] = position
            pin.framesForwardKinematics(model, data, q)
            transform = data.oMf[wrist_id].inverse() * data.oMf[finger_id]
            endpoints.append(vertices @ transform.rotation.T + transform.translation)
        fingers.append(np.concatenate(endpoints))
    return fingers


def _span_bounds(points: np.ndarray) -> list[tuple[np.ndarray, np.ndarray]]:
    # Bound short spans independently to preserve the taper at the finger tips.
    bands = np.linspace(points[:, 0].min(), points[:, 0].max(), 17)
    return [
        (band.min(axis=0), band.max(axis=0))
        for lo, hi in zip(bands[:-1], bands[1:], strict=True)
        if len(band := points[(points[:, 0] >= lo) & (points[:, 0] <= hi)])
    ]


def _rs_finger_envelope(model, wrist: str, urdf: Path, opening_m: float = 0.090) -> np.ndarray:
    points = np.concatenate(_rs_finger_sweep_vertices(model, wrist, urdf, opening_m, ("pla",)))
    return np.concatenate([_corners(lo, hi) for lo, hi in _span_bounds(points)])


def _finger_depth_mask(
    frame: RgbdFrame, wrist_from_optical: np.ndarray, spans: list[tuple[np.ndarray, np.ndarray]],
    near_m: float, margin_m: float, tip_reserve_m: float,
) -> np.ndarray:
    """Identify measured near-depth components with support in the wrist model."""
    rotation = wrist_from_optical[:3, :3]
    origin = wrist_from_optical[:3, 3]
    corners = np.concatenate([_corners(lo, hi) for lo, hi in spans])
    far_m = float(np.max((corners - origin) @ rotation[:, 2])) + tip_reserve_m
    depths = frame.depth_m
    near = np.isfinite(depths) & (depths >= near_m) & (depths <= far_m)
    rows, cols = np.nonzero(near)
    z = depths[rows, cols]
    k = frame.intrinsics
    points = np.column_stack(((cols - k[0, 2]) * z / k[0, 0], (rows - k[1, 2]) * z / k[1, 1], z))
    wrist_points = points @ rotation.T + origin
    seeds = np.zeros(len(z), dtype=bool)
    for lo, hi in spans:
        seeds |= ((wrist_points >= lo - margin_m) & (wrist_points <= hi + margin_m)).all(axis=1)
    if not seeds.any():
        return np.zeros_like(near)

    # The flexible tips may extend past the nominal mesh. Keep growth within
    # connected near-depth pixels so a target behind a finger stays visible.
    _, labels = cv2.connectedComponents(near.astype(np.uint8), connectivity=8)
    finger_labels = np.unique(labels[rows[seeds], cols[seeds]])
    return np.isin(labels, finger_labels)


@dataclass(frozen=True)
class TablePlane:
    center_xy: np.ndarray
    coefficients: np.ndarray
    reserve_m: float
    inliers: int
    sample_count: int

    def height(self, xy: np.ndarray) -> np.ndarray:
        return (xy - self.center_xy) @ self.coefficients[:2] + self.coefficients[2]


def fit_table(points, center, nominal_z, depth_margin_m, radius_m=0.105) -> TablePlane | None:
    near = points[(np.linalg.norm(points[:, :2] - center, axis=1) < radius_m)
                  & (points[:, 2] > nominal_z - 0.045) & (points[:, 2] < nominal_z + 0.08)]
    if len(near) < 120:
        return None
    rng = np.random.default_rng(17)
    working = near[rng.choice(len(near), min(len(near), 2400), replace=False)]
    design = np.c_[working[:, :2] - center, np.ones(len(working))]
    best = np.zeros(len(design), dtype=bool)
    for _ in range(150):
        indexes = rng.choice(len(design), 3, replace=False)
        subset = design[indexes]
        if abs(np.linalg.det(subset)) < 0.0003:
            continue
        plane = np.linalg.solve(subset, working[indexes, 2])
        if np.linalg.norm(plane[:2]) > 0.28:
            continue
        inliers = np.abs(working[:, 2] - design @ plane) <= 0.005
        if inliers.sum() > best.sum():
            best = inliers
    if best.sum() < max(80, 0.29 * len(design)):
        return None
    surrounding = design[best, :2]
    if (np.any(np.ptp(surrounding, axis=0) < 0.045) or np.any(surrounding.min(axis=0) > -0.010)
            or np.any(surrounding.max(axis=0) < 0.010)):
        return None
    plane = np.linalg.lstsq(design[best], working[best, 2], rcond=None)[0]
    if np.linalg.norm(plane[:2]) > 0.28:
        return None
    residual = np.abs(working[best, 2] - design[best] @ plane)
    reserve = depth_margin_m + float(np.percentile(residual, 95))
    return TablePlane(np.asarray(center), plane, reserve, int(best.sum()), len(working))


class DepthClearance:
    def __init__(self, observer, sample, excluded_masks, wrc_config: Path, settings: dict) -> None:
        from reBotArm_control_py.kinematics import load_robot_model

        arm = read_config(observer.arm_profile)
        urdf = (observer.arm_profile.parent / arm["urdf"]).resolve()
        model = load_robot_model(str(urdf))
        from ...gripper_geometry import geometry_urdf
        urdf = geometry_urdf(arm, observer.arm_profile)
        from ...operating_limits import apply_operating_limits
        apply_operating_limits(model, arm)
        self.pose = PreviewKinematics(model, arm["base_frame"], arm["wrist_frame"])
        self.fingers = _rs_finger_envelope(model, arm["wrist_frame"], urdf)
        self.arm = arm
        self.urdf = urdf
        self.nominal_z = float(read_config(wrc_config)["safety"]["table_z"])
        self.margin = float(settings["depth_margin_m"])
        self.minimum_gap = float(settings["minimum_finger_gap_m"])
        self.minimum_table_gap = float(settings.get("minimum_table_gap_m", self.minimum_gap))
        if not np.isfinite([self.margin, self.minimum_gap]).all() or min(self.margin, self.minimum_gap) <= 0:
            raise ValueError("depth clearance margins must be finite and positive")
        if not np.isfinite(self.minimum_table_gap) or self.minimum_table_gap < 0:
            raise ValueError("minimum table gap must be finite and nonnegative")

        tip_reserve = float(settings.get("finger_depth_tip_reserve_m", 0.015))
        if not 0 <= tip_reserve < float("inf"):
            raise ValueError("finger depth tip reserve must be finite and nonnegative")
        camera = read_config(observer.camera_profile)
        wrist_from_optical = fixed_transform(
            observer.camera_profile.parent / camera["wrist_urdf"], arm["wrist_frame"], camera["optical_frame"],
        )
        sweeps = _rs_finger_sweep_vertices(model, arm["wrist_frame"], urdf, None, ("pla", "cnc"))
        spans = [bounds for sweep in sweeps for bounds in _span_bounds(sweep)]
        self.finger_depth_mask = _finger_depth_mask(
            sample.frame, wrist_from_optical, spans, observer.limits.minimum_m, self.margin, tip_reserve,
        )
        depth = sample.frame.depth_m.copy()
        depth[self.finger_depth_mask] = np.nan
        self.sample = replace(sample, frame=replace(sample.frame, depth_m=depth))

        foreground = np.logical_or.reduce(excluded_masks)
        foreground = cv2.dilate(foreground.astype(np.uint8), np.ones((13, 13), np.uint8)).astype(bool)
        background = ~foreground
        if bands := settings.get("table_hue_opencv"):
            hue, saturation, value = cv2.split(cv2.cvtColor(sample.frame.bgr, cv2.COLOR_BGR2HSV))
            background &= (hue >= bands[0]) & (hue <= bands[1]) & (saturation >= 30) & (value >= 75)
        self.background = points_in_base(self.sample, background, observer.limits)

    def check(self, legs, grasp_pose, *, drop=None, carried_vertices=None, opening_m: float | None = None,
              table_release: bool = False, table_radius_m: float = 0.105) -> dict:
        grasp = np.asarray(grasp_pose)
        table = fit_table(self.background, grasp[:2, 3], self.nominal_z, self.margin, table_radius_m)
        if table is None:
            return {"status": "table_plane_unavailable"}
        minimum_table = float("inf")
        minimum_rim = float("inf")
        table_stage = rim_stage = None
        pick_fingers = self.fingers if opening_m is None else _rs_finger_envelope(
            self.pose.model, self.arm["wrist_frame"], self.urdf, opening_m + 0.004,
        )
        for name, leg in legs.items():
            # The empty return also checks the full passive opening range after Reset.
            envelope = pick_fingers if name in {"pregrasp", "grasp", "lift", "transfer"} else self.fingers
            for q in leg.path.points:
                tool = self.pose.fk(q)
                fingers = envelope @ tool[:3, :3].T + tool[:3, 3]
                surface = np.maximum(self.nominal_z, table.height(fingers[:, :2]))
                gap = float((fingers[:, 2] - surface - table.reserve_m).min())
                if gap < minimum_table:
                    minimum_table, table_stage = gap, f"{name}:fingers"
                if drop is not None:
                    rim_gap = drop.rim_gap(fingers)
                    if rim_gap < minimum_rim:
                        minimum_rim, rim_stage = rim_gap, f"{name}:fingers"
                    if carried_vertices is not None and name in {"lift", "transfer", "lower"}:
                        payload = carried_vertices @ tool[:3, :3].T + tool[:3, 3]
                        rim_gap = drop.rim_gap(payload)
                        if rim_gap < minimum_rim:
                            minimum_rim, rim_stage = rim_gap, f"{name}:object"
                        if name != "lift":
                            payload_table = table.height(payload[:, :2])
                            if not (table_release and name == "lower"):
                                payload_table = np.maximum(self.nominal_z, payload_table)
                            gap = float((payload[:, 2] - payload_table - table.reserve_m).min())
                            if gap < minimum_table:
                                minimum_table, table_stage = gap, f"{name}:object"
        result = {
            "table_at_grasp_m": float(table.coefficients[2]),
            "depth_reserve_m": table.reserve_m,
            "table_inliers": table.inliers,
            "table_fit_sample_count": table.sample_count,
            "minimum_table_gap_m": minimum_table,
            "table_limiting_stage": table_stage,
            "minimum_box_rim_gap_m": minimum_rim if np.isfinite(minimum_rim) else None,
            "rim_limiting_stage": rim_stage,
            "required_table_gap_m": self.minimum_table_gap,
            "required_box_rim_gap_m": self.minimum_gap,
        }
        table_passed = minimum_table > 0 and minimum_table >= self.minimum_table_gap
        status = "passed" if table_passed and minimum_rim >= self.minimum_gap else "insufficient_clearance"
        return {"status": status, **result}
