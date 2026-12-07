"""Object coordinates and validated relative grasp templates. No devices."""

from pathlib import Path
import hashlib

import numpy as np

from ...perception.observe import read_config


def cylinder_lid_frame(center, normal):
    """Use cylindrical yaw symmetry: X approaches from the base, Z is lid-up."""
    center, normal = np.asarray(center, dtype=float), np.asarray(normal, dtype=float)
    if (center.shape != (3,) or normal.shape != (3,) or
            not np.isfinite(np.r_[center, normal]).all() or np.linalg.norm(normal) < 1e-6):
        raise ValueError("lid center and normal must contain finite 3D coordinates and a nonzero normal")
    normal = normal / np.linalg.norm(normal)
    radial = np.r_[center[:2], 0.0]
    radial -= normal * (radial @ normal)
    if np.linalg.norm(radial) < 1e-6:
        raise ValueError("degenerate cylinder radial approach")
    radial /= np.linalg.norm(radial)
    frame = np.eye(4)
    frame[:3, :3] = np.column_stack((radial, np.cross(normal, radial), normal))
    frame[:3, 3] = center
    return frame


def relative_from_demonstration(center, normal, base_from_tcp):
    matrix = np.asarray(base_from_tcp, dtype=float)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError("demonstrated TCP must be a finite 4x4 transform")
    return np.linalg.solve(cylinder_lid_frame(center, normal), matrix)


def load_template(settings, config_path):
    path = (Path(config_path).resolve().parent / settings["template_file"]).resolve()
    try:
        values = read_config(path)
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
    except (OSError, TypeError) as exc:
        raise ValueError(f"cannot read grasp template {path}: {exc}") from exc
    if values.get("schema_version") != 1 or values.get("object_frame") != "lid_center_radial_x_normal_z":
        raise ValueError("unsupported object-relative grasp template schema or frame")
    matrix = np.asarray(values.get("object_from_tcp"), dtype=float)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError("grasp template must contain a finite 4x4 object_from_tcp")
    rotation = matrix[:3, :3]
    if (not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-9) or
            not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6) or
            not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-6)):
        raise ValueError("grasp template must be a proper rigid transform")
    if np.linalg.norm(matrix[:2, 3]) > .04 or not -.05 <= matrix[2, 3] <= -.005:
        raise ValueError("upper-cylinder template must be within 40 mm laterally and 5–50 mm below the lid")
    angle = np.rad2deg(np.arccos(np.clip(rotation[2, 2], -1, 1)))
    if angle > settings["maximum_plane_angle_deg"] + 1e-6:
        raise ValueError("template tool XY plane exceeds the configured lid-plane angle")
    return matrix, {"name": values.get("name", path.stem), "sha256": digest,
                    "object_frame": values["object_frame"], "source": values.get("source", {})}


def apply_template(base_from_object, object_from_tcp, approach_yaw_deg=0.0):
    angle = np.deg2rad(approach_yaw_deg)
    turn = np.eye(4)
    turn[:2, :2] = [[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]]
    return np.asarray(base_from_object) @ turn @ np.asarray(object_from_tcp)
