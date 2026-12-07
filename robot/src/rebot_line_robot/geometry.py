"""Nominal wrist geometry, with transforms named target_from_source."""

from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np


def fixed_transform(urdf: Path, parent: str, child: str) -> np.ndarray:
    """Return parent_from_child along a fixed-joint URDF chain."""
    root = ET.parse(urdf).getroot()
    links = {link.attrib["name"] for link in root.findall("link")}
    if parent not in links or child not in links:
        raise ValueError(f"{urdf}: missing link {parent!r} or {child!r}")

    joints = {}
    for joint in root.findall("joint"):
        link = joint.find("child").attrib["link"]
        if link in joints:
            raise ValueError(f"{urdf}: multiple parents for {link!r}")
        joints[link] = joint

    transform = np.eye(4)
    visited = set()
    while child != parent:
        if child in visited or child not in joints:
            raise ValueError(f"{urdf}: no fixed chain to {parent!r} from {child!r}")
        visited.add(child)
        joint = joints[child]
        if joint.get("type") != "fixed":
            raise ValueError(f"{urdf}: {joint.get('name')} is not a fixed joint")
        origin = joint.find("origin")
        values = {} if origin is None else origin.attrib
        xyz = np.array(values.get("xyz", "0 0 0").split(), dtype=float)
        rpy = np.array(values.get("rpy", "0 0 0").split(), dtype=float)
        if xyz.shape != (3,) or rpy.shape != (3,) or not np.isfinite([xyz, rpy]).all():
            raise ValueError(f"{urdf}: invalid origin for {joint.get('name')}")
        cr, cp, cy = np.cos(rpy)
        sr, sp, sy = np.sin(rpy)
        step = np.eye(4)
        step[:3, :3] = [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
        step[:3, 3] = xyz
        transform = step @ transform
        child = joint.find("parent").attrib["link"]
    return transform


def base_from_wrist(
    urdf: Path,
    base_frame: str,
    wrist_frame: str,
    joint_names: list[str],
    joints_rad: np.ndarray,
) -> np.ndarray:
    """Run FK on an explicit joint sample without loading the arm driver."""
    import pinocchio as pin

    if len(set(joint_names)) != len(joint_names) or joints_rad.shape != (len(joint_names),):
        raise ValueError("recorded joint values must match the configured joint names")
    if not np.isfinite(joints_rad).all():
        raise ValueError("recorded joint values must be finite")

    model = pin.buildModelFromUrdf(str(urdf))
    base = model.getFrameId(base_frame)
    wrist = model.getFrameId(wrist_frame)
    if max(base, wrist) >= model.nframes:
        raise ValueError(f"{urdf}: missing frame {base_frame!r} or {wrist_frame!r}")

    q = pin.neutral(model)
    configured_ids = set()
    for name, angle in zip(joint_names, joints_rad, strict=True):
        index = model.getJointId(name)
        if not 0 < index < model.njoints or model.joints[index].nq != 1:
            raise ValueError(f"{urdf}: invalid single-axis joint {name!r}")
        configured_ids.add(index)
        q[model.joints[index].idx_q] = angle

    # Any movable joint affecting the wrist has to be supplied in the sample.
    index = model.frames[wrist].parentJoint
    while index:
        if index not in configured_ids:
            raise ValueError(f"missing wrist joint {model.names[index]!r}")
        index = model.parents[index]

    data = model.createData()
    pin.framesForwardKinematics(model, data, q)
    return (data.oMf[base].inverse() * data.oMf[wrist]).homogeneous.copy()
