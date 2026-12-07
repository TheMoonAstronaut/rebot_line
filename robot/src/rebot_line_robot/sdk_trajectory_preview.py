"""Capture the SDK example's planned waypoints without a motor connection."""

from pathlib import Path
from threading import Event
from types import SimpleNamespace

import numpy as np

from .ready_motion import JointPath


class PreviewKinematics:
    """The explicit model used for both the SDK path and WRC reference checks."""

    n_joints = 6

    def __init__(self, model, base_frame: str, wrist_frame: str) -> None:
        self.model = model
        self.data = model.createData()
        self.base = model.getFrameId(base_frame)
        self.wrist = model.getFrameId(wrist_frame)
        if max(self.base, self.wrist) >= model.nframes:
            raise ValueError("the configured base or wrist frame is missing from the SDK model")

    @property
    def joint_limits(self) -> tuple[np.ndarray, np.ndarray]:
        return self.model.lowerPositionLimit[:6], self.model.upperPositionLimit[:6]

    def _place(self, q: np.ndarray):
        import pinocchio as pin

        full_q = pin.neutral(self.model)
        full_q[:6] = q
        pin.framesForwardKinematics(self.model, self.data, full_q)
        return self.data.oMf[self.base].inverse()

    def fk(self, q: np.ndarray) -> np.ndarray:
        base_from_world = self._place(q)
        return (base_from_world * self.data.oMf[self.wrist]).homogeneous.copy()

    def link_positions(self, q: np.ndarray) -> np.ndarray:
        base_from_world = self._place(q)
        return np.array([(base_from_world * self.data.oMi[joint]).translation for joint in range(1, 7)])

    def wrist_sweep_radii(self, envelope: np.ndarray) -> np.ndarray:
        """Upper bounds on how far a wrist-local point is from each joint axis."""
        frame = self.model.frames[self.wrist]
        radii = np.zeros(self.n_joints)
        radius = np.linalg.norm(frame.placement.translation) + np.linalg.norm(envelope, axis=1).max()
        joint = frame.parentJoint
        while joint:
            radii[joint - 1] = radius
            radius += np.linalg.norm(self.model.jointPlacements[joint].translation)
            joint = self.model.parents[joint]
        return radii


def capture_sdk_example_path(
    start_q: np.ndarray, target_xyz: list[float], target_rpy: list[float], duration_s: float,
    *, sdk_root: Path, urdf: Path, base_frame: str, wrist_frame: str,
    operating_limits=None,
) -> tuple[JointPath | None, PreviewKinematics]:
    """Exercise the checkout's move_to_traj but replace its send thread with a recorder."""
    import reBotArm_control_py as sdk
    from reBotArm_control_py.controllers import RebotArmEndPose
    from reBotArm_control_py.kinematics import _resolve_urdf, get_arm_joint_count, get_end_effector_frame

    if Path(sdk.__file__).resolve().parents[1] != sdk_root.resolve():
        raise RuntimeError(f"load reBotArm_control_py from {sdk_root} for this preview")
    sdk_urdf, _ = _resolve_urdf()
    if Path(sdk_urdf).resolve() != urdf.resolve() or get_end_effector_frame() != wrist_frame:
        raise ValueError("the SDK's active hardware config disagrees with the project URDF or wrist frame")

    recorded = None
    finished = Event()

    class RecordingController(RebotArmEndPose):
        def _send_loop(self, duration):
            nonlocal recorded
            recorded = (duration, np.asarray(self._traj, dtype=float).copy())
            self._moving = False
            finished.set()

    start_q = np.array(start_q, dtype=float, copy=True)
    if start_q.shape != (6,) or not np.isfinite(start_q).all():
        raise ValueError("the SDK preview requires six finite starting joint angles")
    # This object exposes no bus or motor methods. The SDK's start() is never called.
    arm = SimpleNamespace(
        arm_control_mode="mit", groups={"arm": SimpleNamespace(num_joints=6)}, has_gripper=False,
        get_state=lambda: (start_q.copy(), np.zeros(6), np.zeros(6)),
    )
    controller = RecordingController(arm)
    model = controller._model
    if operating_limits is not None:
        operating_limits.apply_to_model(model)
    if get_arm_joint_count(model, model.getFrameId(wrist_frame)) != 6:
        raise ValueError("the SDK's active model does not expose a six-axis wrist chain")
    kin = PreviewKinematics(model, base_frame, wrist_frame)
    controller._running = True  # Opens only the planning branch on the record-only instance.
    if not controller.move_to_traj(*target_xyz, *target_rpy, duration=duration_s):
        return None, kin
    if not finished.wait(timeout=2) or recorded is None:
        raise RuntimeError("could not capture SDK path; check the pinned controller contract")
    duration, points = recorded
    if not len(points):
        raise RuntimeError("the SDK returned an empty trajectory")
    return JointPath(np.vstack((start_q, points)), duration / len(points)), kin
