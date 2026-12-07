"""Read current joints and run a ready-pose path through WRC's offline guard."""

import argparse
from contextlib import redirect_stdout
import json
from pathlib import Path
import sys

import numpy as np

from rebot_line_robot.joint_feedback import JointReadWindow
from rebot_line_robot.perception.observe import read_config
from rebot_line_robot.ready_motion import JointPath


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arm-config", type=Path, required=True)
    parser.add_argument("--wrc-config", type=Path, required=True, help="reference workspace limits")
    parser.add_argument("--sdk-example", action="store_true", help="record the example 8 Cartesian trajectory")
    parser.add_argument("--stage-sdk-motion", action="store_true", help="check motion separately from the SDK's initial hold")
    parser.add_argument("--simulate-execution", action="store_true", help="replay the checked path with ideal feedback")
    args = parser.parse_args()
    if args.stage_sdk_motion and not args.sdk_example:
        parser.error("--stage-sdk-motion requires --sdk-example")

    import pinocchio as pin

    arm = read_config(args.arm_config)
    directory = args.arm_config.resolve().parent
    ready = arm["ready_pose"]
    duration = float(ready["preview_duration_s"])
    if not 0 < duration < float("inf"):
        raise ValueError("preview duration must be finite and positive")
    target = pin.SE3(
        pin.rpy.rpyToMatrix(np.asarray(ready["rpy_rad"], dtype=float)),
        np.asarray(ready["xyz_m"], dtype=float),
    ).homogeneous
    with JointReadWindow(directory / arm["hardware_config"], arm["joint_names"]) as feedback:
        pass
    before, after = feedback.before, feedback.after
    if feedback.error or before is None or after is None:
        raise RuntimeError(feedback.error or "both fresh six-axis samples are required")
    if np.max(np.abs(after.q_rad - before.q_rad)) > 0.003:
        raise RuntimeError("joint position changed during the preview sample")

    start = (before.q_rad + after.q_rad) / 2
    if args.sdk_example:
        from rebot_line_robot.sdk_trajectory_preview import capture_sdk_example_path

        with redirect_stdout(sys.stderr):
            path, kin = capture_sdk_example_path(
                start, ready["xyz_m"], ready["rpy_rad"], duration,
                sdk_root=(directory / arm["hardware_config"]).resolve().parent.parent,
                urdf=(directory / arm["urdf"]).resolve(), base_frame=arm["base_frame"], wrist_frame=arm["wrist_frame"],
            )

    from wrc_demo.config import Cfg
    from wrc_demo.safety.harness import Kinematics, SafetyHarness, SafetyLimits

    if not args.sdk_example:
        kin = Kinematics(str((directory / arm["urdf"]).resolve()), arm["wrist_frame"])
        solution = kin.ik(target, start, retries=0)
        path = JointPath.min_jerk(start, solution.q, duration) if solution.success else None
    limits = SafetyLimits.from_config(Cfg(read_config(args.wrc_config)["safety"]))
    guard = SafetyHarness(limits, kin)
    result = {
        "mode": "offline_path_preview",
        "planner": "sdk_example_8_cartesian" if args.sdk_example else "joint_min_jerk_reference",
        "target_xyz_m": ready["xyz_m"],
        "target_rpy_rad": ready["rpy_rad"],
        "start_xyz_m": kin.fk(start)[:3, 3].tolist(),
        "start_joint_rad": start.tolist(),
        "start_pose_warning": guard.vet_pose(start),
        "ik_success": path is not None,
        "status": "sdk_path_unavailable" if args.sdk_example else "ik_unreachable",
    }
    if path is not None:
        initial_dwell_s = 0.0
        if args.stage_sdk_motion:
            result["sdk_waypoints"] = len(path.points) - 1
            initial_dwell_s, path = path.split_initial_dwell()
            result["separate_initial_hold_s"] = initial_dwell_s
        result["ready_joint_rad"] = path.points[-1].tolist()
        result["waypoints"] = len(path.points) - 1
        endpoint = kin.fk(path.points[-1])
        result["endpoint_xyz_error_mm"] = float(1000 * np.linalg.norm(endpoint[:3, 3] - target[:3, 3]))
        result["status"] = "reference_path_passed"
        guard.heartbeat()
        guard.begin_motion()
        try:
            rejected = path.first_rejected(guard.approve)
            if rejected is not None:
                result.update(status="reference_path_rejected", step=rejected, reason=guard.violations[-1])
                if args.sdk_example and rejected == 1:
                    changed = np.flatnonzero(np.max(np.abs(path.points[1:] - start), axis=1) > 1e-10)
                    if changed.size and changed[0] > 0:
                        # Keep the official path rejected. Separately identify whether the
                        # first advancing sample satisfies the margin's escape rule.
                        index = int(changed[0]) + 1
                        result["first_advancing_step"] = index
                        result["first_advancing_step_allowed"] = guard.approve(start, path.points[index], path.period_s)
            elif args.simulate_execution:
                simulation = simulate_path(path, guard.approve, initial_dwell_s)
                result["simulation"] = simulation
                if simulation["status"] != "holding":
                    result["status"] = "simulation_failed"
        finally:
            guard.end_motion()

    print(json.dumps(result, indent=2, allow_nan=False))
    return 0 if result["status"] == "reference_path_passed" else 1


def simulate_path(path: JointPath, approve, initial_dwell_s: float = 0.0) -> dict:
    from rebot_line_robot.joint_feedback import JointRead
    from rebot_line_robot.ready_drive_loop import ReadyDriveLoop

    class IdealDrive:
        t = 0.0
        held = path.points[0]
        submitted = 0

        def set_hold_target(self, q, gravity):
            self.held = q.copy()
            self.submitted += 1

        def flush_hold(self):
            pass

        def poll_positions(self):
            return JointRead(self.t, self.t, self.held)

    drive = IdealDrive()
    loop = ReadyDriveLoop(
        drive, path, JointRead(0.0, 0.0, drive.held), approve,
        gravity_at=lambda _: np.zeros(6), initial_dwell_s=initial_dwell_s,
    )
    extra_ticks = int((3 + initial_dwell_s) / path.period_s) + 1
    for tick in range(len(path.points) + extra_ticks):
        drive.t = tick * path.period_s
        status = loop.cycle(lambda: drive.t)
        if status.state in {"fault", "holding", "stopped"}:
            break
    return {
        "status": status.state, "reason": status.cause,
        "feedback_source": "ideal_simulation", "targets": drive.submitted,
    }


if __name__ == "__main__":
    raise SystemExit(main())
