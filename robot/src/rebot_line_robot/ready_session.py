"""Prepare a ready trajectory or run an operator-controlled local hold session."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager, redirect_stdout
from dataclasses import replace
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time
from threading import Event

import numpy as np

from .gripper_cycle import GripperSettings
from .home_release import HomeRelease
from .joint_feedback import JointRead
from .line_docking.transport import ArmTransport
from .perception.observe import read_config
from .ready_drive_loop import ReadyDriveLoop, ReadyDriveStatus
from .ready_motion import JointPath, ReadyLimits, return_home_path
from .rs_drive import HOME_TOLERANCE_RAD, MIT_RUN_MODE, RsSixAxisDrive
from .operating_limits import OperatingLimits, apply_operating_limits
from .sdk_trajectory_preview import PreviewKinematics, capture_sdk_example_path
from .skills.wrist_pick_and_place.lift_worker import BACKUP_OBSERVATION_READY, THREAD_LIMITS, prepare_live_lift, validate_target
from .skills.wrist_pick_and_place.live_lift import LiveLift


def plan_ready_path(q, ready, joint_margin, arm, hw_path, urdf):
    def capture_from(q):
        return capture_sdk_example_path(
            q, ready["xyz_m"], ready["rpy_rad"], float(ready["preview_duration_s"]),
            sdk_root=hw_path.parent.parent, urdf=urdf, base_frame=arm["base_frame"], wrist_frame=arm["wrist_frame"],
            operating_limits=OperatingLimits(arm),
        )

    raw, kin = capture_from(q)
    entry_q = joint_margin_entry_target(q, kin.joint_limits, joint_margin)
    if entry_q is not None:
        raw, kin = capture_from(entry_q)
    if raw is None:
        raise RuntimeError("the SDK did not return a ready trajectory")
    dwell, path = raw.split_initial_dwell()
    entry_points = 0
    if entry_q is not None:
        entry = JointPath.min_jerk(q, entry_q, 1.0, rate_hz=1 / path.period_s)
        entry_points = len(entry.points) - 1
        path = JointPath(np.vstack((entry.points, path.points[1:])), path.period_s)
    speed = float(ready["commissioning_max_joint_velocity_rad_s"])
    path = path.limit_speed(speed)
    if "waypoint_period_s" in ready:
        path = path.resample(float(ready["waypoint_period_s"])).limit_speed(speed)
    return dwell, path, kin, entry_points


def main(argv=None, *, short_lift: bool = False, observation_trial: bool = False,
         capture_only: bool = False) -> int:
    description = "Run a supervised short-lift commissioning trial." if short_lift else __doc__
    if observation_trial:
        description = "Run a supervised backup observation without enabling the gripper."
    if capture_only:
        description = "Verify the automatic observation policy and return to zero without grasping."
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("--task-profile", type=Path, help="bind the arm, camera, workspace, gripper and inside-box skill")
    parser.add_argument("--arm-config", type=Path)
    parser.add_argument("--wrc-config", type=Path, help="workspace limits for the installed arm")
    parser.add_argument("--live", action="store_true", help="start static hold after preflight")
    parser.add_argument("--home-only", action="store_true", help="allow only mechanical-zero recovery")
    parser.add_argument("--transport-profile", type=Path, help="commissioned slide profile for one loaded transfer")
    parser.add_argument("--transport-directory", type=Path, help="active exclusive docking bridge directory")
    parser.add_argument("--transport-top-calibration", type=Path, help="commissioned top calibration for the placement dock")
    parser.add_argument("--transport-box-reference", type=Path, help="track a top-camera box confirmed before the cycle")
    parser.add_argument("--recover-interrupted-home", action="store_true", help="resume a pending zero return after onsite recovery")
    parser.add_argument("--config" if observation_trial or capture_only else "--lift-config", dest="lift_config", type=Path,
                        help="wrist skill configuration")
    parser.add_argument("--camera-profile", type=Path, help="D405 profile for the wrist skill")
    parser.add_argument("--target", help="exact configured object label; defaults to yellow banana")
    parser.add_argument("--socket", type=Path, help="control socket of an existing session")
    if short_lift:
        parser.set_defaults(pick_place=False, record_dir=None)
        skill_commands = ("lift-once", "confirm-support")
    elif observation_trial or capture_only:
        parser.set_defaults(pick_place=False)
        parser.add_argument("--record-dir", type=Path, help="save the ready-pose RGB-D frame and backup plan here")
        skill_commands = ("preflight-once",) if capture_only else ("move-backup",)
    else:
        parser.add_argument("--pick-place", action="store_true", help="use the skill config for a supervised box placement")
        parser.add_argument("--record-dir", type=Path, help="save the pick-and-place preflight frame and plan here")
        skill_commands = ("pick-place-once", "confirm-release", "confirm-placement", "confirm-pickup", "confirm-empty-pickup")
    parser.add_argument("--execute-once", action="store_true",
                        help="move to ready and run one pick-and-place preflight automatically")
    parser.add_argument("--home-first", action="store_true",
                        help="return to zero, then continue to ready under the same enabled hold")
    parser.add_argument("--command", choices=("status", "move-ready", *skill_commands, "stop", "shutdown"))
    args = parser.parse_args(argv)
    transport_paths = (args.transport_profile, args.transport_directory, args.transport_top_calibration)
    if args.command is not None:
        if (args.socket is None or args.task_profile or args.live or args.home_only or args.recover_interrupted_home or args.arm_config
                or args.wrc_config or args.lift_config or args.camera_profile or args.target is not None
                or args.pick_place or args.record_dir or args.execute_once or args.home_first or any(transport_paths)
                or args.transport_box_reference):
            parser.error("use --socket and --command to control an existing session")
        print(send_command(args.socket, args.command))
        return 0
    if any(transport_paths) and not (all(transport_paths) and args.task_profile and args.live
                                     and args.pick_place and args.execute_once and args.record_dir):
        parser.error("loaded transfer requires the three transport paths and the live one-shot bound task")
    if args.transport_box_reference is not None and not all(transport_paths):
        parser.error("a box tracking reference requires a loaded transfer session")
    if args.task_profile:
        if (short_lift or observation_trial or capture_only or args.home_only or not args.pick_place or not args.live
                or args.record_dir is None):
            parser.error("--task-profile requires --live --pick-place and a new --record-dir")
        if any((args.arm_config, args.wrc_config, args.lift_config, args.camera_profile, args.target)):
            parser.error("--task-profile binds arm/camera/workspace/skill/target; do not mix individual overrides")
        if args.record_dir.exists():
            parser.error("--record-dir must be a new directory")
        try:
            from .wrist_task_profile import WristTaskProfile
            task = WristTaskProfile.load(args.task_profile)
            paths = task.snapshot(args.record_dir.with_name(args.record_dir.name + "-config"))
            args.arm_config, args.wrc_config = paths["arm"], paths["workspace"]
            args.lift_config, args.camera_profile, args.target = paths["skill"], paths["camera"], task.target
        except (ValueError, KeyError, OSError) as exc:
            parser.error(str(exc))
    if args.socket or not args.arm_config or not args.wrc_config:
        parser.error("use --arm-config and --wrc-config to prepare a new session")
    if args.home_first and not (args.live and args.pick_place and args.execute_once and not args.home_only):
        parser.error("--home-first requires --live --pick-place --execute-once")
    if args.recover_interrupted_home and not (args.live and (args.home_only or args.home_first)):
        parser.error("--recover-interrupted-home requires --live with --home-only or --home-first")
    if bool(args.lift_config) != bool(args.camera_profile) or (args.lift_config and (not args.live or args.home_only)):
        parser.error("a wrist skill requires --live, --lift-config and --camera-profile in a regular ready session")
    if args.pick_place and not args.lift_config:
        parser.error("--pick-place requires the wrist skill config")
    if args.execute_once and not args.pick_place:
        parser.error("--execute-once requires --pick-place")
    if short_lift and not args.lift_config:
        parser.error("short lift requires --live, --lift-config and --camera-profile")
    if observation_trial and not (args.lift_config and args.record_dir):
        parser.error("backup observation requires --live, --config, --camera-profile and --record-dir")
    if capture_only and not (args.lift_config and args.record_dir):
        parser.error("observation verification requires --live, --config, --camera-profile and --record-dir")
    place_trial = args.pick_place or capture_only
    if args.lift_config and not (place_trial or short_lift or observation_trial):
        parser.error("use --pick-place for formal execution or scripts/commissioning/short_lift.py for short-lift trials")
    if args.record_dir and not (place_trial or observation_trial):
        parser.error("--record-dir requires --pick-place")
    if args.record_dir is not None and args.record_dir.exists():
        parser.error("--record-dir must be a new directory")
    if args.target is not None and args.lift_config is None:
        parser.error("--target requires a wrist skill config")
    target = "yellow banana"
    skill = {}
    if args.lift_config:
        try:
            from .perception.yolo import YoloConfig
            from .skills.wrist_pick_and_place.support_surface import release_policy, validate_placement
            target = validate_target(args.target if args.target is not None else target,
                                     YoloConfig.load(args.lift_config).classes)
            skill = read_config(args.lift_config)
            validate_placement(skill, target, config_path=args.lift_config)
            if args.pick_place and release_policy(skill) == 'on_arrival' and args.record_dir is None:
                raise ValueError('arrival release requires --record-dir for post-release evidence')
            if skill.get('placement', {}).get('top_destination'):
                from .skills.wrist_pick_and_place.top_destination import validate_live_top_ready
                validate_live_top_ready(args.lift_config, skill['placement']['top_destination'])
        except ValueError as exc:
            parser.error(str(exc))

    from .skills.wrist_pick_and_place.scene_shape import KNOWN_WATER_SCOPE
    from .skills.wrist_pick_and_place.shape_survey import ShapeSurvey, VIEWS, needs_shape_survey
    survey = entry_check = None
    auto_bottle_evidence = (args.execute_once and target == "water bottle"
                            and skill.get("placement", {}).get("mode") == "on_top")
    if auto_bottle_evidence and args.record_dir is None:
        parser.error("water bottle execution requires --record-dir for evidence")
    if args.pick_place:
        four_views = needs_shape_survey(skill, target, args.lift_config)
        known_bottle = (skill.get("scene_shape") or {}).get("scope") == KNOWN_WATER_SCOPE
        if four_views or known_bottle:
            if args.record_dir is None:
                parser.error("bottle shape planning requires a new --record-dir")
            entry_check = ShapeSurvey(args.arm_config, args.lift_config, args.camera_profile,
                                     args.wrc_config, args.record_dir)
            survey = entry_check if four_views else None
    arm = read_config(args.arm_config)
    transport = None
    if any(transport_paths):
        if target != "yellow banana" or skill.get("placement", {}).get("mode", "inside_box") != "inside_box":
            parser.error("loaded transfer currently requires the banana and open box task")
        profile = read_config(args.transport_profile)
        calibration = read_config(args.transport_top_calibration)
        if (calibration.get("commissioned") is not True
                or calibration.get("registration_id") != profile.get("registration_id")
                or calibration.get("frame_id") != profile.get("frame_id")):
            parser.error("loaded transfer requires a commissioned matching top calibration")

        def observe_transport_box():
            return run_transport_box_observation(args.transport_top_calibration, args.record_dir / "transport-top",
                                                 box_reference=args.transport_box_reference)

        def plan_transport_release(held_q, payload):
            return prepare_live_lift(args.arm_config, args.lift_config, args.camera_profile, args.wrc_config,
                                     held_q, transport_payload=payload, record_dir=args.record_dir / "transport-release",
                                     target=target)

        try:
            transport = ArmTransport(profile, args.transport_directory, observe_transport_box, plan_transport_release)
        except (ValueError, OSError, KeyError, TypeError) as exc:
            parser.error(str(exc))
    from .gripper_geometry import geometry_urdf
    geometry_urdf(arm,args.arm_config)
    ready = arm["ready_pose"]
    if survey:
        ready = {**ready, "xyz_m": VIEWS["d"][0], "rpy_rad": VIEWS["d"][1]}
    elif args.pick_place and known_bottle:
        ready = {**ready, "waypoint_period_s": .02}
    config_dir = args.arm_config.resolve().parent
    hw_path = (config_dir / arm["hardware_config"]).resolve()
    urdf = (config_dir / arm["urdf"]).resolve()
    drive = RsSixAxisDrive(hw_path, arm["joint_names"])
    drive.operating_limits = OperatingLimits(arm)
    if entry_check and not args.home_first:
        entry_check.inspect_entry()
    drive.open()
    try:
        if any(mode != MIT_RUN_MODE for mode in drive.read_modes()):
            raise RuntimeError("all six arm motors must already be in MIT control mode")
        before, after = drive.read_positions(), drive.read_positions()
        if np.max(np.abs(after.q_rad - before.q_rad)) > 0.003:
            raise RuntimeError("arm must be stationary while preparing the ready path")
        start = (before.q_rad + after.q_rad) / 2
        safety_config = read_config(args.wrc_config)["safety"]
        joint_margin = float(safety_config.get("joint_margin", 0.02))
        home_speed = min(0.5, float(ready["commissioning_max_joint_velocity_rad_s"]))

        with redirect_stdout(sys.stderr):
            if args.home_only or args.home_first:
                from reBotArm_control_py.kinematics import load_robot_model

                kin = PreviewKinematics(load_robot_model(str(urdf)), arm["base_frame"], arm["wrist_frame"])
                apply_operating_limits(kin.model, arm)
                dwell, path, entry_points = 0.0, return_home_path(start, home_speed), 0
            else:
                dwell, path, kin, entry_points = plan_ready_path(start, ready, joint_margin, arm, hw_path, urdf)

        # Import after the project's SDK has loaded so WRC's vendored SDK cannot shadow it.
        from wrc_demo.config import Cfg
        from wrc_demo.safety.harness import SafetyHarness, SafetyLimits
        import pinocchio as pin

        limits = SafetyLimits.from_config(Cfg(safety_config))
        home_guard = SafetyHarness(replace(limits, joint_margin=0.0), kin)
        guard = home_guard if args.home_only else SafetyHarness(limits, kin)
        initial_guard = home_guard if args.home_first else guard
        initial_guard.heartbeat()
        initial_guard.begin_motion()
        try:
            rejected = path.first_rejected(initial_guard.approve)
            if rejected is not None:
                raise RuntimeError(f"startup waypoint {rejected} rejected: {initial_guard.violations[-1]}")
        finally:
            initial_guard.end_motion()

        if entry_check and not args.home_first:
            entry_check.check_entry(path, home_speed)

        gravity_data = kin.model.createData()

        def gravity_at(q: np.ndarray) -> np.ndarray:
            full = pin.neutral(kin.model)
            full[:6] = q
            torque = np.asarray(pin.computeGeneralizedGravity(kin.model, gravity_data, full)[:6]).copy()
            if not np.isfinite(torque).all() or np.any(np.abs(torque) > kin.model.effortLimit[:6]):
                raise ValueError("model gravity estimate exceeds URDF joint effort limits")
            return torque

        print(json.dumps({
            "status": "preflight_passed", "mode": "live" if args.live else "read_only",
            "target": "mechanical_zero" if (args.home_only or args.home_first) else "ready_pose",
            "target_xyz_m": kin.fk(path.points[-1])[:3, 3].tolist() if (args.home_only or args.home_first) else ready["xyz_m"],
            "waypoints": len(path.points) - 1, "initial_sdk_dwell_s": dwell,
            "limit_entry_waypoints": entry_points,
            "scheduled_motion_s": (len(path.points) - 1) * path.period_s,
            "start_pose_warning": guard.vet_pose(start),
            "nominal_gravity_nm": gravity_at(start).tolist(),
        }), flush=True)
        if args.live:
            def path_from_hold(q):
                if entry_check:
                    return entry_check.plan_entry_from_hold(q, ready, arm, hw_path, urdf, safety_config, home_speed,
                                                            capture_from_hold=args.home_first)
                _, planned, planned_kin, _ = plan_ready_path(q, ready, joint_margin, arm, hw_path, urdf)
                check = SafetyHarness(limits, planned_kin)
                check.begin_motion()
                rejected = planned.first_rejected(check.approve)
                if rejected is not None:
                    raise RuntimeError(f"ready waypoint {rejected} rejected from hold: {check.violations[-1]}")
                return planned

            # On hardware the start tracks a position target with a small steady
            # offset. Require the same offset limit as arrival plus low drift.
            arrival = ReadyLimits().arrival_tolerance_rad
            gripper, lift_prepare, backup_recapture = None, None, None
            if args.lift_config:
                automatic_backup = place_trial and skill.get("observation_fallback", {}).get("automatic") is True
                if not (observation_trial or capture_only):
                    settings = GripperSettings(float(skill["grasp_preview"]["max_jaw_width_m"]), **skill.get("gripper_rs", {}))
                    gripper = drive.attach_gripper(settings)
                    gripper.inspect()

                def lift_prepare(held):
                    return prepare_live_lift(args.arm_config, args.lift_config, args.camera_profile, args.wrc_config,
                                             held, place=place_trial, observation=observation_trial,
                                             allow_backup=automatic_backup, record_dir=args.record_dir, target=target,
                                             transport_pick=transport is not None)

                if automatic_backup:
                    def backup_recapture(held):
                        record = args.record_dir / "backup" if args.record_dir is not None else None
                        return prepare_live_lift(args.arm_config, args.lift_config, args.camera_profile, args.wrc_config,
                                                 held, place=True, record_dir=record, target=target,
                                                 transport_pick=transport is not None)

            placement_evidence = None
            if auto_bottle_evidence:
                def placement_evidence(control, phase, report):
                    output = args.record_dir / ("before-release" if phase == "await_release" else "after-release")
                    return run_bottle_evidence(control, Path(report["record_dir"]), output,
                                               args.lift_config, args.arm_config, args.camera_profile)

            release_recording = None
            if args.pick_place and args.record_dir is not None and skill.get('placement', {}).get('mode', 'inside_box') == 'inside_box':
                def release_recording(control, report):
                    return run_release_recording(args.camera_profile, args.record_dir / 'release-recording')

            run_session(
                drive, path, guard, gravity_at, max(0.8, dwell),
                limits=ReadyLimits(start_tolerance_rad=arrival), path_from_hold=path_from_hold,
                home_guard=home_guard, home_speed=home_speed, home_only=args.home_only,
                recover_interrupted_home=args.recover_interrupted_home, home_first=args.home_first,
                gripper=gripper, lift_prepare=lift_prepare, place_trial=place_trial, observation_trial=observation_trial,
                backup_recapture=backup_recapture, capture_only=capture_only, survey=survey,
                execute_once=args.execute_once, entry_check=entry_check, placement_evidence=placement_evidence,
                auto_bottle_cycle=(auto_bottle_evidence and release_policy(skill) == 'on_arrival'
                                   and skill["placement"].get("automatic_bottle_cycle") is True),
                verify_pickup=skill.get('placement',{}).get('verify_pickup',False),
                automatic_release=args.pick_place and release_policy(skill) == 'on_arrival',
                release_recording=release_recording,
                transport=transport,
            )
    finally:
        if not drive.may_be_enabled:
            drive.close_read_only()
    return 0


def run_transport_box_observation(calibration, output, *, box_reference=None):
    configs = Path(__file__).resolve().parents[2] / "configs"
    command = [sys.executable, "-m", "rebot_line_robot.line_docking.cli", "observe", "--live", "--stage", "place",
               "--camera-profile", str(configs / "cameras/gemini336_rgb.yaml"),
               "--detector-profile", str(configs / "perception/top_docking.yaml"),
               "--calibration", str(calibration), "--output", str(output)]
    if box_reference is not None:
        command.extend(("--box-reference", str(box_reference)))
    run = subprocess.run(command, capture_output=True, text=True, timeout=15,
                         env={**os.environ, **THREAD_LIMITS, "YOLO_OFFLINE": "true"})
    if run.returncode:
        raise RuntimeError(run.stderr.strip() or run.stdout.strip() or "top transport observation failed")
    return json.loads((output / "place-observation.json").read_text())


def run_bottle_evidence(control, plan_dir, output, config, arm, camera):
    """Capture a placement evidence pair outside the CAN feedback loop."""
    cmd = [sys.executable, "-m", "rebot_line_robot.commissioning.bottle_placement_evidence",
           "--socket", str(control), "--preflight", str(plan_dir / "preflight.json"),
           "--config", str(config), "--arm", str(arm), "--camera", str(camera), "--output", str(output)]
    process = subprocess.run(cmd, capture_output=True, text=True, timeout=15,
                             env={**os.environ, **THREAD_LIMITS})
    if process.returncode:
        raise RuntimeError(process.stderr.strip().splitlines()[-1] if process.stderr.strip() else "capture failed")
    result = json.loads(process.stdout)
    return {"report": str(output / "evidence.json"), "images": str(output / "pair.jpg"),
            "position_check": result.get("position_check"), "retreat_check": result.get("retreat_check"),
            "upright_confirmed": result.get("upright_confirmed"),
            "swept_retreat_checked": result.get("swept_retreat_checked"),
            "frame_t_s": result["frames"][-1]["frame_t_s"]}


def run_release_recording(camera, output):
    command = [sys.executable, '-m', 'rebot_line_robot.skills.wrist_pick_and_place.release_recording',
               '--camera-profile', str(camera), '--output', str(output)]
    run = subprocess.run(command, capture_output=True, text=True, timeout=25,
                         env={**os.environ, **THREAD_LIMITS})
    if run.returncode:
        raise RuntimeError(run.stderr.strip().splitlines()[-1] if run.stderr.strip() else 'release recording failed')
    return json.loads(run.stdout)


def log_release_recording(task):
    try:
        log_session({'status': 'release_recording_ready', **task.result()})
    except (RuntimeError, OSError, ValueError, subprocess.SubprocessError) as exc:
        log_session({'status': 'release_recording_unavailable', 'cause': str(exc)})


def joint_margin_entry_target(q: np.ndarray, bounds: tuple[np.ndarray, np.ndarray], margin: float) -> np.ndarray | None:
    lower, upper = bounds
    inner_low, inner_high = lower + margin, upper - margin
    below, above = q < inner_low, q > inner_high
    if not np.any(below | above):
        return None
    if np.any(q < lower - 0.01) or np.any(q > upper + 0.01) or np.any(inner_high - inner_low <= 0.01):
        raise RuntimeError("arm is outside the supported near-limit entry range")
    # Escape the WRC margin with strict forward progress before the SDK's
    # joint clipping can generate duplicated points near mechanical zero.
    entry = q.copy()
    entry[below] = inner_low[below] + 0.005
    entry[above] = inner_high[above] - 0.005
    return entry


@contextmanager
def shutdown_signals(handler):
    previous = {sig: signal.signal(sig, handler) for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    try:
        yield
    finally:
        for sig, old_handler in previous.items():
            signal.signal(sig, old_handler)


def run_session(
    drive, path, guard, gravity_at, dwell_s: float, *, path_from_hold, limits: ReadyLimits, home_guard, home_speed: float,
    home_only: bool = False, recover_interrupted_home: bool = False, gripper=None, lift_prepare=None, place_trial: bool = False,
    observation_trial: bool = False,
    backup_recapture=None, capture_only: bool = False, survey=None,
    execute_once: bool = False, entry_check=None, placement_evidence=None,
    home_first: bool = False, auto_bottle_cycle: bool = False, verify_pickup: bool = False,
    automatic_release: bool = False, release_recording=None, transport=None,
) -> None:
    if automatic_release and (not place_trial or capture_only or gripper is None or lift_prepare is None):
        raise ValueError('arrival release requires an executable pick-and-place session')
    if auto_bottle_cycle and (not execute_once or placement_evidence is None):
        raise ValueError("automatic bottle release requires automatic execution and retreat evidence")
    if home_first and (home_only or not (execute_once and place_trial)):
        raise ValueError("startup home requires an automatic pick-and-place session")
    if recover_interrupted_home and not (home_only or home_first):
        raise ValueError("interrupted-session recovery requires a checked home before any task")
    if observation_trial and (place_trial or gripper is not None):
        raise ValueError("backup observation requires a gripper-free commissioning session")
    if capture_only and (not place_trial or observation_trial or gripper is not None or home_only):
        raise ValueError("capture-only verification requires a gripper-free pick-and-place plan")
    if backup_recapture is not None and not (place_trial and lift_prepare is not None and (gripper is not None or capture_only)):
        raise ValueError("automatic backup requires a pick-and-place session")
    entry_check = entry_check or survey
    auto_move_requested = False
    stop = Event()
    shutdown = Event()
    cancel_continuation = Event()

    def signal_shutdown(*_):
        cancel_continuation.set()
        shutdown.set()

    loop = None
    homing = False
    startup_home = home_first
    home_verified = False
    trial_completion = None
    shutdown_failure = None
    lift_plan = None
    lift_attempted = False
    lift = None
    placement_report = None
    evidence_task = None
    release_recording_task = None
    recording_started = False
    automatic_retreat_frame_t = None
    transport_fault = None
    home_release = None
    survey_moving = False
    backup_home = None
    recapture_started_at = None
    trial_command = b"pick-place-once" if place_trial else b"lift-once"
    trial_state = "place" if place_trial else "lift"
    plan_passed = "trajectory_preflight_passed" if place_trial else "lift_plan_passed"
    if observation_trial:
        trial_command, trial_state, plan_passed = b"move-backup", "backup", "observation_pose_preview_passed"
    if capture_only:
        trial_command = b"preflight-once"
    with (
        shutdown_signals(signal_shutdown),
        tempfile.TemporaryDirectory(prefix="rebot-ready-") as directory,
        socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as server,
        ThreadPoolExecutor(max_workers=1) as planner,
    ):
        control = Path(directory) / "control.sock"
        server.bind(str(control))
        server.setblocking(False)
        log_session({"socket": str(control), "status": "starting_static_hold"})
        plan = None
        planned_path = None
        planning_fault = None
        if transport is not None:
            transport.begin()
        try:
            initial = drive.begin_hold(
                path.points[0], gravity_at, stop_requested=stop.is_set, recover_interrupted_home=recover_interrupted_home,
            )
        except RuntimeError as exc:
            if not drive.may_be_enabled:
                if transport is not None:
                    transport.finish()
                raise
            status = ReadyDriveStatus("fault", str(exc))
        else:
            if startup_home:
                log_session({"status": "home_first_started", "t_s": time.monotonic()})
                home_guard.heartbeat()
                home_guard.begin_motion()
                home_limits = replace(limits, arrival_tolerance_rad=HOME_TOLERANCE_RAD)
                loop = ReadyDriveLoop(drive, path, initial, home_guard.approve, gravity_at, 0.4, home_limits)
                homing = True
            else:
                loop = ReadyDriveLoop(drive, path, initial, guard.approve, gravity_at, dwell_s, limits, auto_start=False)
                if not home_only:
                    plan = planner.submit(path_from_hold, initial.q_rad.copy())
            status = ReadyDriveStatus("checking_initial_hold")

        displayed = None
        while True:
            start = time.monotonic()
            if transport is not None and transport_fault is None and home_release is None:
                try:
                    if stop.is_set() or (shutdown.is_set() and lift is not None):
                        raise RuntimeError("transport_operator_stop")
                    transport.check_axis(start)
                except (RuntimeError, ValueError, OSError, KeyError, TypeError) as exc:
                    transport_fault = str(exc)
                    stop.set()
                    if lift is not None:
                        lift.stop(transport_fault)
                    transport.invalidate(start)
                    log_session({"status": "transport_blocked", "cause": transport_fault, "t_s": start})
            if stop.is_set() and loop is not None:
                loop.stop()
            try:
                command, sender = server.recvfrom(256)
            except BlockingIOError:
                command, sender = None, None
            if command == b"status":
                reply(server, sender, "ok", status)
                command, sender = None, None
            if (command is None and execute_once and not stop.is_set() and not shutdown.is_set()
                    and not homing and not home_verified and home_release is None):
                if status.state == "holding_start" and planned_path is not None and not auto_move_requested:
                    command = b"move-ready"
                elif status.state == "holding" and not lift_attempted:
                    command = trial_command
            if command is not None:
                outcome = "ok"
                if command == b"stop":
                    cancel_continuation.set()
                    shutdown.clear()
                    stop.set()
                    if loop is not None:
                        loop.stop()
                    outcome = "stop_requested"
                elif command == b"move-ready":
                    auto_move_requested = True
                    if not stop.is_set() and not shutdown.is_set() and not homing and status.state == "holding_start" and planned_path is not None:
                        try:
                            guard.heartbeat()
                            guard.begin_motion()
                            outcome = "move_queued" if loop.request_move(planned_path) else "move_rejected"
                        except Exception:
                            stop.set()
                            loop.stop()
                            outcome = "move_rejected"
                    else:
                        outcome = "move_rejected"
                elif command == trial_command:
                    if (lift_prepare is not None and not lift_attempted and not stop.is_set() and not shutdown.is_set() and not homing
                            and status.state == "holding" and drive.held_position is not None):
                        lift_attempted = True
                        lift_plan = planner.submit(survey or lift_prepare, drive.held_position)
                        outcome = f"{trial_state}_preflight_requested"
                    else:
                        outcome = f"{trial_state}_rejected"
                elif command == b"confirm-support":
                    outcome = "support_confirmed" if lift is not None and not stop.is_set() and lift.confirm_support() else "support_rejected"
                elif command == b"confirm-release":
                    outcome = "release_confirmed" if lift is not None and not stop.is_set() and lift.confirm_release() else "release_rejected"
                elif command == b"confirm-placement":
                    outcome = "placement_confirmed" if lift is not None and not stop.is_set() and lift.confirm_placement() else "placement_rejected"
                elif command == b'confirm-pickup':
                    outcome = 'pickup_confirmed' if lift is not None and not stop.is_set() and lift.confirm_pickup() else 'pickup_rejected'
                elif command == b'confirm-empty-pickup':
                    outcome = 'empty_pickup_confirmed' if lift is not None and not stop.is_set() and lift.confirm_empty_pickup() else 'empty_pickup_rejected'
                elif command == b"shutdown":
                    if sender is not None:
                        cancel_continuation.set()
                    shutdown.set()
                    outcome = "shutdown_requested"
                else:
                    outcome = "unknown_command"
                if sender is not None:
                    reply(server, sender, outcome, status)
                else:
                    log_session({"t_s": start, "command": command.decode(), "outcome": outcome})

            if home_release is not None:
                if stop.is_set():
                    home_release.stop()
                if shutdown.is_set():
                    shutdown.clear()
                    home_release.retry()
                status = home_release.cycle(time.monotonic)
                if status.state == "released":
                    if transport is not None:
                        transport.finish()
                    # CAN has already been released. Finishing evidence here cannot
                    # prolong an enabled arm hold or delay the physical retreat.
                    if release_recording_task is not None:
                        log_release_recording(release_recording_task)
                        release_recording_task = None
                    if home_release.gripper_position_rad is not None:
                        log_session({"status": "gripper_home_confirmed", "position_rad": home_release.gripper_position_rad,
                                     "reset_confirmed": True})
                    log_session({"status": "home_confirmed"})
                    log_session(trial_completion or {"status": "released"})
                    return
                if status.state == "fault":
                    cancel_continuation.set()
                if status != displayed:
                    log_session({"t_s": time.monotonic(), "state": status.state, "cause": status.cause})
                    displayed = status
                time.sleep(max(0.0, 0.01 - (time.monotonic() - start)))
                continue

            if lift is not None:
                if stop.is_set() or shutdown.is_set():
                    lift.stop()
                if shutdown.is_set() and not gripper.may_be_enabled:
                    loop.feedback = lift.feedback
                    lift = None
                else:
                    shutdown.clear()  # A possible suspended load must remain supported.
                    lift_status = lift.cycle(time.monotonic)
                    if transport is not None and transport_fault is None:
                        try:
                            if lift_status.state == "fault":
                                raise RuntimeError(lift_status.cause or "transport_arm_fault")
                            if lift_status.state == "await_transport":
                                release = transport.tick(lift, time.monotonic(), planner, placement_report)
                                if release is not None:
                                    log_session({"status": "transport_release_preflight_passed", "report": release})
                                    placement_report = {**placement_report, **release}
                        except (RuntimeError, ValueError, OSError, KeyError, TypeError, subprocess.SubprocessError) as exc:
                            transport_fault = str(exc)
                            lift.stop(transport_fault)
                            transport.invalidate(time.monotonic())
                            log_session({"status": "transport_blocked", "cause": transport_fault, "t_s": time.monotonic()})
                    if lift_status.state == "complete":
                        home_verified = True
                        trial_completion = {
                            "status": "empty_grasp_parked" if lift_status.cause == "empty_grasp" else "released",
                            "trial": "wrist_pick_and_place" if place_trial else "short_lift",
                        }
                        home_release = HomeRelease(drive, gripper, lift.feedback, limits)
                        continue
                    status = ReadyDriveStatus(f"{trial_state}_{lift_status.state}", lift_status.cause)
                    if release_recording_task is not None and release_recording_task.done():
                        log_release_recording(release_recording_task)
                        release_recording_task = None
                    if evidence_task is not None and evidence_task.done():
                        try:
                            evidence = evidence_task.result()
                            log_session({"status": "placement_evidence_ready", **evidence})
                            position = evidence.get("position_check") or {}
                            supported = (position.get("status") == "position_check_passed"
                                         or (evidence.get("swept_retreat_checked") is True
                                             and position.get("stationary_on_support") is True))
                            safe_retreat = (
                                auto_bottle_cycle and lift_status.state == "await_placement_check"
                                and supported
                                and (evidence.get("retreat_check") or {}).get("status") == "passed"
                                and evidence.get("upright_confirmed") is True
                            )
                            automatic_retreat_frame_t = evidence.get("frame_t_s") if safe_retreat else None
                            if auto_bottle_cycle and automatic_retreat_frame_t is None:
                                log_session({"status": "automatic_retreat_blocked", "t_s": time.monotonic()})
                        except (RuntimeError, OSError, ValueError, subprocess.SubprocessError) as exc:
                            log_session({"status": "placement_evidence_unavailable", "cause": str(exc)})
                        evidence_task = None
                    if status != displayed:
                        log_session({"t_s": time.monotonic(), "state": status.state, "cause": status.cause})
                        if (automatic_release or auto_bottle_cycle) and lift_status.state == "await_release" and not stop.is_set():
                            if not lift.confirm_release():
                                lift.stop("automatic_release_rejected")
                            else:
                                log_session({"status": "automatic_release_requested", "t_s": time.monotonic()})
                        elif (placement_evidence is not None and evidence_task is None
                              and lift_status.state in {"await_release", "await_placement_check"}):
                            evidence_task = planner.submit(placement_evidence, control, lift_status.state, placement_report)
                        if (release_recording is not None and not recording_started
                                and lift_status.state == 'releasing'):
                            recording_started = True
                            release_recording_task = planner.submit(release_recording, control, placement_report)
                            log_session({'status': 'release_recording_started', 't_s': time.monotonic(),
                                         'judgment': 'after_motion'})
                        displayed = status
                    if (automatic_retreat_frame_t is not None and lift_status.state == "await_placement_check"
                            and not stop.is_set()):
                        if not 0 <= time.monotonic() - automatic_retreat_frame_t <= 5.0:
                            automatic_retreat_frame_t = None
                            log_session({"status": "automatic_retreat_blocked", "cause": "placement_evidence_expired",
                                         "t_s": time.monotonic()})
                        elif lift.confirm_placement():
                            automatic_retreat_frame_t = None
                            log_session({"status": "automatic_retreat_requested", "t_s": time.monotonic()})
                    time.sleep(max(0.0, 0.01 - (time.monotonic() - start)))
                    continue

            release = False
            if shutdown.is_set():
                shutdown.clear()
                if home_verified:
                    stop.clear()
                    release = True  # A prior release attempt failed at zero.
                elif not homing:
                    shutdown_failure = None
                    stop.set()
                    if loop is not None:
                        loop.stop()
                    guard.end_motion()
                    try:
                        if loop is None or drive.fault or drive.held_position is None:
                            raise RuntimeError("homing requires a healthy six-axis hold")
                        feedback = loop.feedback
                        if not 0 <= time.monotonic() - feedback.t_s <= limits.feedback_max_age_s:
                            raise RuntimeError("homing requires fresh six-axis feedback")
                        held = drive.held_position
                        if np.max(np.abs(feedback.q_rad - held)) > limits.start_tolerance_rad:
                            raise RuntimeError("homing requires joints close to the held position")
                        if (entry_check is not None and backup_home is not None and
                                not np.array_equal(held, backup_home.points[0]) and
                                np.max(np.abs(held)) > HOME_TOLERANCE_RAD):
                            raise RuntimeError("survey stopped between checked exits; retaining control")
                        home_path = backup_home if backup_home is not None and np.array_equal(held, backup_home.points[0]) else return_home_path(held, home_speed)
                        home_guard.heartbeat()
                        home_guard.begin_motion()
                        initial = JointRead(feedback.t_s, feedback.t_s, feedback.q_rad.copy())
                        home_limits = replace(limits, arrival_tolerance_rad=HOME_TOLERANCE_RAD)
                        loop = ReadyDriveLoop(drive, home_path, initial, home_guard.approve, gravity_at, 0.4, home_limits)
                    except Exception as exc:
                        home_guard.end_motion()
                        shutdown_failure = str(exc)
                    else:
                        stop.clear()
                        homing = True

            if loop is None:
                try:
                    drive.flush_hold()
                except Exception as exc:
                    status = ReadyDriveStatus("fault", str(exc))
            else:
                status = loop.cycle(time.monotonic)
                if not homing and plan is not None and plan.done():
                    try:
                        planned_path = plan.result()
                        if entry_check is not None and hasattr(entry_check, "entry_exit"):
                            backup_home = entry_check.entry_exit
                            observation = getattr(entry_check, "entry_observation", None)
                            if observation is not None:
                                log_session({"status": "bottle_entry_verified", "t_s": time.monotonic(), **observation})
                    except Exception as exc:
                        planning_fault = str(exc)
                        stop.set()
                        loop.stop()
                        held = drive.held_position
                        if home_first and held is not None and np.array_equal(held, np.zeros(6)):
                            shutdown.set()
                    plan = None
                if homing:
                    if status.state == "holding":
                        homing = False
                        home_guard.end_motion()
                        if startup_home and not cancel_continuation.is_set() and not shutdown.is_set():
                            startup_home = False
                            feedback = loop.feedback
                            zero = drive.held_position
                            initial = JointRead(feedback.t_s, feedback.t_s, zero.copy())
                            loop = ReadyDriveLoop(drive, path, initial, guard.approve, gravity_at, limits.settle_s,
                                                  limits, auto_start=False)
                            plan = planner.submit(path_from_hold, zero.copy())
                            status = ReadyDriveStatus("preparing_ready_path")
                            log_session({"status": "home_first_completed", "t_s": time.monotonic(),
                                         "continuing_under_hold": True})
                        else:
                            home_verified = True
                            release = True
                    elif status.state in {"fault", "stopped"}:
                        stop.set()
                        homing = False
                        home_guard.end_motion()
                        shutdown_failure = status.cause or status.state
                        if home_guard.violations and shutdown_failure.startswith(("path_precheck_rejected", "waypoint_rejected:")):
                            shutdown_failure += f": {home_guard.violations[-1]}"
                    else:
                        status = ReadyDriveStatus("homing", status.state)
                elif planning_fault is not None:
                    status = ReadyDriveStatus("fault", planning_fault)
                elif status.state == "holding_start" and planned_path is None and not home_only:
                    status = ReadyDriveStatus("preparing_ready_path")
                elif status.state == "fault" and status.cause and status.cause.startswith("waypoint_rejected:") and guard.violations:
                    status = ReadyDriveStatus("fault", f"{status.cause}: {guard.violations[-1]}")
                if status.state in {"holding", "stopped", "fault"}:
                    guard.end_motion()
                if survey_moving and status.state == "holding" and not homing and not stop.is_set():
                    survey_moving = False
                    lift_plan = planner.submit(survey, drive.held_position)
                if survey is None and entry_check is None and backup_home is not None and not homing and not home_verified and status.state == "holding":
                    status = ReadyDriveStatus("backup_holding")
                    if (backup_recapture is not None and recapture_started_at is None and lift_plan is None
                            and not stop.is_set() and not shutdown.is_set()):
                        recapture_started_at = time.monotonic()
                        lift_plan = planner.submit(backup_recapture, drive.held_position)
                        log_session({"status": "place_backup_capture_requested"})
            if lift_plan is not None and lift_plan.done():
                try:
                    report, legs, payload_gravity = lift_plan.result()
                    log_session({f"{trial_state}_preflight": report})
                    frame_t = report.get("frame_t_s")
                    use_backup = (observation_trial and report["status"] == plan_passed) or (
                        backup_recapture is not None and backup_home is None and report["status"] == BACKUP_OBSERVATION_READY
                        and report["observation_fallback"]["eligible"] is True
                        and (capture_only or not gripper.may_be_enabled)
                    )
                    accepted_plan = report["status"] == plan_passed or use_backup
                    holding = status.state in {"holding", "backup_holding"} and not homing and not home_verified and not stop.is_set() and not shutdown.is_set()
                    fresh = (isinstance(frame_t, (int, float)) and 0 <= time.monotonic() - frame_t <= 5.0
                             and (recapture_started_at is None or frame_t >= recapture_started_at))
                    if survey is not None and report["status"] == "survey_observation_ready" and holding and fresh:
                        move = legs["backup_observation"]
                        feedback = loop.feedback
                        guard = move.guard
                        guard.heartbeat()
                        guard.begin_motion()
                        initial = JointRead(feedback.t_s, feedback.t_s, feedback.q_rad.copy())
                        loop = ReadyDriveLoop(drive, move.path, initial, guard.approve, gravity_at, 0.4, limits)
                        backup_home = legs["return_to_mechanical_zero"].path
                        survey_moving = True
                    elif accepted_plan and holding and fresh:
                        if use_backup:
                            backup = legs["backup_observation"]
                            feedback = loop.feedback
                            initial = JointRead(feedback.t_s, feedback.t_s, feedback.q_rad.copy())
                            guard = backup.guard
                            guard.heartbeat()
                            guard.begin_motion()
                            loop = ReadyDriveLoop(drive, backup.path, initial, guard.approve, gravity_at, 0.4, limits)
                            backup_home = legs["return_to_mechanical_zero"].path
                        elif capture_only:
                            frames = 1 if recapture_started_at is None else 2
                            log_session({"status": "place_capture_verified", "frames": frames})
                            shutdown.set()
                        else:
                            placement_report = report
                            if verify_pickup and report.get('verify_pickup') is not True:
                                raise RuntimeError('worker omitted checked pickup verification and rollback')
                            if transport is not None:
                                transport.check_initial_plan(legs, report, limits.arrival_tolerance_rad)
                            lift = LiveLift(drive, gripper, legs, report["grasp"]["required_jaw_opening_m"], loop.feedback, gravity_at, limits,
                                            hold_open_during_retreat=report.get("placement_mode") == "on_top",
                                            payload_gravity=payload_gravity if report.get("payload") is not None else None,
                                            verify_pickup=verify_pickup, wait_for_transport=transport is not None)
                    elif holding:
                        if accepted_plan:
                            cause = "scene_frame_expired"
                        elif report["status"] == BACKUP_OBSERVATION_READY:
                            cause = "backup_observation_not_allowed"
                        else:
                            cause = report.get("backup_plan", report)["status"]
                        log_session({"status": f"{trial_state}_preflight_rejected", "cause": cause})
                        shutdown.set()
                except Exception as exc:
                    log_session({"status": f"{trial_state}_preflight_rejected", "cause": str(exc)})
                    if status.state in {"holding", "backup_holding"} and not stop.is_set():
                        shutdown.set()
                lift_plan = None
            if release and not stop.is_set():
                home_release = HomeRelease(drive, gripper, loop.feedback, limits)
            if shutdown_failure is not None:
                status = ReadyDriveStatus("fault", f"shutdown: {shutdown_failure}")
            if status.state in {"fault", "stopped"}:
                cancel_continuation.set()
            if status != displayed:
                log_session({"t_s": time.monotonic(), "state": status.state, "cause": status.cause})
                displayed = status
            time.sleep(max(0.0, 0.01 - (time.monotonic() - start)))


def log_session(message: dict) -> None:
    try:
        print(json.dumps(message), flush=True)
    except BrokenPipeError:
        pass  # Keep holding if the log reader disconnects.


def reply(server, sender, outcome: str, status: ReadyDriveStatus) -> None:
    try:
        server.sendto(json.dumps({"outcome": outcome, "state": status.state, "cause": status.cause}).encode(), sender)
    except OSError:
        pass  # The requesting process may have exited. Keep servicing the arm.


def send_command(control: Path, command: str) -> str:
    with tempfile.TemporaryDirectory(prefix="rebot-client-") as directory, socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as client:
        client.bind(str(Path(directory) / "client.sock"))
        client.settimeout(2)
        client.sendto(command.encode(), str(control))
        return client.recv(4096).decode()


if __name__ == "__main__":
    raise SystemExit(main())
