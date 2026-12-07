"""Read-only evidence for a blue-cap bottle at a stationary release pose."""
import argparse
from contextlib import nullcontext
import json
import time
from pathlib import Path

import cv2
import numpy as np

from ..perception.blue_cap import find_blue_cap
from ..perception.observe import WristObserver, read_config
from ..perception.realsense import open_d405


def assess(report, sample):
    if (report["status"] != "trajectory_preflight_passed" or report["target"] != "water bottle"
            or (report["destination"] != "green box" and report.get("destination_geometry") != "table_region")
            or sample.base_from_optical is None):
        raise ValueError("need a registered frame and this bottle's accepted preflight")
    release = np.asarray(report["release_base_matrix"])
    grasp = np.asarray(report["grasp"]["grasp_base_matrix"])
    transform = release @ np.linalg.inv(grasp)
    lid = np.array(report["grasp_constraint"]["center_base_xyz_m"])
    expected = transform[:3,:3] @ lid + transform[:3,3]
    frame = sample.frame
    actual, diagnostics = find_blue_cap(sample, expected)
    plane = report["support_surface"]
    theta = np.asarray(plane["plane_coefficients"])
    delta=actual-expected
    outline=np.asarray(report["scene_shape"]["footprint_base_xy_m"])
    landed=np.c_[outline,np.full(len(outline),lid[2])]@transform[:3,:3].T+transform[:3,3]
    landed[:,:2]+=delta[:2]
    polygon=np.asarray(plane["polygon_base_xy_m"],np.float32)
    margin=min(cv2.pointPolygonTest(polygon,tuple(map(float,xy)),True) for xy in landed[:,:2])
    return {"frame_t_s":frame.frame_t_s,"cap_base_m":actual.tolist(),"cap_offset_m":delta.tolist(),
            "estimated_footprint_margin_m":margin,"cap_height_over_support_m":float(actual[2]-np.r_[actual[:2],1.]@theta),
            "assumption": ("same upright axisymmetric bottle; verify visually" if report["scene_shape"].get("axisymmetric")
                          else "same upright bottle and observed yaw; verify visually"),
            "source":sample.base_status,"cap_face":diagnostics}


def summarize_pair(report, measurements, settings, *, after_release):
    """Compute the objective portion of the visual placement check."""
    shape = report["scene_shape"]
    reserve = shape["cap_position_reserve_m"]
    required = settings["landing_margin_m"]
    lower_margin = min(m["estimated_footprint_margin_m"] for m in measurements) - reserve
    movement = float(np.linalg.norm(np.subtract(*[m["cap_base_m"] for m in measurements])))
    heights = np.array([m["cap_height_over_support_m"] for m in measurements])
    estimate = shape["cap_to_table_height_m"]
    low, high = shape.get("cap_height_bounds_m", (estimate, estimate))
    height_difference = heights - estimate
    height_reserve = report["support_surface"]["depth_reserve_m"] + reserve
    max_gap = 0 if after_release else settings["maximum_release_gap_m"]
    height_ok = bool(np.all((low - height_reserve <= heights) & (heights <= high + max_gap + height_reserve)))
    stationary = movement <= reserve
    if lower_margin < required:
        status = "footprint_margin_below_requirement"
    elif not stationary:
        status = "cap_motion_exceeds_measurement_reserve"
    elif not height_ok:
        status = "height_inconsistent_with_box_top"
    else:
        status = "position_check_passed"
    return {
        "status": status,
        "conservative_footprint_margin_m": lower_margin,
        "required_footprint_margin_m": required,
        "stationary_on_support": bool(after_release and lower_margin > 0 and stationary and height_ok),
        "cap_motion_m": movement,
        "cap_position_reserve_m": reserve,
        "height_difference_m": height_difference.tolist(),
    }


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ("preflight","config","arm","camera","output"):
        parser.add_argument("--"+key,type=Path,required=True)
    parser.add_argument("--replay",type=Path)
    parser.add_argument("--socket",type=Path,help="current placement controller for read-only phase checks")
    args=parser.parse_args()
    if not args.replay and args.socket is None:
        parser.error("live evidence needs the active session --socket")
    from ..ready_session import send_command
    def phase():
        reply=json.loads(send_command(args.socket,"status"))
        if reply.get("outcome")!="ok" or reply.get("state") not in {"place_await_release","place_await_placement_check"}:
            raise ValueError("controller is not holding at a placement observation phase")
        return reply["state"]
    initial_phase=None if args.replay else phase()
    plan = json.loads(args.preflight.read_text())
    report = plan["report"]
    observer=WristObserver(args.config,arm_profile=args.arm,camera_profile=args.camera,replay=args.replay)
    args.output.mkdir(parents=True,exist_ok=False)
    measurements = []
    images = []
    if not args.replay:
        from reBotArm_control_py.kinematics import load_robot_model
        from ..sdk_trajectory_preview import PreviewKinematics

        arm_values = read_config(args.arm)
        model = load_robot_model(str((args.arm.parent / arm_values["urdf"]).resolve()))
        kinematics = PreviewKinematics(model, arm_values["base_frame"], arm_values["wrist_frame"])
        planned = np.asarray(report["release_base_matrix"])

    camera = nullcontext(None) if args.replay else open_d405(read_config(args.camera))
    with camera as capture:
        for index in range(1 if args.replay else 2):
            if index:
                time.sleep(.25)
            sample = observer.capture_replay() if args.replay else observer.capture_live(capture=capture)
            cv2.imwrite(str(args.output / f"frame-{index}.jpg"), sample.frame.bgr)
            images.append(sample.frame.bgr)
            if not args.replay:
                observer.save_live_capture(args.output / f"frame-{index}.npz", sample)
                stamp = sample.frame.frame_t_s
                if (initial_phase != phase() or sample.base_status != "nominal_urdf_static"
                        or sample.feedback.get("source") != "passive_can"
                        or not report["frame_t_s"] < stamp or not 0 <= time.monotonic() - stamp < 5):
                    raise ValueError("missing fresh registered feedback at the current placement phase")
                actual = kinematics.fk(sample.joints_rad)
                if (np.linalg.norm(actual[:3, 3] - planned[:3, 3]) > .01
                        or np.linalg.norm(actual[:3, :3] - planned[:3, :3]) > .06):
                    raise ValueError("observed wrist pose differs from this plan's release pose")
            measurements.append(assess(report, sample))
    result = {"source": "rgbd_replay" if args.replay else "live_d405", "frames": measurements, "phase": initial_phase}
    if len(measurements) == 2:
        cv2.imwrite(str(args.output / "pair.jpg"), np.vstack(images))
        result["cap_motion_m"] = float(np.linalg.norm(np.subtract(*[m["cap_base_m"] for m in measurements])))
        # Preflights recorded before the reference model did not include these fields.
        if {"cap_position_reserve_m", "cap_to_table_height_m"} <= report["scene_shape"].keys():
            settings = read_config(args.config)["placement"]
            result["position_check"] = summarize_pair(report, measurements, settings,
                after_release=initial_phase == "place_await_placement_check")
        geometry = report.get("placed_bottle_retreat_geometry")
        if geometry is not None and initial_phase == "place_await_placement_check":
            tilt_limit = read_config(args.config)["cylinder_top_grasp"]["lid_max_tilt_deg"]
            result["upright_confirmed"] = all(m["cap_face"]["base_tilt_deg"] <= tilt_limit for m in measurements)
            from ..skills.wrist_pick_and_place.surface_place import check_observed_bottle_retreat

            result["retreat_check"] = check_observed_bottle_retreat(
                geometry, plan["legs"], kinematics, [m["cap_offset_m"][:2] for m in measurements],
                report["scene_shape"]["cap_position_reserve_m"], start_q=sample.joints_rad,
            )
            result["swept_retreat_checked"] = geometry.get("swept") is True
    (args.output/"evidence.json").write_text(json.dumps(result,indent=2))
    print(json.dumps(result))


if __name__=="__main__":
    main()
