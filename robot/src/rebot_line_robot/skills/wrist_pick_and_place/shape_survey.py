"""One session, four stationary D405 captures, then a fresh pick/place plan."""
from pathlib import Path
import json
import os
import subprocess
import sys
import tempfile
import time
from dataclasses import replace

import numpy as np
import yaml

from ...perception.observe import WristObserver, read_config
from .lift_worker import THREAD_LIMITS, prepare_live_lift, reconstruct_plan

# Finish at the validated grasp observation A. Names also identify the
# registration chain (A->B->C and A->D), independent of capture order.
VIEWS = {
    "d": ([.42, 0., .30], [0., .95, 0.]),
    "c": ([.30, -.22, .30], [0., .70, 0.]),
    "b": ([.30, -.15, .30], [0., .70, 0.]),
    "a": ([.30, 0., .30], [0., .95, 0.]),
}
OBSERVATION = "survey_observation_ready"


def survey_views(values):
    """Allow independently preflighted intermediate views; keep entry and final A fixed."""
    views = {name:(list(xyz),list(rpy)) for name,(xyz,rpy) in VIEWS.items()}
    overrides = values.get('shape_survey', {}).get('intermediate_views', {})
    if not isinstance(overrides,dict) or not set(overrides) <= {'b','c'}:
        raise ValueError('only intermediate survey views B/C may be configured')
    for name, pose in overrides.items():
        if not isinstance(pose,dict) or set(pose) != {'xyz_m','rpy_rad'}:
            raise ValueError('survey intermediate pose requires xyz_m and rpy_rad')
        xyz, rpy = np.asarray(pose['xyz_m'],float), np.asarray(pose['rpy_rad'],float)
        if xyz.shape != (3,) or rpy.shape != (3,) or not np.isfinite([xyz,rpy]).all():
            raise ValueError('survey intermediate pose must contain six finite values')
        views[name] = (xyz.tolist(),rpy.tolist())
    return views


def needs_shape_survey(values, target, config_path=None):
    if values.get("placement", {}).get("mode") != "on_top" or target != "water bottle":
        return False
    if values.get("shape_survey", {}).get("force") is True:
        return True
    if values.get("scene_shape") is None:
        return True
    if config_path is not None:
        from .scene_shape import KNOWN_WATER_SCOPE, load_scene_shape
        _, meta, _ = load_scene_shape(values, config_path, target)
        if meta.get("scope") == KNOWN_WATER_SCOPE:
            return False
        if any(v.get("source") == "rgbd_replay" for v in meta["views"]):
            return True
        age = time.monotonic() - max(v["frame_t_s"] for v in meta["views"])
        return not 0 <= age <= 3600
    return False


def resolve_config(config):
    values = read_config(config)
    for section, key in (("yolo", "model"), ("yolo", "text_encoder"),
                         ("cylinder_top_grasp", "template_file")):
        values[section][key] = str((config.parent / values[section][key]).resolve())
    return values


def checked_survey_exit(path, home_speed, kin, limits):
    from ...ready_motion import JointPath, return_home_path
    from wrc_demo.safety.harness import SafetyHarness
    from .pick_place_preflight import check_stage
    lower, upper = kin.joint_limits
    # The measured start can lie just beyond a hard limit while parked.
    # Reverse only the interior portion, then command exact mechanical zero.
    interior = np.flatnonzero(np.all((path.points >= lower + limits.joint_margin)
                                     & (path.points <= upper - limits.joint_margin), axis=1))
    if not len(interior):
        raise ValueError("survey entry has no interior join for the zero return")
    join = interior[0]
    tail = return_home_path(path.points[join], home_speed)
    exit_path = JointPath(np.vstack((path.points[join:][::-1], tail.points[1:])),
                          max(path.period_s,tail.period_s)).limit_speed(home_speed)
    guard = SafetyHarness(replace(limits, joint_margin=0.), kin)
    check = check_stage("survey_entry_exit", exit_path, guard)
    if check["status"] != "passed":
        raise ValueError(f"survey exit rejected before entry: {check}")
    return exit_path


def check_parked_frame_age(frame_t_s):
    if not 0 <= time.monotonic() - frame_t_s <= 60:
        raise ValueError("parked survey entry image expired")


def check_entry_and_exit(path, home_speed, kin, limits, frame_t_s, entry_body, fingers, margin, minimum_gap):
    check_parked_frame_age(frame_t_s)
    exit_path = checked_survey_exit(path, home_speed, kin, limits)
    center = (entry_body.max(axis=0)+entry_body.min(axis=0))/2
    top = entry_body[:,2].max()+margin
    import cv2
    for leg in (path, exit_path):
        for q in leg.points:
            pose=kin.fk(q)
            vertices=fingers@pose[:3,:3].T+pose[:3,3]
            for box in vertices.reshape(-1,8,3):
                below = box[box[:,2] <= top]
                if not len(below):
                    continue
                # Clip the oriented finger box at the obstacle ceiling.
                # All vertex-pair intersections include the real edge
                # intersections, so their convex hull covers the slice.
                above = box[box[:,2] > top]
                xy = below[:,:2]
                if len(above):
                    delta = above[None,:,:] - below[:,None,:]
                    ratio = (top-below[:,2,None])/delta[:,:,2]
                    cut = below[:,None,:2]+ratio[:,:,None]*delta[:,:,:2]
                    xy = np.vstack((xy,cut.reshape(-1,2)))
                hull=cv2.convexHull(np.ascontiguousarray(xy,dtype=np.float32))
                distance=-cv2.pointPolygonTest(hull,tuple(center[:2]),True)
                if distance < .115+margin:
                    # A box above the round top edge can also be separated
                    # along a diagonal. Project both complete solids onto
                    # unit axes; every positive gap is a distance lower bound.
                    delta = box[:,:2] - center[:2]
                    az = np.arctan2(delta[:,1],delta[:,0])
                    elevation = np.linspace(0,np.pi/2,33)
                    az,el = np.meshgrid(az,elevation)
                    axes = np.stack((np.cos(el)*np.cos(az),np.cos(el)*np.sin(az),np.sin(el)),axis=-1).reshape(-1,3)
                    obstacle_max = axes[:,:2]@center[:2] + .115*np.linalg.norm(axes[:,:2],axis=1) + axes[:,2]*entry_body[:,2].max()
                    if np.max((box@axes.T).min(axis=0)-obstacle_max)<margin:
                        raise ValueError("parked observation does not clear survey entry or exit")
            if vertices[:,2].min()<.153+minimum_gap:
                raise ValueError("survey entry below commissioned support clearance")
    return exit_path


class ShapeSurvey:
    def __init__(self, arm, config, camera, wrc, directory):
        self.directory = directory.resolve()
        self.arm, self.config, self.camera, self.wrc = [
            Path(p).resolve() for p in (arm, config, camera, wrc)]
        self.views = iter(survey_views(read_config(self.config)))
        self.started = False

    def inspect_entry(self, replay=None, *, require_passive=False):
        """Bound the known bottle from the parked camera before enabling motion."""
        import cv2
        from .depth_clearance import DepthClearance, fit_table, points_in_base, _corners
        observer = WristObserver(self.config, camera_profile=self.camera, arm_profile=self.arm, replay=replay)
        sample = observer.capture_replay() if replay else observer.capture_live()
        if sample.joints_rad is None or np.max(np.abs(sample.joints_rad))>.02:
            raise ValueError("survey entry requires a registered parked frame")
        if require_passive and sample.feedback.get("source") != "passive_can":
            raise ValueError("startup home capture requires passive feedback from the active controller")
        from ...perception.destination_search import detect_with_target_search
        detections, _ = detect_with_target_search(observer.detector, sample.frame.bgr,
                                                  read_config(self.config), "water bottle")
        bottle, = [d for d in detections if d.label=="water bottle"]
        self.entry_clearance = DepthClearance(observer,sample,tuple(d.mask for d in detections),
                                               self.wrc,read_config(self.config)["scene_clearance"])
        hsv = cv2.cvtColor(sample.frame.bgr,cv2.COLOR_BGR2HSV)
        blue = bottle.mask & (hsv[:,:,0]>=95) & (hsv[:,:,0]<=130) & (hsv[:,:,1]>=100)
        points = points_in_base(self.entry_clearance.sample,blue,observer.limits)
        if len(points)<120:
            raise ValueError("cannot locate opaque blue cap before entering work area")
        high=points[points[:,2]>=np.percentile(points[:,2],95)-.008]
        if len(high) < 30:
            raise ValueError("insufficient upper cap points in parked image")
        center=np.median(high,axis=0)
        clearance = self.entry_clearance
        table = fit_table(clearance.background, center[:2], clearance.nominal_z, clearance.margin)
        table_source = 'current_wrist_depth_plane'
        if table is None and read_config(self.config).get('placement', {}).get('top_destination'):
            from .top_destination import independently_measured_table
            table = independently_measured_table(self.config, self.wrc, center[:2])
            table_source = 'independent_operator_measured_table_height'
        if table is None:
            raise ValueError("cannot fit the current table under the bottle before entering work area")
        table_z = float(table.height(center[:2]))
        height = float(center[2] - table_z)
        if not (.135 <= height - table.reserve_m and height + table.reserve_m <= .205):
            raise ValueError(f"parked cap height {height * 1000:.1f} ± {table.reserve_m * 1000:.1f} mm "
                             "above the fitted table is outside the supported 135–205 mm range")
        # The opaque cap is the uppermost surface of this upright bottle.
        # Bound the measured cap height using the parked view vertical
        # uncertainty (40 mm). Reject a noisy or multi-height top cluster.
        top_z = np.percentile(high[:,2],99)
        if top_z - center[2] > .012:
            raise ValueError("uncertain upper cap height in parked image")
        footprint = _corners(np.r_[center[:2] - .115, 0.], np.r_[center[:2] + .115, 0.])[:, :2]
        lower_z = min(0., float(table.height(footprint).min()) - table.reserve_m)
        self.entry_body = _corners(np.r_[center[:2] - .115, lower_z], np.r_[center[:2] + .115, top_z + .040])
        self.entry_observation = {"cap_base_z_m": float(center[2]), "table_base_z_m": table_z,
                                  "cap_height_above_table_m": height, "table_reserve_m": table.reserve_m,
                                  "table_height_source": table_source}
        self.entry_time=sample.frame.frame_t_s

    def check_entry(self, path, home_speed):
        from wrc_demo.config import Cfg
        from wrc_demo.safety.harness import SafetyLimits
        limits = SafetyLimits.from_config(Cfg(read_config(self.wrc)["safety"]))
        clearance = self.entry_clearance
        self.entry_exit = check_entry_and_exit(path, home_speed, clearance.pose, limits, self.entry_time,
                                               self.entry_body, clearance.fingers, clearance.margin,
                                               clearance.minimum_gap)

    def plan_entry_from_hold(self, held, ready, arm, hw_path, urdf, safety_config, home_speed, *, capture_from_hold=False):
        """Only exchange data here; the active CAN owner must keep servicing feedback."""
        from ...ready_motion import JointPath
        request = {"held": held.tolist(), "ready": ready, "arm": arm, "hardware_path": str(hw_path),
                   "urdf": str(urdf), "safety": safety_config, "home_speed": home_speed}
        if capture_from_hold:
            request["capture"] = [str(p) for p in (self.arm, self.config, self.camera, self.wrc, self.directory)]
        else:
            check_parked_frame_age(self.entry_time)
            clearance = self.entry_clearance
            request.update(frame_t_s=self.entry_time, body=self.entry_body.tolist(), fingers=clearance.fingers.tolist(),
                           margin=clearance.margin, minimum_gap=clearance.minimum_gap)
        env = {**os.environ, **THREAD_LIMITS, "YOLO_OFFLINE": "true"}
        with tempfile.TemporaryDirectory(prefix="rebot-survey-entry-") as directory:
            output = Path(directory) / "paths.npz"
            proc = subprocess.run(
                [sys.executable, "-m", __package__ + ".survey_entry_worker", str(output)],
                input=json.dumps(request), capture_output=True, text=True, env=env, timeout=60,
            )
            if proc.returncode:
                raise RuntimeError(f"survey entry worker failed: {proc.stderr.strip()[-2000:]}")
            with np.load(output, allow_pickle=False) as paths:
                entry = JointPath(paths["entry"], float(paths["entry_period"]))
                exit_path = JointPath(paths["exit"], float(paths["exit_period"]))
                frame_t_s = float(paths["frame_t_s"]) if capture_from_hold else self.entry_time
                if capture_from_hold and "entry_observation" in paths.files:
                    self.entry_observation = json.loads(paths["entry_observation"].item())
        check_parked_frame_age(frame_t_s)
        if (not np.array_equal(entry.points[0], held) or not np.array_equal(exit_path.points[0], entry.points[-1])
                or not np.allclose(exit_path.points[-1], np.zeros(6), rtol=0., atol=1e-12)):
            raise ValueError("survey entry worker returned discontinuous paths")
        self.entry_exit = exit_path
        return entry

    def __call__(self, held):
        if not self.started:
            self.directory.mkdir(parents=True, exist_ok=False)
            (self.directory/"entry-exit.json").write_text(json.dumps({
                "points":self.entry_exit.points.tolist(),"period_s":self.entry_exit.period_s}))
            self.started = True
        view = next(self.views)
        env = {**os.environ, **THREAD_LIMITS, "YOLO_OFFLINE": "true"}
        command = [sys.executable, "-m", __name__, view, str(self.directory),
                   str(self.arm), str(self.config), str(self.camera), str(self.wrc), json.dumps(held.tolist())]
        requested = time.monotonic()
        with (self.directory / f"{view}.log").open("w") as log:
            subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, env=env, timeout=90, check=True)
        if view != "a":
            encoded = json.loads((self.directory / f"{view}-path.json").read_text())
            legs = reconstruct_plan(encoded, held, self.arm, self.wrc, observation=True)
            stamp = json.loads((self.directory / f"{view}-capture.json").read_text())["frame_t_s"]
            if not requested <= stamp <= time.monotonic() or time.monotonic()-stamp>5:
                raise ValueError("survey observation expired before move")
            return {"status": OBSERVATION, "view": view, "frame_t_s":stamp}, legs, None
        return prepare_live_lift(self.arm, self.directory / "measured.yaml", self.camera, self.wrc,
                                 held, place=True, target="water bottle", record_dir=self.directory / "grasp")


def prepare_step(view, directory, arm, config, camera, wrc, held, replay=None):
    from reBotArm_control_py.kinematics import load_robot_model  # select project SDK before WRC
    import pinocchio as pin
    import torch
    from .cylinder_top_grasp import lid_grasp_candidates
    from .depth_clearance import DepthClearance, _corners, points_in_base
    from .pick_place_preflight import plan_sdk_legs
    from .support_surface import fit_support_top
    from .surface_place import _body_clearance

    torch.set_num_threads(1)
    ob = WristObserver(config, arm_profile=arm, camera_profile=camera, replay=replay)
    detector = ob.detector  # Initialize the network before the fresh-frame clock starts.
    sample = ob.capture_replay() if replay else ob.capture_live()
    if sample.base_from_optical is None or np.max(np.abs(sample.joints_rad - held)) > .015:
        raise ValueError("survey frame requires stationary feedback at the held pose")
    if not replay and sample.feedback.get("source") != "passive_can":
        raise ValueError("survey capture requires the active controller to own CAN")
    # Preserve the evidence even when recognition or the scheduled-pose check
    # rejects. A rejected live frame must remain available for offline diagnosis.
    frame = directory / f"{view}.npz"
    if replay:
        import shutil
        shutil.copyfile(replay, frame)
    else:
        ob.save_live_capture(frame, sample)
        (directory/f"{view}-capture.json").write_text(json.dumps({
            "source":"live_d405", "frame_t_s":sample.frame.frame_t_s}))
    values = read_config(config)
    views = survey_views(values)
    from ...perception.destination_search import detect_with_target_search
    ds, _ = detect_with_target_search(detector, sample.frame.bgr, values, "water bottle")
    bottle, = [d for d in ds if d.label == "water bottle"]
    external_top = bool(values["placement"].get("top_destination"))
    box = None
    if not external_top:
        box, = [d for d in ds if d.label == values["placement"]["destination_label"]]
    clearance = DepthClearance(ob, sample, tuple(d.mask for d in ds), wrc, values["scene_clearance"])
    tcp = clearance.pose.fk(sample.joints_rad)
    xyz, rpy = views[view]
    if (np.linalg.norm(tcp[:3, 3] - xyz) > .02 or
            np.linalg.norm(pin.log3(tcp[:3,:3].T @ pin.rpy.rpyToMatrix(np.asarray(rpy)))) > .06):
        raise ValueError("four-view pose differs from its scheduled camera pose")
    if view == "a":
        from .survey_hull import measure
        measure(directory, config, camera, arm, wrc, live=not replay)
        return
    top = None
    if box is not None:
        pts = points_in_base(clearance.sample, bottle.mask, ob.limits)
        candidates, _, lid = lid_grasp_candidates(ob, sample, bottle, pts, values["cylinder_top_grasp"])
        top = fit_support_top(points_in_base(clearance.sample, box.mask, ob.limits), values["placement"])
    bounds_file = directory / "obstacles.json"
    if view == "d" and not external_top:
        if not candidates or top is None:
            raise ValueError("cannot bound observation obstacles from the first view")
        bounds_file.write_text(json.dumps({"center":lid["center_base_xyz_m"], "support_z":top.rim_z}))
    # A surveyed stationary small bottle. Cross-check lateral position from
    # the opaque upper portion even when a side view cannot fit a lid plane.
    import cv2
    hsv = cv2.cvtColor(sample.frame.bgr,cv2.COLOR_BGR2HSV)
    blue = bottle.mask & (hsv[:,:,0]>=95) & (hsv[:,:,0]<=130) & (hsv[:,:,1]>=100)
    opaque = points_in_base(clearance.sample,blue,ob.limits)
    if len(opaque) < 120:
        raise ValueError("insufficient opaque bottle cap depth")
    high = opaque[opaque[:,2] >= np.percentile(opaque[:,2],80)-.008]
    if len(high)<30:
        raise ValueError("insufficient opaque cap pixels for observation")
    observed = np.median(high,axis=0)
    if view == "d" and external_top:
        from .top_destination import independently_measured_table
        table = independently_measured_table(config, wrc, observed[:2])
        height = observed[2] - table.height(observed[:2])
        if not (.135 <= height-table.reserve_m and height+table.reserve_m <= .205):
            raise ValueError("first survey cap height outside supported bottle range")
        if np.percentile(high[:,2],99)-observed[2] > .012:
            raise ValueError("uncertain upper cap height in first survey view")
        bounds_file.write_text(json.dumps({"center":observed.tolist(),
            "support_z":float(table.height(observed[:2])+table.reserve_m),
            "source":"current_opaque_cap_and_independent_table_height"}))
    bounds = json.loads(bounds_file.read_text())
    center = np.array(bounds["center"])
    # Before registration, oblique-view hand-eye error moves the apparent
    # cap. Cover both estimates, then require registered consistency at A.
    separation = np.linalg.norm(observed[:2]-center[:2])
    if not np.isfinite(separation) or separation>.060:
        raise ValueError("cap outside observation position uncertainty")
    radius = .115 + separation/2
    center = np.r_[(center[:2]+observed[:2])/2, max(center[2],observed[2])]
    body = _corners(np.r_[center[:2]-radius, .0], np.r_[center[:2]+radius, max(.24, center[2]+.060)])
    following = list(views)[list(views).index(view)+1]
    xyz, rpy = views[following]
    goal = np.eye(4)
    goal[:3, 3], goal[:3, :3] = xyz, pin.rpy.rpyToMatrix(np.asarray(rpy))
    stages, legs = plan_sdk_legs(arm, wrc, held, [("backup_observation",goal,6.)])
    if len(legs) != 2 or any(stage["status"] != "passed" for stage in stages):
        raise ValueError(f"survey path rejected: {stages}")
    # If the destination has no clear straight path home, retreat along
    # the same observation path in reverse, then follow the previous exit.
    from ...ready_motion import JointPath
    from .lift_sequence import LiftLeg
    from .pick_place_preflight import check_stage
    from wrc_demo.config import Cfg
    from wrc_demo.safety.harness import SafetyHarness, SafetyLimits
    def joined_exit():
        outward = legs["backup_observation"].path
        previous = list(VIEWS)[list(VIEWS).index(view)-1]
        if view == "d":
            saved = json.loads((directory/"entry-exit.json").read_text())
            exit_path = JointPath(saved["points"],saved["period_s"])
        else:
            saved = json.loads((directory/f"{previous}-path.json").read_text())["return_to_mechanical_zero"]
            exit_path = JointPath(saved["points"], saved["period_s"])
        if np.max(np.abs(exit_path.points[0]-held))>.015:
            raise ValueError("discontinuous observation escape path")
        points = np.vstack((outward.points[::-1],exit_path.points))
        path = JointPath(points,max(outward.period_s,exit_path.period_s)).limit_speed(.25)
        limits = SafetyLimits.from_config(Cfg(read_config(wrc)["safety"]))
        guard = SafetyHarness(replace(limits,joint_margin=0.),clearance.pose)
        if check_stage("survey_exit",path,guard)["status"]!="passed":
            raise ValueError("unsafe survey exit")
        return LiftLeg(path,guard)
    envelopes = {name:clearance.fingers for name in legs}
    gap = _body_clearance(clearance, legs, body, envelopes, cylinder_radius_m=radius)
    if gap["status"] != "passed" and gap["limiting_stage"] == "return_to_mechanical_zero":
        legs["return_to_mechanical_zero"] = joined_exit()
        gap = _body_clearance(clearance, legs, body, envelopes, cylinder_radius_m=radius)
    if gap["status"] != "passed":
        raise ValueError(f"survey path approaches bottle: {gap}")
    for leg in legs.values():
        for q in leg.path.points:
            pose = clearance.pose.fk(q)
            fingers = clearance.fingers @ pose[:3,:3].T + pose[:3,3]
            if fingers[:,2].min() < max(.103, max(bounds["support_z"], top.rim_z if top else 0.)+.033+clearance.minimum_gap):
                raise ValueError("survey path too close to support or table")
    encoded = {name: {"points": leg.path.points.tolist(), "period_s":leg.path.period_s}
               for name,leg in legs.items()}
    (directory/f"{view}-path.json").write_text(json.dumps(encoded))


if __name__ == "__main__":
    view, directory, arm, config, camera, wrc, held = sys.argv[1:]
    prepare_step(view, *map(Path, (directory,arm,config,camera,wrc)), np.asarray(json.loads(held)))
