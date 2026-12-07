"""Bind a wrist task's models and grasp parameters, without opening devices."""

from copy import deepcopy
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import yaml

from .gripper_geometry import geometry_urdf
from .model_assembly import FINGER_LINKS, gripper_profile
from .skills.wrist_pick_and_place.grasp_contact import contact_x, pose_settings


def _read(path):
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"expected a configuration mapping: {path}")
    return data


def _file(directory, value):
    if not isinstance(value, str) or not value.strip():
        raise ValueError("task profile paths must be non-empty strings")
    path = (directory / value).resolve()
    if not path.is_file():
        raise ValueError(f"task profile file not found: {path}")
    return path


def _sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _mapping_sha(data):
    return hashlib.sha256(json.dumps(data, sort_keys=True, allow_nan=False).encode()).hexdigest()


def _finger_shapes(path):
    """Compare actual shape transforms and mesh files, independently of URDF location."""
    root = ET.parse(path).getroot()
    result = {}
    for name in sorted(FINGER_LINKS):
        link = root.find(f"link[@name='{name}']")
        if link is None:
            raise ValueError(f"missing finger geometry: {name}")
        result[name] = []
        for tag in ("visual", "collision"):
            for node in link.findall(tag):
                node = deepcopy(node)
                for mesh in node.iter("mesh"):
                    mesh.set("filename", str(_file(path.parent, mesh.get("filename"))))
                # Whitespace does not change the selected shape.
                result[name].append((tag, [(n.tag, sorted(n.attrib.items())) for n in node.iter()]))
    return result


@dataclass(frozen=True)
class WristTaskProfile:
    path: Path
    name: str
    target: str
    files: dict
    calibration: dict

    @classmethod
    def load(cls, path):
        path = Path(path).resolve()
        data = _read(path)
        required = {"schema_version", "name", "target", "arm", "camera", "workspace", "skill", "gripper", "calibration"}
        if set(data) != required or type(data["schema_version"]) is not int or data["schema_version"] != 1:
            raise ValueError("wrist task profile requires schema_version 1 and its named configuration files")
        if not all(isinstance(data[k], str) and data[k].strip() for k in ("name", "target")):
            raise ValueError("task name and target must be non-empty strings")
        files = {key: _file(path.parent, data[key]) for key in ("arm", "camera", "workspace", "skill", "gripper")}
        arm, camera, skill, workspace = [_read(files[k]) for k in ("arm", "camera", "skill", "workspace")]
        if skill.get("placement", {}).get("mode", "inside_box") != "inside_box":
            raise ValueError("this task profile entry currently supports inside_box only")
        if any(k in skill for k in ("scene_shape", "cylinder_top_grasp")) or skill.get("placement", {}).get("top_destination"):
            raise ValueError("use the existing specialized entry for shape surveys or top destinations")
        labels = skill["yolo"]["classes"]
        if data["target"] not in labels or data["target"] == "box":
            raise ValueError("task target must be an exact configured detector label other than box")
        jaw = gripper_profile(files["gripper"])
        shape = geometry_urdf(arm, files["arm"])
        if not jaw["available"] or _finger_shapes(shape) != _finger_shapes(Path(jaw["assembly_urdf"])):
            raise ValueError("arm finger geometry differs from the selected gripper profile")
        preview = skill["grasp_preview"]
        pose_settings(preview)
        if not 0 < preview["max_jaw_width_m"] <= jaw["max_opening_mm"] / 1000:
            raise ValueError("task jaw opening exceeds the selected gripper profile")
        contact_x(skill)
        offset = preview.get("target_offsets_camera_m", {}).get(data["target"], [0., 0., 0.])
        if (not isinstance(offset, list) or len(offset) != 3 or any(
                isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in offset)):
            raise ValueError("target camera offset requires three finite meter values")
        candidates = skill["scene_clearance"]["insertion_candidates_m"]
        if (not isinstance(candidates, list) or not candidates or any(
                isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v < 0 for v in candidates)):
            raise ValueError("insertion candidates must be a non-empty list of finite nonnegative meters")
        if "insertion_depth_m" in preview and preview["insertion_depth_m"] != candidates[0]:
            raise ValueError("preview insertion disagrees with the task insertion candidate order")
        tilt = skill["pick_place_preflight"]["approach_tilt_ratio"]
        if isinstance(tilt, bool) or not isinstance(tilt, (int, float)) or not math.isfinite(tilt) or not 0 <= tilt <= 1:
            raise ValueError("approach tilt ratio must be in [0, 1]")
        _file(files["camera"].parent, camera["wrist_urdf"])
        _file(files["arm"].parent, arm["urdf"])
        _file(files["arm"].parent, arm["hardware_config"])
        for key in ("model", "text_encoder"):
            _file(files["skill"].parent, skill["yolo"][key])
        if not isinstance(workspace.get("safety"), dict):
            raise ValueError("workspace profile must contain safety settings")
        calibration = data["calibration"]
        if (not isinstance(calibration, dict) or not calibration or any(
                not isinstance(v, dict) or not isinstance(v.get("status"), str) or not v["status"].strip()
                or not isinstance(v.get("source"), str) or not v["source"].strip() for v in calibration.values())):
            raise ValueError("each calibration item requires an explicit status and source")
        return cls(path, data["name"], data["target"], files, calibration)

    def describe(self):
        arm, camera, skill, workspace = [_read(self.files[k]) for k in ("arm", "camera", "skill", "workspace")]
        preview = skill["grasp_preview"]
        strategy, depth_reference = pose_settings(preview)
        models = {
            "control_urdf": _file(self.files["arm"].parent, arm["urdf"]),
            "finger_geometry_urdf": geometry_urdf(arm, self.files["arm"]),
            "camera_urdf": _file(self.files["camera"].parent, camera["wrist_urdf"]),
            "gripper_assembly_urdf": Path(gripper_profile(self.files["gripper"])["assembly_urdf"]),
        }
        return {
            "name": self.name, "target": self.target, "profile": str(self.path),
            "profile_sha256": _sha(self.path),
            "files": {k: {"path": str(p), "sha256": _sha(p)} for k, p in self.files.items()},
            "models": {k: {"path": str(p), "sha256": _sha(p)} for k, p in models.items()},
            "base_frame": arm["base_frame"], "control_tcp_frame": arm["wrist_frame"],
            "camera_optical_frame": camera["optical_frame"],
            "calibration": deepcopy(self.calibration),
            "grasp": {
                "pose_strategy": strategy,
                "depth_reference": depth_reference,
                "contact_point_tool_x_m": contact_x(skill),
                "contact_definition": "point along control TCP +X; command = surface + forward * (insertion - contact)",
                "target_offset_camera_m": preview.get("target_offsets_camera_m", {}).get(self.target, [0., 0., 0.]),
                "pregrasp_offset_m": preview["pregrasp_offset_m"],
                "insertion_candidates_m": skill["scene_clearance"]["insertion_candidates_m"],
                "insertion_source": "scene_clearance.insertion_candidates_m",
                "approach_tilt_ratio": None if strategy == "mask_vertical" else skill["pick_place_preflight"]["approach_tilt_ratio"],
            },
            "operating_joint_limits_deg": arm.get("operating_joint_limits_deg", {}),
            "nominal_table_z_m": workspace["safety"]["table_z"],
        }

    def snapshot(self, directory):
        """Freeze the configuration mappings used by replay and the formal session."""
        # Revalidate before writing so edits after load cannot silently change the binding.
        current = type(self).load(self.path)
        receipt = current.describe()
        directory = Path(directory).resolve()
        directory.mkdir(parents=True, exist_ok=False)
        configs = {key: _read(path) for key, path in current.files.items()}
        for key in ("urdf", "hardware_config", "gripper_geometry_urdf"):
            if key in configs["arm"]:
                configs["arm"][key] = str(_file(current.files["arm"].parent, configs["arm"][key]))
        configs["camera"]["wrist_urdf"] = str(_file(current.files["camera"].parent, configs["camera"]["wrist_urdf"]))
        configs["gripper"]["assembly_urdf"] = str(_file(current.files["gripper"].parent, configs["gripper"]["assembly_urdf"]))
        for key in ("model", "text_encoder"):
            configs["skill"]["yolo"][key] = str(_file(current.files["skill"].parent, configs["skill"]["yolo"][key]))
        receipt["resolved_config_sha256"] = {key: _mapping_sha(value) for key, value in configs.items()}
        configs["skill"]["task_profile"] = receipt
        paths = {key: directory / f"{key}.yaml" for key in configs}
        for key, path in paths.items():
            path.write_text(yaml.safe_dump(configs[key], allow_unicode=True, sort_keys=False), encoding="utf-8")
        receipt["snapshot_files"] = {key: {"path": str(path), "sha256": _sha(path)} for key, path in paths.items()}
        (directory / "effective-config.json").write_text(json.dumps(receipt, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        return paths


def task_runtime_evidence(observer, config, workspace, target):
    """Record effective inputs at the planner boundary; legacy profiles stay compatible."""
    skill = _read(config)
    receipt = skill.get("task_profile")
    if receipt is None:
        return None
    if receipt["target"] != target:
        raise ValueError("runtime target differs from the bound task profile")
    arm, camera = _read(observer.arm_profile), _read(observer.camera_profile)
    plain_skill = deepcopy(skill)
    plain_skill.pop("task_profile")
    for key, value in {"arm": arm, "camera": camera, "workspace": _read(workspace), "skill": plain_skill}.items():
        if _mapping_sha(value) != receipt["resolved_config_sha256"][key]:
            raise ValueError(f"runtime {key} config differs from the bound task profile")
    actual_models = {
        "control_urdf": _file(observer.arm_profile.parent, arm["urdf"]),
        "finger_geometry_urdf": geometry_urdf(arm, observer.arm_profile),
        "camera_urdf": _file(observer.camera_profile.parent, camera["wrist_urdf"]),
    }
    for key, path in actual_models.items():
        expected = receipt["models"][key]
        if str(path) != expected["path"] or _sha(path) != expected["sha256"]:
            raise ValueError(f"runtime {key} differs from the bound task profile")
    effective = deepcopy(receipt)
    effective["runtime_files"] = {k: {"path": str(Path(p).resolve()), "sha256": _sha(p)} for k, p in {
        "arm": observer.arm_profile, "camera": observer.camera_profile, "skill": config, "workspace": workspace}.items()}
    preview = observer.grasp_preview_config
    strategy, depth_reference = pose_settings(preview)
    effective["grasp"].update(
        pose_strategy=strategy,
        depth_reference=depth_reference,
        contact_point_tool_x_m=contact_x(skill),
        target_offset_camera_m=preview.get("target_offsets_camera_m", {}).get(target, [0., 0., 0.]),
        pregrasp_offset_m=preview["pregrasp_offset_m"],
        insertion_candidates_m=skill["scene_clearance"]["insertion_candidates_m"],
        approach_tilt_ratio=None if strategy == "mask_vertical" else skill["pick_place_preflight"]["approach_tilt_ratio"],
    )
    effective["nominal_table_z_m"] = _read(workspace)["safety"]["table_z"]
    return effective
