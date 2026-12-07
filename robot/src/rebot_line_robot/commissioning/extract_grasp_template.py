"""Extract an object-relative cylinder grasp from an inspected demonstration. Offline only."""

import argparse
import json
from pathlib import Path

import yaml

from ..skills.wrist_pick_and_place.object_relative_grasp import load_template, relative_from_demonstration


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference", type=Path, required=True, help="inspected RGB-D/encoder grasp-reference JSON")
    parser.add_argument("--output", type=Path, required=True, help="new YAML file")
    parser.add_argument("--name", default="upright_can_upper_side")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("output must be a new file")
    reference = json.loads(args.reference.read_text())
    matrix = relative_from_demonstration(reference["lid_center_base_m"], reference["fitted_lid_normal_base"],
                                          reference["tcp_base_matrix_nominal_urdf"])
    template = {"schema_version": 1, "name": args.name, "object_frame": "lid_center_radial_x_normal_z",
                "object_from_tcp": matrix.tolist(), "source": {
                    "recording": reference.get("recording_id", args.reference.resolve().parent.name), "keyframe": reference["keyframe"],
                    "seconds_from_start": reference["seconds_from_record_start"],
                    "alignment": "software timestamp interpolation; nominal URDF"},
                "reference_joint_q_rad": reference["q_rad"][:6]}
    if 'demonstration_source' in reference:
        template['source']['demonstration_source'] = reference['demonstration_source']
    if 'leader_source' in reference:
        template['source']['leader_source'] = reference['leader_source']
        template['source']['leader_sample_seq'] = reference['leader_sample_seq']
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(yaml.safe_dump(template, sort_keys=False))
    try:
        load_template({"template_file": str(args.output.resolve()), "maximum_plane_angle_deg": 15}, args.output)
    except ValueError:
        args.output.unlink()
        raise
    print(json.dumps({"source": "offline_demonstration", "output": str(args.output.resolve()),
                      "object_from_tcp": matrix.tolist()}))


if __name__ == "__main__":
    main()
