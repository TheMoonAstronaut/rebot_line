"""Preview a backup wrist observation from a recorded RGB-D scene."""

import argparse
from contextlib import redirect_stdout
import json
from pathlib import Path
import sys

from ..perception.observe import WristObserver
from ..skills.wrist_pick_and_place.observation_pose import plan_observation_pose, projected_visibility as projected_visibility


def preview_observation_pose(observer: WristObserver, target: str, config: Path, wrc_config: Path) -> dict:
    if observer.replay is None:
        raise ValueError("observation pose preview requires recorded depth")
    report, _ = plan_observation_pose(observer, target, config, wrc_config)
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    for argument in ("--replay", "--config", "--camera-profile", "--arm-profile", "--wrc-config"):
        parser.add_argument(argument, type=Path, required=True)
    parser.add_argument("--target", default="yellow banana")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    observer = WristObserver(args.config, replay=args.replay, camera_profile=args.camera_profile, arm_profile=args.arm_profile)
    with redirect_stdout(sys.stderr):
        result = preview_observation_pose(observer, args.target, args.config, args.wrc_config)
    report = json.dumps(result, indent=2, allow_nan=False)
    if args.output is not None:
        args.output.write_text(report + "\n", encoding="utf-8")
    print(report)
    return 0 if result["status"] == "observation_pose_preview_passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
