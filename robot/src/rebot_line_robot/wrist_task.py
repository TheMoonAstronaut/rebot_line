"""Inspect or replay one bound wrist task. This CLI never opens hardware."""

import argparse
from contextlib import redirect_stdout
import hashlib
import json
from pathlib import Path
import sys

from .wrist_task_profile import WristTaskProfile


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", required=True, type=Path)
    parser.add_argument("--replay", type=Path, help="historical synchronized wrist RGB-D; never a live source")
    parser.add_argument("--held-q", help="optional JSON six-joint hold target from the historical preflight")
    parser.add_argument("--output", type=Path, help="new directory for frozen configuration and replay result")
    args = parser.parse_args(argv)
    try:
        task = WristTaskProfile.load(args.profile)
        if args.replay is None:
            if args.output is not None or args.held_q is not None:
                parser.error("--output and --held-q require --replay")
            print(json.dumps(task.describe(), ensure_ascii=False, indent=2))
            return 0
        if args.output is None or not args.replay.is_file():
            parser.error("--replay requires an existing frame and a new --output directory")
        if args.output.exists():
            parser.error("--output must be a new directory")
        paths = task.snapshot(args.output / "config")
    except (ValueError, KeyError, OSError) as exc:
        parser.error(str(exc))
    import numpy as np
    held_q = None
    if args.held_q is not None:
        try:
            held_q = np.asarray(json.loads(args.held_q), dtype=float)
            if held_q.shape != (6,) or not np.isfinite(held_q).all():
                raise ValueError("expected six finite joint angles")
        except (ValueError, TypeError) as exc:
            parser.error(f"--held-q: {exc}")
    from .perception.observe import WristObserver
    from .skills.wrist_pick_and_place.pick_place_preflight import prepare_pick_and_place
    with redirect_stdout(sys.stderr):
        observer = WristObserver(paths["skill"], replay=args.replay, camera_profile=paths["camera"], arm_profile=paths["arm"],
                                 pick_target=task.target)
        sample = observer.capture_replay()
        if held_q is None:
            held_q = sample.joints_rad
        report, legs = prepare_pick_and_place(observer, task.target, paths["skill"], paths["workspace"], sample=sample, held_q=held_q)
    payload = {"report": report, "held_q_rad": None if held_q is None else held_q.tolist(),
               "replay": {"path": str(args.replay.resolve()), "sha256": hashlib.sha256(args.replay.read_bytes()).hexdigest()},
               "legs": {name: {"period_s": leg.path.period_s, "points": leg.path.points.tolist()}
                                          for name, leg in legs.items()}}
    (args.output / "preflight.json").write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"source": "rgbd_replay", "status": report["status"],
                      "profile": task.name, "output": str(args.output.resolve())}, ensure_ascii=False))
    return 0 if report["status"] == "trajectory_preflight_passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
