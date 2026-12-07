"""Plan and check the survey entry from a held pose, using a registered parked scene."""
import json
import os
from pathlib import Path
import sys

import numpy as np

from ...ready_session import plan_ready_path
from .shape_survey import ShapeSurvey, check_entry_and_exit, check_parked_frame_age


def main():
    os.nice(5)
    data = json.load(sys.stdin)
    if "capture" in data:
        survey = ShapeSurvey(*map(Path, data["capture"]))
        survey.inspect_entry(require_passive=True)
        clearance = survey.entry_clearance
        data.update(frame_t_s=survey.entry_time, body=survey.entry_body, fingers=clearance.fingers,
                    margin=clearance.margin, minimum_gap=clearance.minimum_gap,
                    entry_observation=survey.entry_observation)
    check_parked_frame_age(data["frame_t_s"])
    safety = data["safety"]
    _, path, kin, _ = plan_ready_path(np.asarray(data["held"]), data["ready"],
                                     float(safety.get("joint_margin", .02)), data["arm"],
                                     Path(data["hardware_path"]), Path(data["urdf"]))
    # Load the pinned project SDK above before importing WRC.
    from wrc_demo.config import Cfg
    from wrc_demo.safety.harness import SafetyHarness, SafetyLimits
    limits = SafetyLimits.from_config(Cfg(safety))
    guard = SafetyHarness(limits, kin)
    guard.begin_motion()
    try:
        rejected = path.first_rejected(guard.approve)
        if rejected is not None:
            raise ValueError(f"ready waypoint {rejected} rejected from hold: {guard.violations[-1]}")
    finally:
        guard.end_motion()
    exit_path = check_entry_and_exit(path, data["home_speed"], kin, limits, data["frame_t_s"],
                                     np.asarray(data["body"]), np.asarray(data["fingers"]),
                                     data["margin"], data["minimum_gap"])
    np.savez(sys.argv[1], entry=path.points, entry_period=path.period_s,
             exit=exit_path.points, exit_period=exit_path.period_s, frame_t_s=data["frame_t_s"],
             entry_observation=json.dumps(data.get("entry_observation")))


if __name__ == "__main__":
    main()
