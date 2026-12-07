"""Feedback contract for a loaded arm and the single-owner C3 bridge."""

from hashlib import sha256
import json
import os
from pathlib import Path
import time
from uuid import uuid4

import numpy as np

from .core import DockingError, axis_position, number, require


HOLD_FILE = "transport-hold.json"
PLACEMENT_STAGES = ("lower", "retreat", "return_to_mechanical_zero")


def profile_signature(profile):
    return sha256(json.dumps(profile, sort_keys=True, allow_nan=False).encode()).hexdigest()


def settings(profile):
    transport = profile.get("loaded_transport")
    require(profile.get("commissioned") is True and isinstance(transport, dict),
            "loaded_transport_not_commissioned")
    require(isinstance(transport.get("clearance_evidence"), str) and bool(transport["clearance_evidence"].strip()),
            "loaded_transport_clearance_not_verified")
    q = np.asarray(transport.get("hold_q_rad"), dtype=float)
    require(q.shape == (6,) and np.isfinite(q).all(), "invalid_transport_hold_pose")
    span = transport.get("verified_slide_interval_mm")
    require(isinstance(span, list) and len(span) == 2, "invalid_transport_interval")
    lo, hi = [number(v, "transport_interval") for v in span]
    require(lo < hi, "invalid_transport_interval")
    require(number(transport.get("minimum_holding_torque_nm"), "transport_holding_torque") > 0,
            "invalid_transport_holding_torque")
    return transport


def read_snapshot(directory, name):
    with (Path(directory) / name).open(encoding="utf-8") as stream:
        result = json.load(stream)
    if not isinstance(result, dict):
        raise ValueError("invalid transport snapshot")
    return result


def write_hold(directory, cycle_id, stamp, axis_zero, *, valid):
    path = Path(directory) / HOLD_FILE
    # One arm owner writes a single snapshot; the bridge always sees a complete file.
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(dict(cycle_id=cycle_id, t_s=stamp, axis_zero=axis_zero,
                                         valid=valid, state="transport_parked"), allow_nan=False), encoding="utf-8")
    temporary.replace(path)


def load_hold(directory, cycle_id, axis_zero, now, max_age):
    try:
        hold = read_snapshot(directory, HOLD_FILE)
    except (OSError, ValueError) as exc:
        raise DockingError("transport_hold_missing") from exc
    require(hold.get("cycle_id") == cycle_id and hold.get("axis_zero") == axis_zero,
            "transport_hold_context_changed")
    require(hold.get("valid") is True and hold.get("state") == "transport_parked", "transport_hold_lost")
    age = now - number(hold.get("t_s"), "transport_hold_timestamp")
    require(0 <= age <= max_age, "transport_hold_stale")
    return hold


class ArmTransport:
    """Arm-side coordinator, running under the arm's existing exclusive CAN owner."""

    def __init__(self, profile, directory, observe_box, prepare_release):
        self.profile = profile
        self.profile_signature = profile_signature(profile)
        self.settings = settings(profile)
        self.directory = Path(directory)
        self.observe_box = observe_box
        self.prepare_release = prepare_release
        self.cycle_id = uuid4().hex
        self.request_id = None
        self.arrived_at = None
        self.hold_started_at = None
        self.hold_unverified_at = None
        self.task = None
        self.last_hold_write = None
        self._owns_station = False
        now = time.monotonic()
        snapshot = read_snapshot(self.directory, "state.json")
        axis_position(profile, snapshot["axis"], now)
        self.bridge_session = snapshot.get("bridge_session")
        require(isinstance(self.bridge_session,str) and bool(self.bridge_session), "transport_bridge_identity_missing")
        self.pick_request_id = snapshot.get("request_id")
        require(snapshot.get("stage") == "pick" and snapshot.get("state") == "arrived"
                and isinstance(self.pick_request_id, str) and bool(self.pick_request_id),
                "pick_dock_not_confirmed")
        self.pick_pulses = snapshot["axis"]["pos"]
        self.axis_zero = snapshot["axis"]["zero"]
        self.check_axis(now)

    def begin(self):
        now = time.monotonic()
        self.check_axis(now)
        with (self.directory / HOLD_FILE).open("x", encoding="utf-8") as stream:
            json.dump(dict(cycle_id=self.cycle_id, t_s=now, axis_zero=self.axis_zero, valid=False,
                           state="transport_parked"), stream)
        self._owns_station = True
        # Require telemetry received after the manual-jog lock was installed.
        # The caller hasn't enabled the arm yet, so this wait cannot delay CAN.
        locked_at = time.monotonic()
        try:
            while True:
                now = time.monotonic()
                if self.check_axis(now) > locked_at:
                    break
                require(now-locked_at < self.profile["axis_max_age_s"], "no_fresh_axis_after_transport_lock")
                time.sleep(0.01)
        except (OSError, ValueError, KeyError, TypeError):
            self.finish()
            raise

    def check_initial_plan(self, legs, report, tolerance):
        require("carried_vertices_tcp_m" in report, "transport_pick_has_no_payload_envelope")
        require(np.max(np.abs(legs["transfer"].path.points[-1]-self.settings["hold_q_rad"])) <= tolerance,
                "transport_pose_differs_from_verified_pose")

    def check_axis(self, now):
        state = read_snapshot(self.directory, "state.json")
        require(state.get("bridge_session") == self.bridge_session
                and state.get("profile_signature") == self.profile_signature, "transport_bridge_context_changed")
        axis = state["axis"]
        axis_position(self.profile, axis, now)
        require(axis["zero"] == self.axis_zero, "transport_axis_origin_changed")
        require(state.get("state") != "aborted", "transport_axis_aborted")
        rejected = state.get("transport_rejection")
        if self.request_id is not None and isinstance(rejected, dict) and rejected.get("request_id") == self.request_id:
            raise DockingError(str(rejected.get("reason", "transport_move_rejected")))
        settled = (axis.get("state") == 3 and axis.get("hz") == 0 and axis.get("target") == 0)
        if state.get("stage") == "place" and self.request_id is not None:
            require(state.get("request_id") == self.request_id and state.get("transport_cycle") == self.cycle_id,
                    "place_dock_context_changed")
            if state.get("state") == "arrived":
                require(settled and axis["pos"] == state.get("target_pulses"), "place_dock_position_changed")
                if self.arrived_at is None:
                    self.arrived_at = axis["received_at_s"]
            else:
                require(self.arrived_at is None and state.get("state") == "moving", "place_dock_unconfirmed")
        else:
            require(self.arrived_at is None and state.get("stage") == "pick" and state.get("state") == "arrived"
                    and state.get("request_id") == self.pick_request_id and settled
                    and axis["pos"] == self.pick_pulses == state.get("target_pulses"), "pick_dock_position_changed")
        return axis["received_at_s"]

    def tick(self, lift, now, planner, report):
        stamp = lift.transport_hold_stamp(now, self.settings)
        if stamp is None:
            if self.hold_unverified_at is None:
                self.hold_unverified_at = now
            # Before a move is queued, wait for fresh settled feedback with the slide stopped.
            require(self.request_id is None and now - self.hold_unverified_at < self.profile["axis_max_age_s"],
                    "verified_transport_hold_lost")
            return None
        self.hold_unverified_at = None
        if self.hold_started_at is None:
            self.hold_started_at = now
        require(now - self.hold_started_at <= self.profile["move_timeout_s"], "transport_handoff_timeout")
        if self.last_hold_write is None or now - self.last_hold_write >= 0.04:
            write_hold(self.directory, self.cycle_id, stamp, self.axis_zero, valid=True)
            self.last_hold_write = now
        if self.request_id is None:
            if self.task is None:
                self.task = planner.submit(self.observe_box)
            elif self.task.done():
                self._request_move(self.task.result())
                self.task = None
        elif self.arrived_at is not None:
            if self.task is None:
                self.task = planner.submit(self.prepare_release, lift.drive.held_position.copy(),
                                           report["carried_vertices_tcp_m"])
            elif self.task.done():
                release, legs, _ = self.task.result()
                self.task = None
                frame_t = number(release.get("frame_t_s"), "transport_release_timestamp")
                require(release.get("source") == "live_d405" and self.arrived_at <= frame_t <= now and now-frame_t <= 5.0,
                        "no_fresh_verified_transport_release")
                status = release.get("status")
                stage = (release.get("stages") or [{}])[-1]
                detail = stage.get("status", status) if status == "trajectory_preflight_rejected" else status
                require(status == "transport_release_preflight_passed", f"transport_release_rejected:{detail}")
                require(lift.sequence.resume_after_transport(legs), "transport_release_start_pose_changed")
                return release
        return None

    def _request_move(self, observation):
        require(observation.get("source") == "live_top"
                and number(observation.get("captured_at_s"), "transport_box_timestamp") >= self.hold_started_at,
                "transport_box_frame_not_current")
        request_id = uuid4().hex
        request = dict(cmd="TRANSPORT", request_id=request_id, cycle_id=self.cycle_id,
                       pick_request_id=self.pick_request_id, observation=observation)
        data = (json.dumps(request, allow_nan=False, separators=(",", ":")) + "\n").encode()
        require(len(data) <= 4096, "transport_request_too_large")
        fd = os.open(self.directory / "requests.jsonl", os.O_WRONLY | os.O_APPEND)
        try:
            require(os.write(fd, data) == len(data), "transport_request_short_write")
        finally:
            os.close(fd)
        self.request_id = request_id

    def invalidate(self, now):
        if self._owns_station:
            try:
                write_hold(self.directory, self.cycle_id, now, self.axis_zero, valid=False)
            except OSError:
                # A failed write must leave the arm's hold loop alive. The bridge
                # will stop when the previous valid heartbeat becomes stale.
                pass
            self.last_hold_write = now

    def finish(self):
        if self._owns_station:
            (self.directory / HOLD_FILE).unlink()
            self._owns_station = False
