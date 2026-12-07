"""Read a migrated LeRobot leader process and annotate requests, never command CAN."""

from collections import deque
import hashlib
import json
import math
from pathlib import Path
import subprocess
import threading
import time

NAMES = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw", "wrist_roll", "gripper")
FOLLOWER_NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper")


def follower_request(sample, limits):
    """Convert RS conventions explicitly; reject unsupported/clipped targets."""
    public = sample["public_unclipped_deg"]
    if set(public) != set(NAMES) or any(
        type(public[n]) not in (int, float) or not math.isfinite(public[n]) for n in NAMES
    ):
        raise ValueError("leader request requires seven finite named angles")
    q = [-math.radians(public[n]) for n in NAMES]
    reasons = ["upstream_action_was_clipped"] if sample.get("clipped_joints") else []
    for name, angle in zip(FOLLOWER_NAMES, q):
        lo, hi = limits[name]
        if not lo <= angle <= hi:
            reasons.append(f"{name}:outside_follower_limit")
    return {"joint_names": list(FOLLOWER_NAMES), "q_rad": q,
            "mapping_status": "preview_within_limits" if not reasons else "rejected",
            "reasons": reasons, "motion_authorized": False, "actual_follower_feedback": False}


class LeaderCapture:
    """Keep source, requests, sample age and process failure separate from feedback."""

    def __init__(self, command, output, limits, *, max_age_s=.15, input_events=None):
        if not 0 < max_age_s <= .3:
            raise ValueError("leader maximum sample age must be in (0, .3]")
        self.command, self.output, self.limits = command, Path(output), limits
        self.input_events = Path(input_events) if input_events is not None else None
        self.max_age_s = max_age_s
        self.metadata = None
        self.samples = deque(maxlen=1200)
        self.error = None
        self.closed = False
        self.count = 0
        self.process = None
        self.thread = None
        self.lock = threading.Lock()
        self.stderr = None
        self.stopping = False
        self.stop_event = threading.Event()

    def accept(self, message):
        """Validate the subprocess boundary, including freshness and session changes."""
        with self.lock:
            kind = message.get("type")
            if kind == "leader_metadata":
                if (self.metadata is not None or message.get("schema_version") != 1
                        or message.get("source") not in (
                            "live_rebot_102_uart_read_only", "live_rebot_102_teleoperation_events")
                        or message.get("joint_names") != list(NAMES)
                        or message.get("angle_unit") != "degree"
                        or message.get("timestamp_kind") != "host_monotonic_query_interval"
                        or message.get("enable_or_motion_commands_allowed") is not
                            (message.get("source") == "live_rebot_102_teleoperation_events")
                        or (self.input_events is None and message.get("source") != "live_rebot_102_uart_read_only")
                        or message.get("host_boot_id") != Path("/proc/sys/kernel/random/boot_id").read_text().strip()
                        or not isinstance(message.get("session_id"), str) or not message["session_id"]):
                    raise ValueError("unexpected leader metadata or restarted session")
                self.metadata = message
            elif kind == "leader_sample":
                if self.metadata is None or message.get("session_id") != self.metadata["session_id"]:
                    raise ValueError("leader sample session mismatch")
                a, b = message.get("request_t_s"), message.get("reply_t_s")
                if (type(a) not in (int, float) or type(b) not in (int, float)
                        or not math.isfinite(a) or not math.isfinite(b) or not 0 <= b-a <= self.max_age_s
                        or b > time.monotonic() + .001
                        or type(message.get("seq")) is not int or message["seq"] != self.count
                        or (self.samples and a < self.samples[-1]["reply_t_s"])):
                    raise ValueError("invalid leader sample time or sequence")
                reliable = message.get("reliable", {})
                raw = message.get("raw_servo_deg", {})
                if (set(reliable) != set(NAMES) or not all(reliable[n] is True for n in NAMES)
                        or set(raw) != set(NAMES) or any(type(raw[n]) not in (int, float)
                        or not math.isfinite(raw[n]) for n in NAMES)):
                    raise ValueError("leader feedback is incomplete, unreliable or nonfinite")
                message = {**message, "follower_request_preview": follower_request(message, self.limits)}
                self.samples.append(message)
                self.count += 1
            elif kind == "leader_error":
                self.error = str(message.get("error", "leader error"))
            elif kind == "leader_closed":
                self.closed = True
            else:
                raise ValueError("unexpected leader protocol message")

    def snapshot(self, frame_t_s):
        with self.lock:
            sample = next((v for v in reversed(self.samples) if v["reply_t_s"] <= frame_t_s), None)
            # Use the start of the request to bound the oldest possible angle.
            age = frame_t_s - sample["request_t_s"] if sample is not None else None
            fresh = sample is not None and age <= self.max_age_s and not self.error and not self.closed
            return {"status": "fresh" if fresh else "unavailable", "fresh": bool(fresh),
                    "age_upper_bound_s": age, "error": self.error,
                    "sample": sample if fresh else None, "recorded_samples": self.count}

    def start(self):
        if self.input_events is not None:
            self._start_events()
            return
        self.stderr = (self.output / "leader.stderr").open("x")
        try:
            self.process = subprocess.Popen(self.command, stdout=subprocess.PIPE, stderr=self.stderr,
                                            text=True, bufsize=1)
        except Exception:
            self.stderr.close()
            raise

        def read():
            try:
                with (self.output / "leader.jsonl").open("x", buffering=1) as log:
                    for line in self.process.stdout:
                        message = json.loads(line)
                        log.write(json.dumps(message, allow_nan=False) + "\n")
                        self.accept(message)
                code = self.process.wait()
                if not self.stopping:
                    self.error = f"leader process ended (exit {code})"
            except Exception as exc:
                self.error = str(exc)

        self.thread = threading.Thread(target=read, daemon=True)
        self.thread.start()

    def _start_events(self):
        def read():
            try:
                with self.input_events.open() as source, (self.output / "leader.jsonl").open("x", buffering=1) as log:
                    while not self.stop_event.is_set():
                        position = source.tell()
                        line = source.readline()
                        if not line.endswith("\n"):
                            source.seek(position)
                            self.stop_event.wait(.01)
                            continue
                        message = json.loads(line)
                        self.accept(message)
                        log.write(json.dumps(message, allow_nan=False) + "\n")
                        if self.closed or self.error:
                            return
            except Exception as exc:
                self.error = str(exc)
        self.thread = threading.Thread(target=read, daemon=True)
        self.thread.start()

    def stop(self):
        self.stopping = True
        self.stop_event.set()
        if self.process is not None:
            if self.process.poll() is None:
                self.process.terminate()
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=2)
            self.thread.join(timeout=2)
            self.process.stdout.close()
            self.stderr.close()
        elif self.thread is not None:
            self.thread.join(timeout=2)


def source_fingerprint(path):
    return {"path": str(Path(path).resolve()), "sha256": hashlib.sha256(Path(path).read_bytes()).hexdigest()}


def teaching_provenance(metadata, frame_metadata):
    """Classify teaching source while always using follower feedback for FK."""
    mode = metadata.get('demonstration_source', 'manual_drag')
    result = {'demonstration_source': mode, 'leader_request_used_as_follower_pose': False}
    if mode == 'manual_drag':
        return {'source': 'recorded_operator_drag_demonstration', **result}
    if mode not in ('leader_observation', 'external_teleoperation_events'):
        raise ValueError('unknown demonstration source')
    leader = frame_metadata.get('leader') or {}
    sample = leader.get('sample')
    max_age = metadata.get('leader_max_age_s', .15)
    if type(max_age) not in (int, float) or not 0 < max_age <= .3:
        raise ValueError('invalid leader maximum age in recording metadata')
    if (leader.get('fresh') is not True or not isinstance(sample, dict)
            or type(leader.get('age_upper_bound_s')) not in (int, float)
            or not 0 <= leader['age_upper_bound_s'] <= max_age):
        raise ValueError('leader teaching keyframe lacks a fresh recorded request')
    source = metadata.get('leader_source')
    if not isinstance(source, dict) or sample.get('session_id') != source.get('session_id'):
        raise ValueError('leader keyframe provenance/session mismatch')
    return {'source': 'recorded_demonstration_with_leader_observations', **result,
            'leader_source': source, 'leader_sample_seq': sample.get('seq'),
            'leader_request_mapping_status': sample.get('follower_request_preview', {}).get('mapping_status')}
