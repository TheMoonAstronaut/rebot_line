"""Optional event tap for the existing LeRobot teleoperation/recording loop.

This producer owns the UART. A reBot Line recorder tails its event file instead
of opening the same leader port a second time. Upstream connect/configure behavior
is preserved; this class is NOT the read-only leader diagnostic.
"""

from dataclasses import dataclass
import json
import logging
from pathlib import Path

from lerobot.teleoperators.config import TeleoperatorConfig
from lerobot.teleoperators.rebot_102_leader import RebotArm102Leader, RebotArm102LeaderTeleopConfig

from .leader_reader import metadata, read_sample, serial_lease


@TeleoperatorConfig.register_subclass("rebot_102_leader_recording")
@dataclass
class RecordingLeaderConfig(RebotArm102LeaderTeleopConfig):
    event_path: str | None = None


class RecordingLeader(RebotArm102Leader):
    """Original leader lifecycle plus fresh, timestamped action provenance."""

    config_class = RecordingLeaderConfig
    name = "rebot_102_leader_recording"

    def __init__(self, config):
        super().__init__(config)
        self.events = None
        self.event_header = None
        self.sequence = 0
        self.uart_lease = None

    def connect(self, calibrate=True):
        if not self.config.event_path:
            raise ValueError("recording leader requires a new event_path")
        # Reserve the new output before any upstream device/configuration call.
        self.events = Path(self.config.event_path).open("x", buffering=1)
        self.sequence = 0
        self.event_header = None
        try:
            self.uart_lease = serial_lease(self.config.port)
            self.uart_lease.__enter__()
            super().connect(calibrate=calibrate)
            self.event_header = metadata(self.config, self.calibration_fpath if self.calibration_fpath.exists() else None)
            self.event_header.update(source="live_rebot_102_teleoperation_events",
                                     enable_or_motion_commands_allowed=True)
            self._emit(self.event_header)
        except Exception:
            if self.is_connected:
                super().disconnect()
            if self.uart_lease is not None:
                self.uart_lease.__exit__(None, None, None)
                self.uart_lease = None
            self.events.close()
            self.events = None
            raise

    def _emit(self, row):
        self.events.write(json.dumps(row, default=str, allow_nan=False) + "\n")

    def get_action(self):
        if self.bus is None or self.event_header is None:
            raise RuntimeError("recording leader is not connected")
        try:
            row = read_sample(self.bus, self.config, self.sequence, self.event_header["session_id"])
            self._emit(row)
            self.sequence += 1
            return {f"{name}.pos": value for name, value in row["public_action_deg"].items()}
        except Exception as exc:
            self._emit({"type": "leader_error", "error": str(exc)})
            raise

    def disconnect(self):
        try:
            if self.is_connected:
                super().disconnect()
        finally:
            if self.events is not None:
                try:
                    self._emit({"type": "leader_closed", "samples": self.sequence})
                except (OSError, ValueError):
                    # A full disk must not block the upstream follower cleanup.
                    logging.exception('Failed to close the leader event log cleanly')
                finally:
                    try:
                        self.events.close()
                    except OSError:
                        logging.exception('Failed to flush the leader event log')
                    self.events = None
            if self.uart_lease is not None:
                self.uart_lease.__exit__(None, None, None)
                self.uart_lease = None
