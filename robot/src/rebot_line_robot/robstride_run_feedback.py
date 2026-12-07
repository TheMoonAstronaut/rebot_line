"""Observe fresh RobStride type-2 drive states without transmitting on CAN."""

from dataclasses import dataclass
import socket
import struct
import time


CAN_FRAME = struct.Struct("=IB3x8s")
CAN_FILTER = struct.Struct("=II")
CAN_EXTENDED = 0x80000000
CAN_REMOTE = 0x40000000
TYPE_2 = 0x02000000
TYPE_AND_ADDRESSES = 0x1F00FFFF
RUN_MODE_STATUS = 2
MAX_STATE_AGE_S = 0.15


@dataclass(frozen=True)
class RobStrideState:
    received_at_s: float
    mode: int
    faults: int
    data: bytes


class RobStrideRunFeedback:
    def __init__(self, channel: str, motor_addresses: list[tuple[int, int]]) -> None:
        self._addresses = motor_addresses
        self._states: dict[tuple[int, int], RobStrideState] = {}
        self._socket = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            filters = b"".join(
                CAN_FILTER.pack(
                    CAN_EXTENDED | TYPE_2 | (motor_id << 8) | host_id,
                    CAN_EXTENDED | CAN_REMOTE | TYPE_AND_ADDRESSES,
                )
                for motor_id, host_id in motor_addresses
            )
            self._socket.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
            self._socket.bind((channel,))
            self._socket.setblocking(False)
        except Exception:
            self._socket.close()
            raise

    def close(self) -> None:
        self._socket.close()

    def read(self) -> None:
        for _ in range(128):
            try:
                frame = self._socket.recv(CAN_FRAME.size)
            except BlockingIOError:
                return
            arbitration, length, data = CAN_FRAME.unpack(frame)
            if length != 8:
                continue
            address = ((arbitration >> 8) & 0xFF, arbitration & 0xFF)
            mode = (arbitration >> 22) & 0x03
            faults = (arbitration >> 16) & 0x3F
            self._states[address] = RobStrideState(time.monotonic(), mode, faults, data)

    def latest(self, motor_address: tuple[int, int]) -> RobStrideState | None:
        return self._states.get(motor_address)

    def check(self, enabled_at: float, active_count: int) -> bool:
        """Allow a brief startup interval, then require every drive to report Run."""
        self.read()
        now = time.monotonic()
        waiting = False
        for address in self._addresses[:active_count]:
            state = self.latest(address)
            received, mode, faults = (-1.0, -1, 0) if state is None else (state.received_at_s, state.mode, state.faults)
            fresh = received >= enabled_at and now - received <= MAX_STATE_AGE_S
            if fresh and faults:
                raise RuntimeError(f"motor {address[0]} reports RobStride fault bits 0x{faults:02x}")
            if not fresh or mode != RUN_MODE_STATUS:
                if now - enabled_at <= MAX_STATE_AGE_S:
                    waiting = True
                elif not fresh:
                    raise RuntimeError(f"motor {address[0]} has no fresh RobStride run feedback")
                else:
                    raise RuntimeError(f"motor {address[0]} drive mode is {mode}, expected Run (2)")
        return not waiting


def wait_for_reset(watcher, addresses, after_s: float, timeout_s: float, *, now=time.monotonic, pause=time.sleep) -> None:
    pending = set(addresses)
    while pending:
        watcher.read()
        for address in tuple(pending):
            state = watcher.latest(address)
            if state is not None and state.received_at_s >= after_s and state.mode == 0:
                pending.remove(address)
        if pending:
            if now() - after_s > timeout_s:
                ids = sorted(address[0] for address in pending)
                raise RuntimeError(f"fresh Reset feedback not confirmed for motor IDs {ids}")
            pause(0.01)
