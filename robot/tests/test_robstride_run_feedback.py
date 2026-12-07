from collections import deque

import pytest

from rebot_line_robot import robstride_run_feedback as feedback


class SocketDouble:
    def __init__(self, frames):
        self.frames = deque(frames)

    def recv(self, _size):
        if not self.frames:
            raise BlockingIOError()
        return self.frames.popleft()


def frame(motor, mode, faults=0):
    address = feedback.CAN_EXTENDED | feedback.TYPE_2 | (mode << 22) | (faults << 16) | (motor << 8) | 0xFD
    return feedback.CAN_FRAME.pack(address, 8, b"\0" * 8)


def test_reset_and_fault_frames_prevent_drive_run_verification(monkeypatch):
    watcher = feedback.RobStrideRunFeedback.__new__(feedback.RobStrideRunFeedback)
    watcher._addresses = [(1, 0xFD), (2, 0xFD)]
    watcher._states = {}
    watcher._socket = SocketDouble([frame(1, 2), frame(2, 0)])
    now = 1.0
    monkeypatch.setattr(feedback.time, "monotonic", lambda: now)

    assert not watcher.check(1.0, 2)
    now = 1.16
    watcher._socket.frames.extend([frame(1, 2), frame(2, 0)])
    with pytest.raises(RuntimeError, match="motor 2 drive mode is 0"):
        watcher.check(1.0, 2)

    watcher._socket.frames.append(frame(2, 2, 0x01))
    with pytest.raises(RuntimeError, match="motor 2 reports RobStride fault bits 0x01"):
        watcher.check(1.0, 2)

    watcher._socket.frames.append(frame(2, 2))
    assert watcher.check(1.0, 2)
    now = 1.32
    with pytest.raises(RuntimeError, match="motor 1 has no fresh"):
        watcher.check(1.0, 2)
