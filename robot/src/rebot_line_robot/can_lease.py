"""Keep one reBot Line command owner per CAN bus."""

import fcntl
import os
from pathlib import Path
import re


LOCK_DIRECTORY = Path("/tmp")  # Same for desktop MCP, terminals and local workers.
PENDING_HOME = b"needs-home\n"


class CanLeaseBusy(RuntimeError):
    """Another process owns the CAN interface."""


class CanLease:
    def __init__(self, channel: str) -> None:
        if not re.fullmatch(r"[a-zA-Z0-9_-]+", channel):
            raise ValueError(f"invalid SocketCAN interface: {channel!r}")
        self.path = LOCK_DIRECTORY / f"rebot-line-{os.getuid()}-{channel}.lock"
        self.channel = channel
        self._fd: int | None = None

    def acquire(self) -> None:
        if self._fd is not None:
            raise RuntimeError("CAN lease is already held")
        fd = os.open(self.path, os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
        try:
            if os.fstat(fd).st_uid != os.getuid():
                raise PermissionError(f"unexpected owner for CAN lock {self.path}")
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise CanLeaseBusy(f"{self.channel} is in use by another reBot Line process") from exc
        except Exception:
            os.close(fd)
            raise
        self._fd = fd

    def release(self) -> None:
        if self._fd is not None:
            os.close(self._fd)
            self._fd = None

    def mark_motion_active(self, *, recover_interrupted_home: bool = False) -> bool:
        if self._fd is None:
            raise RuntimeError("acquire the CAN lease before enabling motion")
        marker = os.pread(self._fd, 32, 0)
        if marker == PENDING_HOME and recover_interrupted_home:
            return False
        if marker:
            raise RuntimeError("the previous real-arm session did not confirm a safe home and release")
        os.pwrite(self._fd, PENDING_HOME, 0)
        os.fsync(self._fd)
        return True

    def has_pending_home(self) -> bool:
        if self._fd is None:
            raise RuntimeError("acquire the CAN lease before inspecting the home marker")
        marker = os.pread(self._fd, 32, 0)
        if marker and marker != PENDING_HOME:
            raise RuntimeError("unrecognized pending home marker")
        return marker == PENDING_HOME

    def mark_motion_closed(self) -> None:
        if self._fd is None:
            raise RuntimeError("release confirmation requires the CAN lease")
        os.ftruncate(self._fd, 0)
        os.fsync(self._fd)
