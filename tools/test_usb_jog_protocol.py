#!/usr/bin/env python3
"""Offline protocol-4 relay checks. No serial devices are opened."""
import errno
import termios
import unittest
from unittest.mock import patch

from check_panel_axis_usb import UsbSerial, open_serial
from run_usb_jog import relay, identify


class Link:
    def __init__(self, fd=1, messages=()):
        self.fd=fd
        self.pending=list(messages)
        self.sent=[]
        self.buffer=bytearray()
        self.port="fake"
    def send(self, message): self.sent.append(message)
    def read(self): pass
    def receive(self, *_args, **_kwargs): return self.pending.pop(0)
    def messages(self):
        while self.pending: yield self.pending.pop(0)


class ProtocolTest(unittest.TestCase):
    def status(self, **changes):
        return {"type":"AXIS", "state":1, "rev":0, "linked":1, "hz":0,
                "fwd":999, "back":1, "raw":5, "recovery":0,
                "homed":1, "home":5, "fault":0, "zeroed":1, "zero":1, "pos":0, **changes}
    def run_frame(self, frame):
        panel=Link(1)
        axis=Link(2,[frame])
        try:
            with patch("run_usb_jog.select.select",side_effect=[([2],[],[]),KeyboardInterrupt()]), patch("builtins.print"):
                try: relay(panel,axis)
                except KeyboardInterrupt: pass
        finally: self.assertEqual(axis.sent[-1],{"cmd":"STOP"})
        return panel.sent
    def test_homed_and_signed_position(self):
        for position in (0,-123,456):
            sent=self.run_frame(self.status(pos=position))
            self.assertEqual(sent[0]["homed"],1)
            self.assertEqual(sent[0]["pos"],position)
    def test_homing_progress_and_home_pending(self):
        for phase in (1,2,3,4,8,9):
            sent=self.run_frame(self.status(homed=0,home=phase,pos=-25))
            self.assertEqual(sent[0]["home"],phase)
    def test_invalid_reference_or_flags_stops_relay(self):
        for changes in ({"home":2},{"fault":1},{"homed":True},{"pos":1<<63},{"home":10}):
            with self.assertRaises(RuntimeError): self.run_frame(self.status(**changes))
    def test_versions_must_match(self):
        for version in (3,4):
            link=Link(messages=[{"role":"AXIS_C3","firmware":"axis_c3_jog",
                                "protocol":version,"device_id":"E4B323C6AB54"}])
            if version==4: self.assertEqual(identify(link)[0],"AXIS_C3")
            else:
                with self.assertRaises(RuntimeError): identify(link)

    def test_transient_panel_write_keeps_jog_relay_alive(self):
        panel = UsbSerial(1, "panel-port")
        axis = Link(2, [self.status(), self.status(pos=1)])
        writes = []

        def write(fd, data):
            self.assertEqual(fd, panel.fd)
            writes.append(bytes(data))
            if len(writes) == 1:
                raise BlockingIOError(errno.EAGAIN, "try again")
            return len(data)

        readiness = [([2], [], []), ([], [1], []), ([2], [], []), KeyboardInterrupt()]
        with patch("run_usb_jog.select.select", side_effect=readiness), \
             patch("check_panel_axis_usb.os.write", side_effect=write), patch("builtins.print"):
            with self.assertRaises(KeyboardInterrupt):
                relay(panel, axis)
        self.assertEqual(writes[0], writes[1])
        self.assertIn(b'"pos":1', writes[2])
        self.assertEqual(axis.sent, [{"cmd": "STOP"}, {"cmd": "STOP"}])

    def test_jog_trace_correlates_panel_keys_and_axis_watchdog(self):
        panel = Link(1, [{"type": "KEYS", "seq": 50, "mask": 0},
                         {"type": "KEYS", "seq": 51, "mask": 4}])
        axis = Link(2, [self.status(state=0),
                        {"type": "LINK_DIAG", "timeouts": 1, "gap_ms": 151, "seq": 1}])
        readiness = [([1, 2], [], []), KeyboardInterrupt()]
        with patch("run_usb_jog.select.select", side_effect=readiness), patch("builtins.print") as log:
            with self.assertRaises(KeyboardInterrupt):
                relay(panel, axis, trace_jog=True)
        self.assertEqual(axis.sent, [{"cmd": "STOP"},
                                     {"cmd": "KEYS", "seq": 1, "mask": 0},
                                     {"cmd": "KEYS", "seq": 2, "mask": 4},
                                     {"cmd": "LINK_DIAG"}, {"cmd": "STOP"}])
        lines = [call.args[0] for call in log.call_args_list]
        self.assertTrue(any("mask=4 panel_seq=51 axis_seq=2" in line for line in lines))
        self.assertIn("Axis key watchdog: timeouts=1 gap_ms=151 last_seq=1", lines)


class SerialTest(unittest.TestCase):
    def test_reopen_discards_old_output_without_waiting_for_drain(self):
        with patch("check_panel_axis_usb.os.open", return_value=1), \
             patch("check_panel_axis_usb.os.close"), patch("check_panel_axis_usb.fcntl.ioctl"), \
             patch("check_panel_axis_usb.termios.tcgetattr", side_effect=lambda _: [0] * 6), \
             patch("check_panel_axis_usb.termios.tcsetattr"), \
             patch("check_panel_axis_usb.tty.setraw") as raw, \
             patch("check_panel_axis_usb.termios.tcflush") as flush:
            with open_serial("axis-port"):
                raw.assert_called_once_with(1, termios.TCSANOW)
                flush.assert_called_once_with(1, termios.TCIOFLUSH)

    def test_empty_nonblocking_read_keeps_buffer(self):
        link = UsbSerial(1, "axis-port")
        link.buffer.extend(b'{"type":')
        with patch("check_panel_axis_usb.os.read", side_effect=BlockingIOError(errno.EAGAIN, "try again")):
            link.read()
        self.assertEqual(link.buffer, b'{"type":')

    def test_stop_after_partial_timed_out_frame_disarms_invalid_prefix(self):
        link = UsbSerial(1, "axis-port")
        key_frame = b'{"cmd":"KEYS","seq":1,"mask":1}\n'
        sent = []

        def write(_fd, data):
            if not sent:
                sent.append(bytes(data[:-1]))
                return len(data) - 1
            if data == b'\n':
                raise BlockingIOError(errno.EAGAIN, "try again")
            sent.append(bytes(data))
            return len(data)

        with patch("check_panel_axis_usb.os.write", side_effect=write), \
             patch("check_panel_axis_usb.select.select", return_value=([], [], [])):
            with self.assertRaisesRegex(TimeoutError, "axis-port.*KEYS"):
                link.send({"cmd": "KEYS", "seq": 1, "mask": 1})
            link.send({"cmd": "STOP"})
        self.assertEqual(b"".join(sent), key_frame[:-1] + b'!\n{"cmd":"STOP"}\n')

    def test_disconnected_read_identifies_port(self):
        link = UsbSerial(1, "axis-port")
        with patch("check_panel_axis_usb.os.read", side_effect=OSError(errno.EIO, "USB I/O error")):
            with self.assertRaisesRegex(OSError, "axis-port.*read"):
                link.read()


if __name__ == "__main__": unittest.main()
