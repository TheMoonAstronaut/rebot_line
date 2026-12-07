#!/usr/bin/env python3
"""Relay panel buttons and axis telemetry between the two XIAO USB ports."""

import argparse
import fcntl
from contextlib import ExitStack, suppress
from pathlib import Path
import re
import select
import time
import termios

from check_panel_axis_usb import open_serial


FIRMWARE = {"PANEL_S3": "panel_s3_jog", "AXIS_C3": "axis_c3_jog"}
STATE_NAMES = ("BOOT", "LOCKED", "ARM_RELEASE", "READY", "START_WAIT",
               "FORWARD", "REVERSE", "RELEASE", "FAULT")


def identify(link):
    deadline = time.monotonic() + 3
    while True:
        link.send({"cmd": "HELLO"})
        try:
            message = link.receive("HELLO", timeout=0.4)
            break
        except TimeoutError:
            if time.monotonic() >= deadline:
                raise
    role = message.get("role")
    identity = message.get("device_id")
    if (role not in FIRMWARE or message.get("firmware") != FIRMWARE[role] or
            message.get("protocol") != 4 or not isinstance(identity, str) or
            not re.fullmatch(r"[0-9A-F]{12}", identity)):
        raise RuntimeError(f"Unexpected jog firmware on {link.port}: {message}")
    return role, identity


def relay(panel, axis, docking=None, axis_id=None, *, trace_jog=False):
    axis.send({"cmd": "STOP"})
    if docking is not None:
        axis.send({"cmd": "CAPS"})
    panel.buffer.clear()
    last_panel_seq = None
    last_panel_mask = None
    now = time.monotonic()
    previous_loop = last_panel = last_axis = now
    bridge_seq = 0
    last_axis_status = None
    print("USB jog active. Release all keys, then hold USR3 until RELEASE USR3.", flush=True)
    try:
        while True:
            ready, _, _ = select.select([panel.fd, axis.fd], [], [], 0.02)
            now = time.monotonic()
            if now - previous_loop >= 0.15 or now - last_panel >= 0.15:
                raise RuntimeError("Panel heartbeat lost. Axis locking; restart the bridge to resume.")
            if now - last_axis >= 0.5:
                raise RuntimeError("Axis status lost. Axis locking; restart the bridge to resume.")
            previous_loop = now
            if panel.fd in ready:
                panel.read()
                for message in panel.messages():
                    if message.get("type") != "KEYS":
                        continue
                    seq, mask = message.get("seq"), message.get("mask")
                    if type(seq) is not int or not 0 <= seq <= 0xFFFFFFFF or \
                       type(mask) is not int or not 0 <= mask <= 7:
                        raise RuntimeError("Invalid panel key heartbeat")
                    if last_panel_seq is not None and not 0 < (seq - last_panel_seq) % (1 << 32) < (1 << 31):
                        raise RuntimeError("Panel restarted or repeated a heartbeat")
                    gap = now - last_panel
                    last_panel_seq = seq
                    last_panel = now
                    if docking is not None:
                        command=docking.panel(mask)
                        if command: axis.send(command)
                    bridge_seq = (bridge_seq + 1) % (1 << 32)
                    if trace_jog and (last_panel_mask != mask or gap >= 0.050):
                        print(f"Panel keys: mask={mask} panel_seq={seq} axis_seq={bridge_seq} gap_ms={1000*gap:.1f}",
                              flush=True)
                    last_panel_mask = mask
                    axis.send({"cmd": "KEYS", "seq": bridge_seq,
                               "mask": docking.forwarded_keys(mask) if docking is not None else mask})
            if axis.fd in ready:
                axis.read()
                for message in axis.messages():
                    now=time.monotonic()
                    if trace_jog and message.get("type") == "LINK_DIAG":
                        print(f"Axis key watchdog: timeouts={message.get('timeouts')} gap_ms={message.get('gap_ms')} "
                              f"last_seq={message.get('seq')}", flush=True)
                    if docking is not None and message.get("type")=="CAPS":
                        docking.capabilities=message
                    if docking is not None and message.get("type")=="MOVE":
                        command=docking.reply(message)
                        if command: axis.send(command)
                    if message.get("type") != "AXIS":
                        continue
                    fields = ("state", "rev", "linked", "hz", "fwd", "back", "raw", "recovery", "homed", "home", "fault", "zeroed", "zero", "pos")
                    maxima = (len(STATE_NAMES) - 1, 1, 1, 8000, (1 << 63) - 1, (1 << 63) - 1, 7, 3, 1, 9, 11, 1, (1 << 32)-1, (1 << 63) - 1)
                    for field, maximum in zip(fields, maxima):
                        value = message.get(field)
                        minimum = -maximum if field == "pos" else 0
                        if type(value) is not int or not minimum <= value <= maximum:
                            raise RuntimeError(f"Invalid axis {field}: {message}")
                    if bool(message["homed"]) != (message["home"] == 5) or (message["homed"] and (message["fault"] or not message["zeroed"])):
                        raise RuntimeError(f"Inconsistent axis home state: {message}")
                    last_axis = now
                    if docking is not None:
                        command=docking.axis(message,axis_id,now)
                        if command: axis.send(command)
                    panel.send({"cmd": "AXIS", **{key: message[key] for key in fields}})
                    status = (message["state"], message["linked"], message["fault"], message["zeroed"], message["zero"])
                    if status != last_axis_status:
                        state, linked, fault, zeroed, zero = status
                        print(f"Axis: {STATE_NAMES[state]} linked={linked} fault={fault} zeroed={zeroed} "
                              f"zero={zero} pos={message['pos']}", flush=True)
                        if trace_jog and state in (0, 1):
                            axis.send({"cmd": "LINK_DIAG"})
                        last_axis_status = status
            if docking is not None:
                command=docking.poll(time.monotonic())
                if command: axis.send(command)
    finally:
        with suppress(OSError, RuntimeError):
            axis.send({"cmd": "STOP"})


def main(ports, dock_profile=None, dock_directory=None, *, trace_jog=False):
    ports = ports or sorted(Path("/dev/serial/by-id").glob("usb-Espressif_*"))
    if len(ports) != 2 or len({Path(port).resolve() for port in ports}) != 2:
        raise RuntimeError("Provide two different XIAO USB device paths")
    with ExitStack() as stack:
        links, identities, axis_id = {}, set(), None
        for port in ports:
            link = stack.enter_context(open_serial(port))
            fcntl.ioctl(link.fd,termios.TIOCEXCL)
            stack.callback(fcntl.ioctl,link.fd,termios.TIOCNXCL)
            role, identity = identify(link)
            if role in links or identity in identities:
                raise RuntimeError("Duplicate board role or device ID")
            links[role] = link
            identities.add(identity)
            if role=="AXIS_C3": axis_id=identity
            print(f"{role} at {Path(port).resolve()}", flush=True)
        docking=None
        if dock_profile is not None:
            import yaml
            from rebot_line_robot.line_docking.bridge import DockingInbox
            if dock_directory is None: raise ValueError("--dock-directory required with --dock-profile")
            docking=DockingInbox(yaml.safe_load(Path(dock_profile).read_text()),dock_directory)
            stack.callback(docking.close)
        relay(links["PANEL_S3"], links["AXIS_C3"], docking, axis_id, trace_jog=trace_jog)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ports", nargs="*", help="Two USB serial paths, in either order")
    parser.add_argument("--dock-profile",type=Path,help="Enable reference-based MOVE inbox; requires commissioned profile")
    parser.add_argument("--dock-directory",type=Path,help="Private request/response directory; old requests are skipped")
    parser.add_argument("--trace-jog", action="store_true", help="Log panel key changes and query C3 watchdog evidence")
    try:
        args=parser.parse_args()
        main(args.ports, args.dock_profile, args.dock_directory, trace_jog=args.trace_jog)
    except KeyboardInterrupt:
        print("USB jog stopped.")
    except (OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"USB jog stopped: {error}\n")
