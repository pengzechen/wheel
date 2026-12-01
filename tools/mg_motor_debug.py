#!/usr/bin/env python3
"""Bench tool for the MG wheel motors (custom 0x3E UART protocol).

Protocol mirrored from ESP32/WBR_Control/MGServo.h and testMG.h:

  command frame : 3E <cmd> <id> <len> <chk([0..3])> [data ...] [chk(data)]
  checksum      : (sum of the bytes) & 0xFF

  0xA1 torque   data = int16  little endian   (raw torque/current command)
  0xA2 speed    data = int32  little endian   (unit: 0.01 deg/s, e.g. 16000 = 160)
  0x9C state    no data, 5-byte frame

  reply is always 13 bytes:
    3E <cmd> <id> 07 <chk([0..3])> T iqL iqH spdL spdH encL encH <chk([5..11])>
    T        int8    temperature [C]
    iq       int16   raw current, A = raw * 3.3 / 2048
    speed    int16   deg/s = raw / 10
    encoder  uint16  raw encoder counts

Usage:
  python3 tools/mg_motor_debug.py -p /dev/ttyUSB0 scan
  python3 tools/mg_motor_debug.py -p /dev/ttyUSB0 read -i 1
  python3 tools/mg_motor_debug.py -p /dev/ttyUSB0 torque -i 1 20
  python3 tools/mg_motor_debug.py -p /dev/ttyUSB0 monitor -i 1
  python3 tools/mg_motor_debug.py -p /dev/ttyUSB0            # interactive shell

Nothing is sent to the motor unless you ask for it, so the wheels stay put.
"""

import argparse
import struct
import sys
import time
from dataclasses import dataclass

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover
    print("pyserial is missing:  pip install pyserial", file=sys.stderr)
    raise SystemExit(1)

FRAME_HEAD = 0x3E
CMD_TORQUE = 0xA1
CMD_SPEED = 0xA2
CMD_STATE = 0x9C

REPLY_DATA_LEN = 7
REPLY_TOTAL_LEN = 5 + REPLY_DATA_LEN + 1  # 13


def checksum(data: bytes) -> int:
    return sum(data) & 0xFF


def build_frame(cmd: int, motor_id: int, data: bytes = b"") -> bytes:
    head = bytes([FRAME_HEAD, cmd, motor_id, len(data)])
    head += bytes([checksum(head)])
    if data:
        head += data + bytes([checksum(data)])
    return head


def torque_frame(motor_id: int, value: int) -> bytes:
    value = max(-32768, min(32767, int(value)))
    return build_frame(CMD_TORQUE, motor_id, struct.pack("<h", value))


def speed_frame(motor_id: int, deg_per_s: float) -> bytes:
    raw = int(round(deg_per_s * 100))
    return build_frame(CMD_SPEED, motor_id, struct.pack("<i", raw))


def state_frame(motor_id: int) -> bytes:
    return build_frame(CMD_STATE, motor_id)


@dataclass
class MotorState:
    motor_id: int
    command: int
    temperature_c: int
    iq_raw: int
    current_a: float
    speed_raw: int
    speed_dps: float
    encoder: int

    def __str__(self) -> str:
        return (
            f"ID {self.motor_id}: temp {self.temperature_c:+d} C | "
            f"iq {self.iq_raw:+6d} ({self.current_a:+7.3f} A) | "
            f"speed {self.speed_dps:+8.2f} deg/s | encoder {self.encoder:5d}"
        )


def find_frames(buffer: bytes, expected_id=None):
    """Pick every well-formed 13-byte reply out of a byte stream.

    A half-duplex single-wire motor echoes the command back, so the buffer may
    start with our own frame; scanning instead of assuming an offset handles
    that, plus any line noise or a late reply from a previous command.
    """
    frames = []
    index = 0
    while index + REPLY_TOTAL_LEN <= len(buffer):
        if buffer[index] != FRAME_HEAD:
            index += 1
            continue
        candidate = buffer[index:index + REPLY_TOTAL_LEN]
        motor_id = candidate[2]
        ok = (
            candidate[3] == REPLY_DATA_LEN
            and checksum(candidate[:4]) == candidate[4]
            and checksum(candidate[5:12]) == candidate[12]
            and (expected_id is None or motor_id == expected_id)
        )
        if not ok:
            index += 1
            continue
        iq_raw = struct.unpack_from("<h", candidate, 6)[0]
        speed_raw = struct.unpack_from("<h", candidate, 8)[0]
        encoder = struct.unpack_from("<H", candidate, 10)[0]
        frames.append(
            (
                MotorState(
                    motor_id=motor_id,
                    command=candidate[1],
                    temperature_c=struct.unpack_from("<b", candidate, 5)[0],
                    iq_raw=iq_raw,
                    current_a=iq_raw * 3.3 / 2048.0,
                    speed_raw=speed_raw,
                    speed_dps=speed_raw / 10.0,
                    encoder=encoder,
                ),
                candidate,
            )
        )
        index += REPLY_TOTAL_LEN
    return frames


def hexs(data: bytes) -> str:
    return " ".join(f"{b:02X}" for b in data) if data else "(none)"


class MotorLink:
    def __init__(self, port: str, baud: int, timeout: float = 0.12, echo: bool = False):
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self.show_raw = echo
        self.ser = serial.Serial(port, baud, timeout=0.01)
        for attr in ("dtr", "rts"):
            try:
                setattr(self.ser, attr, False)
            except Exception:
                pass
        self.ser.reset_input_buffer()

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    def send_only(self, payload: bytes):
        self.ser.reset_input_buffer()
        self.ser.write(payload)
        self.ser.flush()

    def transact(self, payload: bytes, expected_id=None, timeout=None, quiet=False):
        timeout = self.timeout if timeout is None else timeout
        self.send_only(payload)
        deadline = time.time() + timeout
        buffer = b""
        while time.time() < deadline:
            chunk = self.ser.read(256)
            if chunk:
                buffer += chunk
                # Stop early once a complete valid reply is in hand.
                if find_frames(buffer, expected_id):
                    break
        frames = find_frames(buffer, expected_id)
        if self.show_raw and not quiet:
            print(f"    tx {len(payload):2d}B: {hexs(payload)}")
            print(f"    rx {len(buffer):2d}B: {hexs(buffer)}")
        return (frames[0] if frames else None), buffer

    # ---- high level helpers -------------------------------------------------
    def read_state(self, motor_id, quiet=False):
        return self.transact(state_frame(motor_id), motor_id, quiet=quiet)

    def set_torque(self, motor_id, value, quiet=False):
        return self.transact(torque_frame(motor_id, value), motor_id, quiet=quiet)

    def set_speed(self, motor_id, deg_per_s, quiet=False):
        return self.transact(speed_frame(motor_id, deg_per_s), motor_id, quiet=quiet)


def cmd_scan(link, ids, timeout):
    print(f"Scanning motor IDs {ids[0]}..{ids[-1]} on {link.port} @ {link.baud} baud")
    found = []
    for motor_id in ids:
        frame, raw = link.transact(state_frame(motor_id), motor_id, timeout=timeout)
        if frame:
            state, bytes_ = frame
            found.append(motor_id)
            print(f"  [{motor_id:2d}] ACK  {state}")
            if state.command != CMD_STATE:
                print(f"       note: reply command byte is 0x{state.command:02X}, expected 0x9C")
        else:
            print(f"  [{motor_id:2d}] ---  no valid reply ({len(raw)} bytes rx: {hexs(raw[:16])})")
    print(f"Done. Responding IDs: {found if found else 'none'}")
    return 0 if found else 1


def print_or_complain(result):
    if result is None:
        print("  no valid reply")
        return 1
    state, _ = result
    print(f"  {state}")
    return 0


def cmd_read(link, ids, repeat, interval):
    rc = 0
    while True:
        for motor_id in ids:
            frame, _ = link.read_state(motor_id)
            rc |= print_or_complain(frame)
        if repeat <= 1:
            return rc
        repeat -= 1
        time.sleep(interval)


def cmd_monitor(link, ids, interval, duration):
    start = time.time()
    print("Monitoring. Ctrl+C to stop.")
    try:
        while duration <= 0 or time.time() - start < duration:
            line = []
            for motor_id in ids:
                frame, _ = link.read_state(motor_id, quiet=True)
                if frame:
                    state, _ = frame
                    line.append(
                        f"ID{state.motor_id} spd {state.speed_dps:+8.2f} dps "
                        f"iq {state.current_a:+6.2f}A enc {state.encoder:5d} T{state.temperature_c:+d}C"
                    )
                else:
                    line.append(f"ID{motor_id} (no reply)")
            print(f"{time.time() - start:7.1f}s  " + "   |   ".join(line))
            time.sleep(interval)
    except KeyboardInterrupt:
        print("\nstopped")
    return 0


def interactive(link, default_ids):
    print("MG motor shell. 'h' for help.")
    while True:
        try:
            line = input("mg> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            return 0
        if not line:
            continue
        parts = line.split()
        verb = parts[0].lower()
        args = parts[1:]

        def ids_arg(fallback=default_ids):
            if args and args[0].isdigit():
                return [int(args.pop(0))]
            return list(fallback)

        try:
            if verb in ("q", "quit", "exit"):
                return 0
            if verb in ("h", "help", "?"):
                print(
                    "  read [id]            read state\n"
                    "  monitor [id]         poll until Ctrl+C\n"
                    "  torque [id] <value>  torque command, e.g. torque 1 20\n"
                    "  speed  [id] <deg/s>  speed command, e.g. speed 1 160\n"
                    "  stop   [id]          torque 0 and speed 0\n"
                    "  scan                 probe IDs 1..16\n"
                    "  raw on|off           show tx/rx hex\n"
                    "  q                    quit"
                )
            elif verb in ("read", "r", "state"):
                for motor_id in ids_arg():
                    frame, _ = link.read_state(motor_id)
                    print_or_complain(frame)
            elif verb == "monitor":
                cmd_monitor(link, ids_arg(), 0.2, 0)
            elif verb in ("torque", "t"):
                motor_id = ids_arg()[0]
                value = int(args[0])
                frame, _ = link.set_torque(motor_id, value)
                print_or_complain(frame)
            elif verb in ("speed", "s"):
                motor_id = ids_arg()[0]
                value = float(args[0])
                frame, _ = link.set_speed(motor_id, value)
                print_or_complain(frame)
            elif verb == "stop":
                for motor_id in ids_arg():
                    link.set_torque(motor_id, 0, quiet=True)
                    link.set_speed(motor_id, 0, quiet=True)
                    print(f"  ID {motor_id}: stop sent")
            elif verb == "scan":
                cmd_scan(link, list(range(1, 17)), 0.12)
            elif verb in ("raw", "echo"):
                link.show_raw = args and args[0].lower() == "on"
                print(f"  raw hex dump: {'on' if link.show_raw else 'off'}")
            else:
                print("  unknown command, 'h' for help")
        except (ValueError, IndexError):
            print("  bad argument, 'h' for help")


def main():
    parser = argparse.ArgumentParser(description="MG wheel motor bench tool")
    parser.add_argument("-p", "--port", default="/dev/ttyUSB0", help="serial port (default /dev/ttyUSB0)")
    parser.add_argument("-b", "--baud", type=int, default=115200, help="baud rate (default 115200)")
    parser.add_argument("-i", "--id", type=int, default=1, help="motor id (default 1)")
    parser.add_argument("-t", "--timeout", type=float, default=0.12, help="reply timeout in s (default 0.12)")
    parser.add_argument("-v", "--verbose", action="store_true", help="print raw tx/rx hex")
    parser.add_argument("-l", "--list", action="store_true", help="list serial ports and exit")

    sub = parser.add_subparsers(dest="command")
    p_scan = sub.add_parser("scan", help="probe motor IDs 1..16")
    p_scan.add_argument("--max-id", type=int, default=16)

    p_read = sub.add_parser("read", help="read motor state")
    p_read.add_argument("-n", "--repeat", type=int, default=1)
    p_read.add_argument("--interval", type=float, default=0.2)

    p_mon = sub.add_parser("monitor", help="poll one or more motors")
    p_mon.add_argument("-n", "--duration", type=float, default=0)
    p_mon.add_argument("--interval", type=float, default=0.2)

    p_torque = sub.add_parser("torque", help="send a torque command")
    p_torque.add_argument("value", type=int)

    p_speed = sub.add_parser("speed", help="send a speed command in deg/s")
    p_speed.add_argument("value", type=float)

    p_stop = sub.add_parser("stop", help="send zero torque and zero speed")

    args = parser.parse_args()

    if args.list:
        for info in list_ports.comports():
            print(f"{info.device:20s} {info.description}")
        return 0

    try:
        link = MotorLink(args.port, args.baud, args.timeout, args.verbose)
    except serial.SerialException as exc:
        print(f"cannot open {args.port}: {exc}", file=sys.stderr)
        return 2

    try:
        if args.command == "scan":
            return cmd_scan(link, list(range(1, args.max_id + 1)), args.timeout)
        if args.command == "read":
            return cmd_read(link, [args.id], args.repeat, args.interval)
        if args.command == "monitor":
            return cmd_monitor(link, [args.id], args.interval, args.duration)
        if args.command == "torque":
            frame, _ = link.set_torque(args.id, args.value)
            print_or_complain(frame)
            return 0 if frame else 1
        if args.command == "speed":
            frame, _ = link.set_speed(args.id, args.value)
            print_or_complain(frame)
            return 0 if frame else 1
        if args.command == "stop":
            link.set_torque(args.id, 0, quiet=True)
            link.set_speed(args.id, 0, quiet=True)
            print(f"stop sent to ID {args.id}")
            return 0
        link.show_raw = True
        return interactive(link, [args.id])
    finally:
        link.close()


if __name__ == "__main__":
    raise SystemExit(main())
