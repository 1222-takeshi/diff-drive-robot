#!/usr/bin/env python3
"""Interactive serial probe for the Pico firmware (real-kit sessions).

Talks to the Pico over USB serial without ROS, for the MN1 session checks
(docs/mn1-session-procedure.md): send VEL lines once or as a 5 Hz stream,
and print every ENC/IMU line with a millisecond timestamp so the rotation
direction and the 300 ms command watchdog can be checked from the record.

Commands (one per line on stdin):
  VEL <l> <r>         send one VEL line (values -255..255)
  stream <l> <r> <s>  send VEL at 5 Hz for <s> seconds, then stay silent
                      (watch the wheels stop on the firmware watchdog)
  stop                send VEL 0 0 once
  quit                send VEL 0 0 and exit

Requires pyserial. Example:
  python3 tools/pico_probe/pico_probe.py --port /dev/tty.usbmodem101
"""

import argparse
import sys
import threading
import time

VEL_MIN = -255
VEL_MAX = 255
STREAM_RATE_HZ = 5.0


def format_vel(left, right):
    """Encode one VEL line, rejecting values the firmware would reject."""
    for value in (left, right):
        if not (VEL_MIN <= value <= VEL_MAX):
            raise ValueError(
                f'VEL value out of range ({VEL_MIN}..{VEL_MAX}): {value}')
    return f'VEL {left} {right}\n'.encode()


def parse_user_command(text):
    """Return an action tuple for one stdin line, or None for a blank line."""
    parts = text.split()
    if not parts:
        return None
    head = parts[0].lower()
    if head == 'vel' and len(parts) == 3:
        return ('send', format_vel(int(parts[1]), int(parts[2])))
    if head == 'stream' and len(parts) == 4:
        left, right, seconds = int(parts[1]), int(parts[2]), float(parts[3])
        format_vel(left, right)  # range check before streaming
        if seconds <= 0:
            raise ValueError('stream seconds must be > 0')
        return ('stream', left, right, seconds)
    if head == 'stop' and len(parts) == 1:
        return ('send', format_vel(0, 0))
    if head in ('quit', 'exit') and len(parts) == 1:
        return ('quit',)
    raise ValueError(
        f'unknown command: {text!r} (VEL l r | stream l r sec | stop | quit)')


class SerialLink:
    """Thin pyserial wrapper; tests substitute a pty-backed object instead."""

    def __init__(self, port, baud_rate):
        import serial  # imported lazily so the pure helpers test anywhere
        self._serial = serial.Serial(port, baud_rate, timeout=0.1)

    def write(self, data):
        self._serial.write(data)

    def read_available(self):
        waiting = self._serial.in_waiting
        return self._serial.read(waiting) if waiting > 0 else b''

    def close(self):
        self._serial.close()


def _reader_loop(link, out, start, stop_flag):
    buffer = b''
    while not stop_flag.is_set():
        data = link.read_available()
        if not data:
            time.sleep(0.01)
            continue
        buffer += data
        while b'\n' in buffer:
            line, buffer = buffer.split(b'\n', 1)
            elapsed_ms = int((time.monotonic() - start) * 1000)
            out.write(f'[{elapsed_ms:>7} ms] {line.decode(errors="ignore").strip()}\n')
            out.flush()


def run_session(link, instream, out):
    """Run the command loop until quit/EOF. Always ends with VEL 0 0."""
    start = time.monotonic()
    stop_flag = threading.Event()
    reader = threading.Thread(
        target=_reader_loop, args=(link, out, start, stop_flag), daemon=True)
    reader.start()
    try:
        for raw in instream:
            try:
                action = parse_user_command(raw)
            except ValueError as error:
                out.write(f'error: {error}\n')
                out.flush()
                continue
            if action is None:
                continue
            if action[0] == 'quit':
                break
            if action[0] == 'send':
                link.write(action[1])
            elif action[0] == 'stream':
                _, left, right, seconds = action
                payload = format_vel(left, right)
                deadline = time.monotonic() + seconds
                while time.monotonic() < deadline:
                    link.write(payload)
                    time.sleep(1.0 / STREAM_RATE_HZ)
                out.write(
                    f'stream done; staying silent so the firmware watchdog '
                    f'(300 ms) can stop the wheels\n')
                out.flush()
    finally:
        try:
            link.write(format_vel(0, 0))
        except Exception:
            pass
        stop_flag.set()
        reader.join(timeout=1.0)
        link.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True,
                        help='serial device (macOS: /dev/tty.usbmodem*, '
                             'Linux: /dev/ttyACM0)')
    parser.add_argument('--baud-rate', type=int, default=115200)
    args = parser.parse_args(argv)
    link = SerialLink(args.port, args.baud_rate)
    try:
        run_session(link, sys.stdin, sys.stdout)
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
