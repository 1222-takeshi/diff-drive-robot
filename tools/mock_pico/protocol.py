"""Line splitting and VEL parsing, compatible with the Pico firmware.

References: firmware/pico/src/main.cpp (receive loop, handle_command) and
firmware/pico/src/protocol.cpp (parse_velocity_command).
"""

LINE_MAX = 63  # main.cpp: char line_buf[64], extra bytes are dropped
VEL_MIN = -255
VEL_MAX = 255
_C_SPACE = b' \t\n\v\f\r'  # isspace() in the C locale
_DIGITS = b'0123456789'


class LineSplitter:
    """Split a byte stream into lines like the firmware receive loop."""

    def __init__(self):
        self._buf = bytearray()

    def feed(self, data):
        lines = []
        for c in data:
            if c in b'\r\n':
                if self._buf:
                    lines.append(bytes(self._buf))
                    self._buf.clear()
            elif len(self._buf) < LINE_MAX:
                self._buf.append(c)
        return lines


def _strtol(s, pos):
    """Mimic C strtol(base=10): return (value, end). end == pos on failure."""
    i = pos
    while i < len(s) and s[i] in _C_SPACE:
        i += 1
    sign = 1
    if i < len(s) and s[i] in b'+-':
        sign = -1 if s[i] == ord('-') else 1
        i += 1
    start = i
    while i < len(s) and s[i] in _DIGITS:
        i += 1
    if i == start:
        return 0, pos
    return sign * int(s[start:i]), i


def parse_vel(line):
    """Return (left, right) for a valid VEL line, otherwise None."""
    if line is None:
        return None
    if isinstance(line, str):
        line = line.encode('utf-8', 'replace')
    line = line.split(b'\0', 1)[0]  # the C string ends at the first NUL
    if not line.startswith(b'VEL '):
        return None
    left, end = _strtol(line, 4)
    if end == 4:
        return None
    right, end2 = _strtol(line, end)
    if end2 == end:
        return None
    if not (VEL_MIN <= left <= VEL_MAX and VEL_MIN <= right <= VEL_MAX):
        return None
    return left, right


class VelCommand:
    """Targets and watchdog time; only valid lines update them (FR-M-7)."""

    def __init__(self):
        self.left = 0
        self.right = 0
        self.last_valid_time = None

    def apply(self, line, now):
        cmd = parse_vel(line)
        if cmd is None:
            return False
        self.left, self.right = cmd
        self.last_valid_time = now
        return True
