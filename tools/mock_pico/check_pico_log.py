"""Check mock_pico run logs against AC-M-1..7 and AC-M-11 (FR-M-18).

Reads truth.csv, proto.csv and events.csv from a mock_pico --log-dir run.
Tolerances are parameters (DQ-15 may change them):

    python3 -m tools.mock_pico.check_pico_log RUN_DIR \\
        [--params mock_params.yaml] [--straight-tolerance 0.01] ...

Exit code: 0 PASS (no FAIL; SKIP means the log has no scenario for the
criterion), 1 FAIL, 2 usage or input error.
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import re
import sys
from dataclasses import dataclass, field, replace

if __package__ in (None, ''):  # allow `python3 tools/mock_pico/check_pico_log.py`
    sys.path.insert(0, os.path.dirname(os.path.dirname(
        os.path.dirname(os.path.abspath(__file__)))))

from tools.mock_pico.mock_pico import HEADERS, build_parser  # noqa: E402
from tools.mock_pico.protocol import parse_vel  # noqa: E402

TIME_EPS = 1e-6
AC_NAMES = ('AC-M-1', 'AC-M-2', 'AC-M-3', 'AC-M-4', 'AC-M-5', 'AC-M-6',
            'AC-M-7', 'AC-M-11')
TWO_DEC = re.compile(r'^-?\d+\.\d{2}$')


@dataclass(frozen=True)
class Tolerances:
    cadence_sec: float = 0.05
    watchdog_sec: float = 0.05
    ramp_rpm: float = 0.01
    after_stop_count: int = 0
    straight_relative: float = 0.01
    start_delay_sec: float = 0.03
    pulse_count: float = 1.0
    quantum_pulses: float = 0.01


@dataclass
class Check:
    name: str
    status: str
    detail: str = ''
    reasons: list = field(default_factory=list)

    def line(self):
        extra = '; '.join(self.reasons)
        text = self.name + ': ' + self.status
        if self.detail:
            text += ' ' + self.detail
        if extra:
            text += ' -- ' + extra
        return text


@dataclass
class Cycle:
    t_mono: float
    t_virt: float
    x: float
    y: float
    yaw: float
    omega_l: float
    omega_r: float
    ramp_l: float
    ramp_r: float


@dataclass
class SimCycle:
    cycle: Cycle
    ramp_before: list
    ramp_after: list
    enc_emitted: bool
    segment: int
    measured: list


def _finite(value, label):
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise ValueError(f'{label}: not a number: {value!r}')
    if not math.isfinite(number):
        raise ValueError(f'{label}: non-finite value')
    return number


def read_params(path):
    """Read the effective mock_pico parameters (flat YAML, standard library)."""
    defaults = vars(build_parser().parse_args([]))
    values = dict(defaults)
    if path is None:
        return argparse.Namespace(**values)
    with open(path, encoding='utf-8') as f:
        for raw in f:
            line = raw.split('#', 1)[0].strip()
            if not line:
                continue
            key, sep, text = line.partition(':')
            key, text = key.strip(), text.strip()
            if not sep or key not in values or key in ('params', 'log_dir'):
                raise ValueError(f'{path}: unknown parameter {key!r}')
            default = values[key]
            if isinstance(default, bool):
                if text.lower() not in ('true', 'false'):
                    raise ValueError(f'{path}: {key} must be true or false')
                values[key] = text.lower() == 'true'
            elif isinstance(default, str):
                values[key] = text
            elif key == 'port':
                try:
                    values[key] = int(text)
                except ValueError:
                    raise ValueError(f'{path}: {key} must be an integer')
            else:
                values[key] = _finite(text, f'{path}: {key}')
    for key in ('wheel_separation', 'true_encoder_slits',
                'true_encoder_gear_ratio', 'encoder_edges_per_slit',
                'firmware_encoder_slits', 'ctrl_period', 'watchdog_sec'):
        if values[key] <= 0:
            raise ValueError(f'{path}: {key} must be positive')
    for key in ('wheel_radius', 'target_rpm_max_fw', 'ramp_rpm_per_step'):
        if values[key] < 0:
            raise ValueError(f'{path}: {key} must be nonnegative')
    if not 0 <= values['port'] <= 65535:
        raise ValueError(f'{path}: port must be between 0 and 65535')
    p_true = (values['true_encoder_slits'] * values['true_encoder_gear_ratio']
              * values['encoder_edges_per_slit'])
    if not math.isfinite(p_true) or p_true == 0:
        raise ValueError(f'{path}: encoder pulses per revolution must be finite and positive')
    return argparse.Namespace(**values)


def load_logs(directory):
    def read_csv(name):
        path = os.path.join(directory, name)
        with open(path, encoding='utf-8', newline='') as f:
            rows = list(csv.reader(f))
        if not rows or tuple(rows[0]) != tuple(HEADERS[name]):
            raise ValueError(f'{path}: unexpected header')
        if any(len(row) != len(HEADERS[name]) for row in rows[1:]):
            raise ValueError(f'{path}: row has the wrong number of fields')
        return path, rows[1:]

    path, rows = read_csv('truth.csv')
    truth = [Cycle(*(_finite(v, path) for v in row)) for row in rows]
    if any(b.t_virt < a.t_virt for a, b in zip(truth, truth[1:])):
        raise ValueError(f'{path}: t_virt goes backwards')
    distinct = []
    for row in truth:
        if not distinct or abs(row.t_virt - distinct[-1].t_virt) > TIME_EPS:
            distinct.append(row)
    cycles = distinct[1:]  # first t_virt row is the initial pose before any step

    path, rows = read_csv('proto.csv')
    proto_rows = [(_finite(row[0], path), row[1], row[2]) for row in rows]
    path, rows = read_csv('events.csv')
    event_rows = [(_finite(row[0], path), row[1], row[2]) for row in rows]
    cycles = _cycle_times(distinct, proto_rows)
    return truth, cycles, proto_rows, event_rows


def _cycle_times(distinct, proto_rows):
    """Give each cycle the time of its IMU line.

    truth.csv is sampled every 20 ms, so its row may be later than the cycle.
    A cycle without an IMU line (no client) keeps the row time.
    """
    imu = sorted(t for t, d, line in proto_rows
                 if d == 'tx' and line.startswith('IMU '))
    cycles, pos = [], 0
    for previous, row in zip(distinct, distinct[1:]):
        sent = None
        while pos < len(imu) and imu[pos] <= row.t_mono + TIME_EPS:
            if imu[pos] > previous.t_mono + TIME_EPS:
                sent = imu[pos]
            pos += 1
        cycles.append(row if sent is None else replace(row, t_mono=sent))
    return cycles


def _clamp_step(diff, step):
    return max(-step, min(step, diff))


def simulate(cycles, proto_rows, params):
    """Replay the wheel ramp/watchdog model from received VEL lines."""
    step = params.ramp_rpm_per_step
    wd = params.watchdog_sec
    max_rpm = params.target_rpm_max_fw
    p_true = (params.true_encoder_slits * params.true_encoder_gear_ratio
              * params.encoder_edges_per_slit)
    target, ramp, sign = [0, 0], [0.0, 0.0], [1.0, 1.0]
    direction = [1.0, 1.0]  # direction driven in the previous period
    last_valid = None
    rx = sorted(((t, i, line) for i, (t, d, line) in enumerate(proto_rows)
                 if d == 'rx'), key=lambda x: (x[0], x[1]))
    rx_pos = 0
    sim, segment = [], 0

    def expire(now):
        nonlocal target, ramp, last_valid, segment
        if last_valid is not None and now - last_valid > wd + 1e-9:
            target, ramp, last_valid = [0, 0], [0.0, 0.0], None
            segment += 1  # the watchdog also resets the quantize pulse carry

    def apply_rx(now, line):
        nonlocal target, last_valid
        expire(now)
        cmd = parse_vel(line)
        if cmd is None:
            return
        target = [cmd[0], cmd[1]]
        for i, value in enumerate(cmd):
            if value != 0:
                sign[i] = 1.0 if value > 0 else -1.0
        last_valid = now

    for cycle in cycles:
        while rx_pos < len(rx) and rx[rx_pos][0] <= cycle.t_mono + TIME_EPS:
            now, _, line = rx[rx_pos]
            apply_rx(now, line)
            rx_pos += 1
        expire(cycle.t_mono)
        ramp_before = list(ramp)
        used_target = list(target)
        measured = []
        for i in range(2):
            value = ramp_before[i]
            if params.signed_enc:
                value *= direction[i]
            measured.append(round(value, 2))
        if used_target == [0, 0]:
            ramp = [max(r - step, 0.0) for r in ramp]
            omega_zero = ramp == [0.0, 0.0]
            if omega_zero:
                ramp = [0.0, 0.0]
        else:
            omega_zero = False
            for i in range(2):
                goal = abs(used_target[i]) / 255.0 * max_rpm
                diff = goal - ramp[i]
                ramp[i] += _clamp_step(diff, step)
        enc_emitted = not (used_target == [0, 0] and omega_zero)
        direction = [1.0 if params.fw_stop_dir and used_target[i] == 0 else sign[i]
                     for i in range(2)]
        sim.append(SimCycle(cycle, ramp_before, list(ramp), enc_emitted,
                            segment, measured))
        if not enc_emitted:
            segment += 1
    while rx_pos < len(rx):
        now, _, line = rx[rx_pos]
        apply_rx(now, line)
        rx_pos += 1
    return sim, p_true


def map_enc(sim, proto_rows):
    """Map tx ENC rows to simulated cycles; returns [(row_t, line, SimCycle)]."""
    by_time = [(c.cycle.t_mono, c) for c in sim]
    mapped, problems = [], []
    for t, direction, line in proto_rows:
        if direction != 'tx' or not valid_enc(line):
            continue  # a malformed line is reported by AC-M-1
        match = next((c for ct, c in by_time if abs(ct - t) <= TIME_EPS), None)
        if match is None:
            problems.append(f'ENC at t={t:.6f} has no matching control cycle')
        else:
            mapped.append((t, line, match))
    return mapped, problems


def parse_enc(line):
    parts = line.split()
    return float(parts[1]), float(parts[2])


def valid_imu(line):
    parts = line.split()
    if len(parts) != 7 or parts[0] != 'IMU':
        return False
    if not all(TWO_DEC.match(p) for p in parts[1:]):
        return False
    yaw = float(parts[1])
    return 0.0 <= yaw < 360.0


def valid_enc(line):
    parts = line.split()
    return (len(parts) == 3 and parts[0] == 'ENC'
            and all(TWO_DEC.match(p) for p in parts[1:]))


def sessions_and_reconnects(event_rows):
    """Return (sessions, reconnect times, replaced disconnects without a connect).

    A replacement is "disconnect replaced" directly followed by "connect". The
    server reads the clock again for the disconnect, so it may be the later one.
    """
    sessions, reconnects, unpaired, open_start, replaced = [], [], [], None, None
    for t, name, detail in event_rows:
        if replaced is not None:
            if name == 'connect':
                reconnects.append(t)
                if open_start is not None:
                    sessions.append((open_start, min(replaced, t)))
                    open_start = None
            else:
                unpaired.append(replaced)
                if open_start is not None:
                    sessions.append((open_start, replaced))
                    open_start = None
            replaced = None
        if name == 'connect':
            if open_start is not None:
                sessions.append((open_start, t))
            open_start = t
        elif name == 'disconnect':
            if detail == 'replaced':
                replaced = t
            elif open_start is not None:
                sessions.append((open_start, t))
                open_start = None
    if replaced is not None:
        unpaired.append(replaced)
        if open_start is not None:
            sessions.append((open_start, replaced))
    elif open_start is not None:
        sessions.append((open_start, None))
    return sessions, reconnects, unpaired


def check_m1(cycles, proto_rows, event_rows, sim, params, tol):
    reasons = []
    tx = [(t, line) for t, d, line in proto_rows if d == 'tx']
    if not tx:
        reasons.append('no tx lines')
    imu_rows, enc_rows = [], []
    for t, line in tx:
        if line.startswith('IMU '):
            if not valid_imu(line):
                reasons.append(f'invalid IMU format: {line!r}')
            imu_rows.append(t)
        elif line.startswith('ENC '):
            if not valid_enc(line):
                reasons.append(f'invalid ENC format: {line!r}')
            enc_rows.append(t)
        else:
            reasons.append(f'unexpected tx line: {line!r}')
    if not imu_rows:
        reasons.append('no IMU line')
    if any(abs(cycle.ramp_l) > tol.ramp_rpm or abs(cycle.ramp_r) > tol.ramp_rpm
           or abs(cycle.omega_l) > TIME_EPS or abs(cycle.omega_r) > TIME_EPS
           for cycle in cycles) and not enc_rows:
        reasons.append('motion present but no ENC line')
    for a, b in zip(cycles, cycles[1:]):
        if abs((b.t_virt - a.t_virt) - params.ctrl_period) > TIME_EPS:
            reasons.append(f'virtual time step {b.t_virt - a.t_virt:.6f} != '
                           f'ctrl_period {params.ctrl_period}')
            break
    mapped, problems = map_enc(sim, proto_rows)
    reasons.extend(problems[:3])
    for _t, _line, cycle in mapped:
        if not cycle.enc_emitted:
            reasons.append('ENC sent while the simulated wheel is stopped')
            break
    sessions = sessions_and_reconnects(event_rows)[0]
    if not sessions and cycles:
        # A log may have been captured without server events; check every cycle.
        sessions = [(cycles[0].t_mono, None)]
    for start, end in sessions:
        expected = [c for c in cycles if c.t_mono >= start - TIME_EPS
                    and (end is None or c.t_mono < end - TIME_EPS)]
        seen = [t for t in imu_rows if t >= start - TIME_EPS
                and (end is None or t < end - TIME_EPS)]
        if len(seen) != len(expected):
            reasons.append(f'session {start:.3f}: {len(seen)} IMU lines, '
                           f'expected {len(expected)} cycles')
        for a, b in zip(seen, seen[1:]):
            if abs((b - a) - params.ctrl_period) > tol.cadence_sec:
                reasons.append(f'IMU interval {b - a:.3f} s != ctrl_period')
                break
        expected_enc = [sc for sc in sim if sc.enc_emitted
                        and start - TIME_EPS <= sc.cycle.t_mono
                        and (end is None or sc.cycle.t_mono < end - TIME_EPS)]
        seen_enc = [t for t, _, _ in mapped if t >= start - TIME_EPS
                    and (end is None or t < end - TIME_EPS)]
        if len(seen_enc) != len(expected_enc):
            reasons.append(f'session {start:.3f}: {len(seen_enc)} ENC lines, '
                           f'expected {len(expected_enc)} moving cycles')
    if reasons:
        return Check('AC-M-1', 'FAIL', reasons=reasons)
    return Check('AC-M-1', 'PASS',
                 f'{len(imu_rows)} IMU, {len(enc_rows)} ENC, {len(cycles)} cycles')


def check_m2(sim, proto_rows, params, tol):
    reasons = []
    for sc in sim:
        c = sc.cycle
        if abs(c.ramp_l - sc.ramp_after[0]) > tol.ramp_rpm:
            reasons.append(f't={c.t_virt:.3f}: rampL {c.ramp_l} != {sc.ramp_after[0]:.4f}')
            break
        if abs(c.ramp_r - sc.ramp_after[1]) > tol.ramp_rpm:
            reasons.append(f't={c.t_virt:.3f}: rampR {c.ramp_r} != {sc.ramp_after[1]:.4f}')
            break
    if not params.quantize:
        mapped, _ = map_enc(sim, proto_rows)
        for t, line, sc in mapped:
            left, right = parse_enc(line)
            for side, seen, want in (('left', left, sc.measured[0]),
                                     ('right', right, sc.measured[1])):
                if abs(seen - want) > tol.ramp_rpm:
                    reasons.append(f't={t:.3f}: ENC {side} {seen} != ramp {want:.4f}')
                    break
            else:
                continue
            break
    if reasons:
        return Check('AC-M-2', 'FAIL', reasons=reasons)
    return Check('AC-M-2', 'PASS', f'{len(sim)} ramp rows checked')


def check_m3(sim, proto_rows, tol):
    moving, stop_vel, stop_time, stop_count, segments = None, None, None, 0, []
    for t, direction, line in proto_rows:
        cmd = parse_vel(line) if direction == 'rx' else None
        if cmd is not None:
            if cmd == (0, 0):
                if moving is not None and stop_vel is None:
                    stop_vel, stop_time, stop_count = moving, t, 0
            else:
                if stop_vel is not None:
                    segments.append((stop_vel, stop_time, t, stop_count))
                stop_vel, stop_time = None, None
                moving = cmd
        elif direction == 'tx' and line.startswith('ENC ') and stop_vel is not None:
            stop_count += 1
    if stop_vel is not None:
        segments.append((stop_vel, stop_time, None, stop_count))
    if not segments:
        return Check('AC-M-3', 'SKIP', 'no stop command after a non-zero VEL')
    reasons = []
    for cmd, start, end, count in segments:
        expected = sum(
            1 for sc in sim if sc.enc_emitted
            and sc.cycle.t_mono >= start - TIME_EPS
            and (end is None or sc.cycle.t_mono < end - TIME_EPS))
        if abs(count - expected) > tol.after_stop_count:
            reasons.append(f'VEL {cmd[0]} {cmd[1]}: {count} ENC rows after stop, '
                           f'expected {expected} (+-{tol.after_stop_count})')
    if reasons:
        return Check('AC-M-3', 'FAIL', reasons=reasons)
    return Check('AC-M-3', 'PASS', f'{len(segments)} stop segment(s)')


def check_m4(cycles, proto_rows, event_rows, params, tol):
    reasons = []
    logged = sorted(t for t, name, _ in event_rows if name == 'watchdog')
    valid_vel = sorted(((t, parse_vel(line)) for t, d, line in proto_rows
                        if d == 'rx' and parse_vel(line) is not None),
                       key=lambda item: item[0])
    nonzero = [(t, cmd) for t, cmd in valid_vel if cmd != (0, 0)]
    horizon = max([c.t_mono for c in cycles]
                  + [t for t, _, _ in proto_rows]
                  + [t for t, _, _ in event_rows], default=0.0)
    for i, (t, _cmd) in enumerate(valid_vel):
        next_t = next((nt for nt, _ in valid_vel[i + 1:]
                       if nt > t + TIME_EPS), float('inf'))
        end = next_t if next_t != float('inf') else horizon
        if end > t + params.watchdog_sec + 1e-9:
            if not any(t + params.watchdog_sec < w <=
                       t + params.watchdog_sec + tol.watchdog_sec for w in logged):
                reasons.append(f'no watchdog after VEL at {t:.3f} with no new VEL '
                               f'for {(end - t):.3f} s')
    for t in logged:
        before = [v for v in valid_vel if v[0] < t - TIME_EPS]
        if not before:
            reasons.append(f'watchdog at {t:.3f} without a prior valid VEL')
            continue
        last_t, _last_cmd = before[-1]
        delta = t - last_t
        if delta <= params.watchdog_sec:
            reasons.append(f'watchdog after {delta:.3f} s <= {params.watchdog_sec} s')
        if delta > params.watchdog_sec + tol.watchdog_sec:
            reasons.append(f'watchdog after {delta:.3f} s > '
                           f'{params.watchdog_sec} + {tol.watchdog_sec} s')
        next_vel = min((nt for nt, cmd in nonzero if nt > t - TIME_EPS),
                       default=float('inf'))
        for c in cycles:
            if t - TIME_EPS <= c.t_mono < next_vel - TIME_EPS:
                if abs(c.ramp_l) > tol.ramp_rpm or abs(c.ramp_r) > tol.ramp_rpm \
                        or abs(c.omega_l) > TIME_EPS or abs(c.omega_r) > TIME_EPS:
                    reasons.append(f'wheel not stopped after watchdog at {t:.3f}')
                    break
    if not logged:
        if reasons:
            return Check('AC-M-4', 'FAIL', reasons=reasons)
        return Check('AC-M-4', 'SKIP', 'no watchdog stop in log')
    if reasons:
        return Check('AC-M-4', 'FAIL', reasons=reasons)
    return Check('AC-M-4', 'PASS', f'{len(logged)} watchdog stop(s)')


def check_m5(cycles, proto_rows, event_rows, sim, tol):
    reasons = []
    invalid_rx = [(t, line) for t, d, line in proto_rows
                  if d == 'rx' and parse_vel(line) is None]
    invalid_events = [(t, detail) for t, name, detail in event_rows
                      if name == 'invalid_line']
    if len(invalid_rx) != len(invalid_events):
        reasons.append(f'{len(invalid_rx)} invalid rx lines, '
                       f'{len(invalid_events)} invalid_line events')
    else:
        for (t, _), (et, _) in zip(invalid_rx, invalid_events):
            if abs(t - et) > TIME_EPS:
                reasons.append(f'invalid_line at {et:.3f}, rx at {t:.3f}')
                break
    if not invalid_rx:
        if reasons:
            return Check('AC-M-5', 'FAIL', reasons=reasons)
        return Check('AC-M-5', 'SKIP', 'no invalid rx lines in log')
    rx_times = sorted((t, i) for i, (t, d, _) in enumerate(proto_rows)
                      if d == 'rx')
    sim_by_virt = {sc.cycle.t_virt: sc for sc in sim}
    for t, _ in invalid_rx:
        next_rx = next((rt for rt, _ in rx_times if rt > t + TIME_EPS), float('inf'))
        for sc in sim:
            c = sc.cycle
            if t - TIME_EPS <= c.t_mono < next_rx - TIME_EPS:
                if abs(c.ramp_l - sim_by_virt[c.t_virt].ramp_after[0]) > tol.ramp_rpm \
                        or abs(c.ramp_r - sim_by_virt[c.t_virt].ramp_after[1]) > tol.ramp_rpm:
                    reasons.append(f'invalid line at {t:.3f} changed the ramp')
                    break
        else:
            continue
        break
    if reasons:
        return Check('AC-M-5', 'FAIL', reasons=reasons)
    return Check('AC-M-5', 'PASS', f'{len(invalid_rx)} invalid line(s) ignored')


def _command_events(proto_rows):
    out = []
    for t, direction, line in proto_rows:
        if direction == 'rx':
            cmd = parse_vel(line)
            if cmd is not None:
                out.append((t, cmd))
    return out


def check_m6(cycles, proto_rows, event_rows, params, tol, p_true):
    commands = _command_events(proto_rows)
    if not commands or not cycles:
        return Check('AC-M-6', 'SKIP', 'no straight run in log')
    period = params.ctrl_period
    step = params.ramp_rpm_per_step
    max_rpm = params.target_rpm_max_fw
    r_true = params.wheel_radius
    selected = None
    for t0, cmd in commands:
        if cmd[0] == 0 or cmd[0] != cmd[1]:
            continue
        before = [c for c in cycles if c.t_mono < t0 - TIME_EPS]
        if before and (abs(before[-1].ramp_l) > tol.ramp_rpm
                       or abs(before[-1].ramp_r) > tol.ramp_rpm):
            continue
        kB = next((i for i, c in enumerate(cycles)
                   if c.t_mono >= t0 - TIME_EPS
                   and (abs(c.ramp_l) > tol.ramp_rpm or abs(c.ramp_r) > tol.ramp_rpm)),
                  None)
        if kB is None:
            continue
        selected = (t0, cmd, kB)
        break
    if selected is None:
        return Check('AC-M-6', 'SKIP', 'no straight run from rest in log')
    t0, cmd, kB = selected
    end_time = next((t for t, c in commands
                     if t > t0 + TIME_EPS and c != cmd), None)
    end_idx = len(cycles) - 1
    if end_time is not None:
        end_idx = next((i for i, c in enumerate(cycles)
                        if i > kB and c.t_mono >= end_time - TIME_EPS),
                       len(cycles) - 1)
    watchdog_times = [t for t, name, _ in event_rows if name == 'watchdog']
    for i in range(kB + 1, end_idx + 1):
        if cycles[i].ramp_l < cycles[i - 1].ramp_l - tol.ramp_rpm \
                or cycles[i].ramp_r < cycles[i - 1].ramp_r - tol.ramp_rpm:
            mid_watchdog = any(
                cycles[i - 1].t_mono + TIME_EPS < w < cycles[i].t_mono - TIME_EPS
                for w in watchdog_times)
            if end_time is None or i < end_idx or mid_watchdog:
                end_idx = i - 1  # the previous period was cut short by the watchdog
            break
    if end_idx <= kB:
        return Check('AC-M-6', 'FAIL', reasons=['straight run too short'])
    t_b = cycles[kB]
    t_end = cycles[end_idx]
    T = t_end.t_virt - t_b.t_virt
    cycles_T = round(T / period)
    if cycles_T <= 0 or abs(T - cycles_T * period) > TIME_EPS:
        return Check('AC-M-6', 'FAIL', reasons=[f'bad straight duration {T:.6f} s'])
    r_ss = abs(cmd[0]) * max_rpm / 255.0
    if r_ss <= 0:
        return Check('AC-M-6', 'FAIL', reasons=['zero steady speed'])
    w_ss = r_ss * params.firmware_encoder_slits / p_true * 2 * math.pi / 60.0
    expected = (r_true * params.firmware_encoder_slits / p_true * 2 * math.pi / 60.0
                * period * sum(min(step * j, r_ss) for j in range(1, cycles_T + 1)))
    d = math.hypot(t_end.x - t_b.x, t_end.y - t_b.y)
    limit = tol.straight_relative * r_true * w_ss * T
    reasons = []
    if abs(d - expected) > limit:
        reasons.append(f'd={d:.6f} m, expected {expected:.6f} +-{limit:.6f}')
    delay = t_b.t_mono - t0
    if delay < -TIME_EPS or delay > period + tol.start_delay_sec:
        reasons.append(f'VEL->t_B delay {delay:.3f} s > '
                       f'{period}+{tol.start_delay_sec} s')
    if reasons:
        return Check('AC-M-6', 'FAIL', reasons=reasons)
    return Check('AC-M-6', 'PASS',
                 f'T={T:.2f} s d={d:.6f} m expected={expected:.6f} m')


def check_m7(cycles, proto_rows, event_rows, params, tol, p_true):
    _sessions, reconnects, unpaired = sessions_and_reconnects(event_rows)
    if not reconnects and not unpaired:
        return Check('AC-M-7', 'SKIP', 'no reconnect in log')
    reasons = [f'disconnect replaced at {t:.3f} without a connect' for t in unpaired]
    for t_rec in reconnects:
        before = [c for c in cycles if c.t_mono < t_rec - TIME_EPS]
        after = [c for c in cycles if c.t_mono >= t_rec - TIME_EPS]
        if before and after:
            dt = after[0].t_virt - before[-1].t_virt
            omega_max = (params.target_rpm_max_fw
                         * params.firmware_encoder_slits / p_true
                         * 2 * math.pi / 60.0)
            move_bound = (params.wheel_radius * omega_max * (dt + params.ctrl_period)
                          * 1.5)
            yaw_bound = (params.wheel_radius * 2 * omega_max
                         / params.wheel_separation * (dt + params.ctrl_period) * 1.5)
            moved = math.hypot(after[0].x - before[-1].x,
                               after[0].y - before[-1].y)
            turned = abs(after[0].yaw - before[-1].yaw)
            if moved > move_bound or turned > yaw_bound:
                reasons.append(f'pose reset/jump across reconnect at {t_rec:.3f}')
        imu_after = [t for t, d, line in proto_rows
                     if d == 'tx' and line.startswith('IMU ') and t >= t_rec - TIME_EPS]
        if after and not imu_after:
            reasons.append(f'no IMU line after reconnect at {t_rec:.3f}')
        moving_before = [cmd for t, cmd in _command_events(proto_rows)
                         if t < t_rec - TIME_EPS and cmd != (0, 0)]
        if moving_before:
            last_valid = max(t for t, cmd in _command_events(proto_rows)
                             if t < t_rec - TIME_EPS and cmd != (0, 0))
            deadline = last_valid + params.watchdog_sec
            next_vel = min((t for t, cmd in _command_events(proto_rows)
                            if t > last_valid + TIME_EPS), default=float('inf'))
            if next_vel > deadline + 1e-9 and deadline >= t_rec - TIME_EPS:
                watch = [t for t, name, _ in event_rows if name == 'watchdog']
                if not any(deadline < w <= deadline + tol.watchdog_sec for w in watch):
                    reasons.append(f'no watchdog stop after reconnect at {t_rec:.3f}')
    if reasons:
        return Check('AC-M-7', 'FAIL', reasons=reasons)
    return Check('AC-M-7', 'PASS', f'{len(reconnects)} reconnect(s) kept pose')


def check_m11(sim, proto_rows, params, tol):
    if not params.quantize:
        return Check('AC-M-11', 'SKIP', 'quantize disabled')
    unit = 60.0 / (params.firmware_encoder_slits * params.ctrl_period)
    mapped, problems = map_enc(sim, proto_rows)
    reasons = list(problems[:3])
    reported_totals = {}
    expected_totals = {}
    for _t, line, sc in mapped:
        left, right = parse_enc(line)
        for idx, value in enumerate((left, right)):
            pulses = abs(value) / unit
            if value * (sc.measured[idx] if params.signed_enc else 1.0) < 0:
                reasons.append(f'ENC {value} has the wrong sign')
            if abs(pulses - round(pulses)) > tol.quantum_pulses:
                reasons.append(f'ENC {value} is not a multiple of {unit:.4f} rpm')
            seg_totals = reported_totals.setdefault(sc.segment, [0.0, 0.0])
            seg_totals[idx] += pulses
    for sc in sim:
        if sc.enc_emitted:
            totals = expected_totals.setdefault(sc.segment, [0.0, 0.0])
            for idx in range(2):
                totals[idx] += abs(sc.ramp_before[idx]) / unit
    for seg, expected in expected_totals.items():
        reported = reported_totals.get(seg, [0.0, 0.0])
        for idx in range(2):
            if abs(reported[idx] - expected[idx]) > tol.pulse_count:
                reasons.append(f'segment {seg} wheel {idx}: {reported[idx]:.3f} '
                               f'pulses, expected {expected[idx]:.3f} '
                               f'(+-{tol.pulse_count})')
    if not mapped and not reasons:
        reasons.append('no ENC lines to judge')
    if reasons:
        return Check('AC-M-11', 'FAIL', reasons=reasons[:4])
    return Check('AC-M-11', 'PASS',
                 f'{len(mapped)} ENC rows, unit={unit:.4f} rpm')


def evaluate(directory, params=None, tolerances=None):
    tol = tolerances or Tolerances()
    params = params or read_params(None)
    _truth, cycles, proto_rows, event_rows = load_logs(directory)
    sim, p_true = simulate(cycles, proto_rows, params)
    checks = [
        check_m1(cycles, proto_rows, event_rows, sim, params, tol),
        check_m2(sim, proto_rows, params, tol),
        check_m3(sim, proto_rows, tol),
        check_m4(cycles, proto_rows, event_rows, params, tol),
        check_m5(cycles, proto_rows, event_rows, sim, tol),
        check_m6(cycles, proto_rows, event_rows, params, tol, p_true),
        check_m7(cycles, proto_rows, event_rows, params, tol, p_true),
        check_m11(sim, proto_rows, params, tol),
    ]
    return checks


def _tolerances_from_args(args):
    values = Tolerances(
        cadence_sec=args.cadence_tolerance_sec,
        watchdog_sec=args.watchdog_tolerance_sec,
        ramp_rpm=args.ramp_tolerance_rpm,
        after_stop_count=args.after_stop_tolerance,
        straight_relative=args.straight_tolerance,
        start_delay_sec=args.start_delay_tolerance_sec,
        pulse_count=args.pulse_tolerance,
        quantum_pulses=args.quantum_tolerance,
    )
    for key, value in vars(values).items():
        if not math.isfinite(value) or value < 0:
            raise ValueError(f'{key} must be a finite non-negative number')
    return values


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='Judge mock_pico logs against AC-M-1..7 and AC-M-11 (FR-M-18)')
    parser.add_argument('log_dir', help='directory with truth.csv, proto.csv, events.csv')
    parser.add_argument('--params', help='effective mock_pico parameter YAML')
    parser.add_argument('--cadence-tolerance-sec', type=float, default=Tolerances.cadence_sec)
    parser.add_argument('--watchdog-tolerance-sec', type=float, default=Tolerances.watchdog_sec)
    parser.add_argument('--ramp-tolerance-rpm', type=float, default=Tolerances.ramp_rpm)
    parser.add_argument('--after-stop-tolerance', type=int, default=Tolerances.after_stop_count)
    parser.add_argument('--straight-tolerance', type=float, default=Tolerances.straight_relative)
    parser.add_argument('--start-delay-tolerance-sec', type=float,
                        default=Tolerances.start_delay_sec)
    parser.add_argument('--pulse-tolerance', type=float, default=Tolerances.pulse_count)
    parser.add_argument('--quantum-tolerance', type=float, default=Tolerances.quantum_pulses)
    args = parser.parse_args(argv)
    try:
        tol = _tolerances_from_args(args)
        params = read_params(args.params)
        checks = evaluate(args.log_dir, params, tol)
    except (OSError, ValueError, csv.Error) as exc:
        print(f'check_pico_log: error: {exc}', file=sys.stderr)
        return 2
    for check in checks:
        print(check.line())
    overall = 'FAIL' if any(c.status == 'FAIL' for c in checks) else 'PASS'
    print('OVERALL: ' + overall)
    return 0 if overall == 'PASS' else 1


if __name__ == '__main__':
    sys.exit(main())
