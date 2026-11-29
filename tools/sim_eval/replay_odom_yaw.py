"""Replay a recorded truth.csv through EncoderOdometry: raw IMU yaw vs yaw_at.

CLI (no ROS needed):
    python3 -m tools.sim_eval.replay_odom_yaw <run_dir>

The run dir holds truth.csv as written by record_truth.py
(sec,nanosec,x,y,yaw). From the truth, the firmware line stream is
synthesized per control cycle: one ENC line (the period-average wheel
rpm) and one IMU line (yaw and gz at the cycle end), fed ENC first --
the order the Pico and the virtual Pico send them and base_driver
processes them in. Two configurations of EncoderOdometry are compared:

  raw       extrapolate_sec=0: theta takes the last IMU sample as is.
            This is the behaviour before ImuState.yaw_at: the ENC line
            of a cycle is paired with the previous cycle's yaw, so
            while turning theta lags the truth by omega * period.
  advanced  extrapolate_sec=IMU_YAW_EXTRAPOLATE_SEC: the sample is
            advanced by gz over its age before theta takes it.

The geometry and firmware constants are the params_sim.yaml values of
the recorded runs. Theta is sampled after each ENC line and compared
with the truth yaw at that cycle end; the implied lag is the least
squares slope of yaw error against yaw rate over the turning cycles
(|omega| > 0.2 rad/s).
"""

from __future__ import annotations

import bisect
import csv
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]
                       / 'ros2_ws' / 'src' / 'ddr_base_driver'))

from ddr_base_driver.odometry import (  # noqa: E402
    IMU_YAW_EXTRAPOLATE_SEC, EncoderOdometry, EncoderParams, ImuState)

PERIOD = 0.1               # firmware control period (encoder_period_sec)
WHEEL_SEPARATION = 0.12873  # params_sim.yaml
WHEEL_RADIUS = 0.0335915      # params_sim.yaml
FIRMWARE_SLITS = 24        # params_sim.yaml
TRUE_PULSES = 20           # params_sim.yaml encoder_slits


def load_truth(path):
    """(t, x, y, yaw) lists from a truth.csv; yaw is unwrapped."""
    t, x, y, yaw = [], [], [], []
    with open(path) as f:
        for row in csv.DictReader(f):
            t.append(int(row['sec']) + int(row['nanosec']) / 1e9)
            x.append(float(row['x']))
            y.append(float(row['y']))
            yaw.append(float(row['yaw']))
    for i in range(1, len(yaw)):
        d = yaw[i] - yaw[i - 1]
        while d > math.pi:
            yaw[i] -= 2 * math.pi
            d -= 2 * math.pi
        while d < -math.pi:
            yaw[i] += 2 * math.pi
            d += 2 * math.pi
    return t, x, y, yaw


def _interp(ts, vs, t):
    if t <= ts[0]:
        return vs[0]
    if t >= ts[-1]:
        return vs[-1]
    i = bisect.bisect_left(ts, t)
    if ts[i] == t:
        return vs[i]
    a = (t - ts[i - 1]) / (ts[i] - ts[i - 1])
    return vs[i - 1] + a * (vs[i] - vs[i - 1])


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def synthesize(t, x, y, yaw):
    """One cycle dict per control period on a grid anchored at t[0].

    rpm values are the unsigned magnitudes the firmware reports (the
    direction comes from the last command, kept in sign_l / sign_r).
    """
    w = [0.0] * len(t)
    for i in range(len(t)):
        a = max(0, i - 1)
        b = min(len(t) - 1, i + 1)
        w[i] = (yaw[b] - yaw[a]) / (t[b] - t[a])
    scale = (FIRMWARE_SLITS / TRUE_PULSES) * 2.0 * math.pi / 60.0 * WHEEL_RADIUS
    cycles = []
    k = 1
    while t[0] + k * PERIOD <= t[-1]:
        tk = t[0] + k * PERIOD
        tp = tk - PERIOD
        dyaw = _interp(t, yaw, tk) - _interp(t, yaw, tp)
        dx = _interp(t, x, tk) - _interp(t, x, tp)
        dy = _interp(t, y, tk) - _interp(t, y, tp)
        heading = _interp(t, yaw, (tk + tp) / 2.0)
        ds = dx * math.cos(heading) + dy * math.sin(heading)
        v_r = (ds + dyaw * WHEEL_SEPARATION / 2.0) / PERIOD
        v_l = (ds - dyaw * WHEEL_SEPARATION / 2.0) / PERIOD
        cycles.append({
            't_end': tk,
            'rpm_l': abs(v_l / scale), 'rpm_r': abs(v_r / scale),
            'sign_l': -1 if v_l < -1e-9 else (1 if v_l > 1e-9 else 0),
            'sign_r': -1 if v_r < -1e-9 else (1 if v_r > 1e-9 else 0),
            'yaw_deg': math.degrees(_interp(t, yaw, tk)) % 360.0,
            'gz_deg': math.degrees(_interp(t, w, tk)),
            'omega': dyaw / PERIOD,
            'x': _interp(t, x, tk), 'y': _interp(t, y, tk),
            'yaw': _interp(t, yaw, tk),
        })
        k += 1
    return {'t0': t[0], 'yaw0_deg': math.degrees(yaw[0]) % 360.0,
            'gz0_deg': math.degrees(w[0]), 'cycles': cycles}


def run_replay(stream, extrapolate_sec):
    """Feed the stream ENC-first; return (omega, yaw_err, pos_err) rows."""
    params = EncoderParams(wheel_radius=WHEEL_RADIUS,
                           wheel_separation=WHEEL_SEPARATION,
                           encoder_slits=TRUE_PULSES,
                           firmware_encoder_slits=FIRMWARE_SLITS,
                           encoder_period_sec=PERIOD)
    imu = ImuState(extrapolate_sec=extrapolate_sec)
    odom = EncoderOdometry(params, yaw_source='imu', imu=imu)
    odom.update_imu(stream['yaw0_deg'], stream['gz0_deg'], stream['t0'])
    rows = []
    for c in stream['cycles']:
        odom.set_command(c['sign_l'] * 255, c['sign_r'] * 255)
        odom.update_enc(c['rpm_l'], c['rpm_r'], c['t_end'])
        odom.update_imu(c['yaw_deg'], c['gz_deg'], c['t_end'])
        rows.append((c['omega'], _wrap(odom.theta - c['yaw']),
                     math.hypot(odom.x - c['x'], odom.y - c['y'])))
    return rows


def summarize(rows):
    """Turning-cycle yaw errors and the position error over all cycles."""
    turn = [(om, e) for om, e, _ in rows if abs(om) > 0.2]
    rms = math.degrees(math.sqrt(sum(e * e for _, e in turn) / len(turn)))
    mean_abs = math.degrees(sum(abs(e) for _, e in turn) / len(turn))
    lag = -sum(om * e for om, e in turn) / sum(om * om for om, _ in turn)
    pos_rms = math.sqrt(sum(p * p for _, _, p in rows) / len(rows))
    return {'turning': len(turn), 'yaw_rms_deg': rms,
            'yaw_mean_abs_deg': mean_abs, 'implied_lag_ms': lag * 1000.0,
            'pos_rms_mm': pos_rms * 1000.0}


def main(argv):
    if len(argv) != 2:
        print(__doc__.splitlines()[0], file=sys.stderr)
        print('usage: replay_odom_yaw.py <run_dir>', file=sys.stderr)
        return 2
    stream = synthesize(*load_truth(Path(argv[1]) / 'truth.csv'))
    print(f"cycles: {len(stream['cycles'])}")
    for name, cap in (('raw', 0.0), ('advanced', IMU_YAW_EXTRAPOLATE_SEC)):
        s = summarize(run_replay(stream, cap))
        print(f"{name}: turning n={s['turning']}, "
              f"yaw RMS={s['yaw_rms_deg']:.3f} deg, "
              f"mean|err|={s['yaw_mean_abs_deg']:.3f} deg, "
              f"implied lag={s['implied_lag_ms']:+.0f} ms, "
              f"pos RMS={s['pos_rms_mm']:.1f} mm")
    return 0


if __name__ == '__main__':
    raise SystemExit(main(sys.argv))
