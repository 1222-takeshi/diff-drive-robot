# mock_pico

TCP stand-in for the Pico firmware. It answers `VEL l r` with `ENC` and `IMU` lines and keeps a true pose in virtual time (one control period per cycle).

## Run

```
python3 tools/mock_pico/mock_pico.py --params tools/mock_pico/mock_params.yaml --log-dir $RUN/mock
```

Recommended log directory: `~/workspace/robots-unity-sim/eval/<run_id>/mock/`. Without `--log-dir` nothing is written. Ctrl-C prints the final true pose on stdout.

## Options

| Option | Default | Meaning |
|---|---|---|
| `--host` / `--port` | 0.0.0.0 / 9000 | listen address |
| `--wheel-radius` / `--wheel-separation` | 0.0335915 / 0.12873 | r_true, b_true [m] |
| `--true-encoder-slits` | 20 | P_true slits |
| `--true-encoder-gear-ratio` | 1.0 | gear ratio |
| `--encoder-edges-per-slit` | 1 | edges per slit |
| `--firmware-encoder-slits` | 24 | F |
| `--target-rpm-max-fw` | 50.0 | rpm at VEL 255 |
| `--ramp-rpm-per-step` | 5.0 | ramp step [rpm] |
| `--ctrl-period` | 0.1 | control period [s] |
| `--watchdog-sec` | 0.3 | VEL timeout [s] |
| `--imu-yaw-offset` | 0.0 | initial IMU yaw [deg] |
| `--quantize`, `--signed-enc`, `--fw-stop-dir` | off | ENC variants, DQ-23 |
| `--log-dir DIR` | none | write the CSV logs below |
| `--params FILE` | none | read option values from YAML |

## Logs

- `proto.csv`: `t_mono, dir, line` (`dir` is `rx` or `tx`; rx lines are cut at 63 characters; tx lines are logged only once fully sent to the client)
- `events.csv`: `t_mono, event, detail` (`connect`, `disconnect`, `watchdog`, `invalid_line`)
- `truth.csv` (50 Hz): `t_mono, t_virt, x, y, yaw_unwrapped, omega_l, omega_r, rampL, rampR`.
  `t_virt` grows by `ctrl_period` per control cycle, so about five rows share one value. `rampL`/`rampR` are rpm.

A write error prints one warning on stderr and stops logging; the mock keeps running.

## YAML

`mock_params.yaml` lists every key with its default. Priority: CLI > YAML > default. The startup line shows where each value came from (`default`, `yaml`, `cli`). PyYAML is optional: without it `--params` prints a warning and only the CLI and defaults are used. An unknown key, a value of the wrong type, and a non-finite or out-of-range number (`.nan`, `.inf`, a huge integer) exit with code 2 and an error message (no traceback).

## Tests

```
python3 -m unittest discover -s tools/mock_pico/tests -t . -v
```

Standard library only, Python 3.9 or later. The tests inject time and need no real-time waiting except the loopback tests.
