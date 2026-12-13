# measurement

Tools that turn the real-robot bench measurement
(docs/measurement-checklist.md) into motor-model parameters for the
individual profile. The analysis is pure Python (stdlib only, no ROS),
so it can be unit-tested anywhere; the overall flow and the parameter
mapping live in docs/measurement-analysis.md, and the human-readable
record that feeds these CSVs is docs/measurement-record-template.md.

## analyze_motor.py

Reads one measurement session directory and estimates, per wheel:

- **gain** — from the voltage sweep. The steady speeds at equal applied
  voltage differ by the fit slopes of `rpm = slope * (V - dead)`, so the
  gain is `slope / mean(slope_left, slope_right)` (mean of the two
  gains is 1). A cross-check from the per-voltage rpm ratios is
  reported too.
- **deadband_rad_per_s** — from the rotation-start voltage. Convention:
  a command is a fraction of the full-scale point (the fitted steady
  speed at the top sweep voltage, 4.8 V by default), so the smallest
  command that moves the wheel is
  `omega_full * start_voltage / full_voltage`. The sweep fit's
  x-intercept (dead voltage) is the cross-check and the fallback when
  no start voltage was recorded.
- **time_constant_s** — from the step response. Each trial is fitted
  with `rpm(t) = steady * (1 - exp(-(t - t0) / tau))` (grid search on
  the SSE); the reported value is the median over trials, with the
  63.2% crossing time kept per trial as a cross-check.

It also summarizes the values Issue #126 needs: the no-load current
(OQ-03, the current of the sweep row at the top voltage), the stall
current at 3.0 V (OQ-04), and the L9110S judgement (OQ-09: stall
current against the 800 mA per-channel limit — `ok`, `exceeds`, or
`indeterminate` when the bench series never reached 3.0 V and the
largest tried current is still below the limit).

### Run

```
python3 -m tools.measurement.analyze_motor SESSION_DIR \
    [--out report.json] [--profile-out profile-snippet.yaml]
```

`--profile-out` writes the `wheels.<side>.motor` block in the
individual-profile structure (the same keys as
`profiles/diffdrive/default.yaml` in the robots-unity-sim repo), ready
to paste once the calibration issues (#69-#72) decide the application.

### Session directory

Copy `templates/` and fill the four CSVs (UTF-8, header row required):

- `voltage_sweep.csv` — `wheel,voltage_v,current_a,rotations_10s,rpm,note`.
  One row per checklist sweep step. Fill `rotations_10s` (the raw
  count) and leave `rpm` empty, or fill `rpm` directly when the count
  came from a video; the count wins only when `rpm` is empty, as
  `rpm = rotations_10s * 6`.
- `stall_current.csv` — `wheel,limit_a,voltage_v,current_a,note`.
  One row per current-limit step of the checklist stall test;
  `voltage_v` / `current_a` are the supply display values.
- `step_response.csv` — `wheel,trial,t_s,rpm,note`. The speed series
  read from the slow-motion video, one row per sample. A practical way
  to build it: note the times at which the wheel marker passes a fixed
  reference, then use the interval rpm (1 / interval) at the interval
  midpoints. `trial` groups the repetitions of one wheel.
- `summary.csv` — `key,value,unit,note`. Currently read keys:
  `start_voltage_left_v`, `start_voltage_right_v`.

Rows that lack the numbers an analysis needs are skipped and counted
in the report (`skipped_rows`), never silently treated as zero.

### Tests

```
python3 -m unittest discover -s tools/measurement -t . -v
```

The tests synthesize a bench session from known plant parameters
(slope, dead voltage, time constant, stall current) and check that the
estimators recover them.

### MN1 intake before block D (#126)

Run `python3 -m tools.measurement.check_mn1 SESSION_DIR` on one kit export.
It reads the #126 subset of `state.json` and checks motor photo files.
JSON preserves the mock flag, markings, visual counts, diagnostic pulses,
4.8 V setting and displayed readings, stall sequence including CC, board
and cells. Missing or invalid required entries produce a nonzero exit.
Review `missing.md` for other omissions and inspect the actual media.
Rating, driver suitability and power selection remain separate decisions.
Use the CSV analysis above for fitting after reading step times from video.
