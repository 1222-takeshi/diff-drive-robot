"""Extract #126 evidence from one MN1 session before D, without fitting RPM."""
import argparse
import json
import math
from pathlib import Path
from statistics import median


def require(condition, key):
    if not condition:
        raise ValueError(f"missing or invalid: {key}")


def number(value):
    return type(value) in (int, float) and 0 <= value < math.inf


def check(folder):
    state = json.loads((folder / "state.json").read_text(encoding="utf-8"))
    require(isinstance(state, dict) and type(state.get("mock")) is bool, "state.json mock")
    items = state.get("items")
    require(isinstance(items, dict), "state.json items")

    def get(key, kind=dict):
        item = items.get(key)
        require(isinstance(item, dict) and "missing" not in item, key)
        value = item.get("value")
        require(isinstance(value, kind) and (kind != str or value.strip()), key)
        return value

    def reading(key, setting, expected):
        row = get(key)
        require(number(row.get(setting)) and row[setting] == expected, f"{key} {setting}")
        require(type(row.get("CC")) is bool, f"{key} CC")
        for field in ("電圧 V", "電流 A"):
            require(number(row.get(field)), f"{key} {field}")
        return row

    result = {"mock": state["mock"], "cells": get("A.cells", str),
              "board": get("A.board", str)}
    for index, wheel in enumerate(("left", "right")):
        a, b, c = (f"{part}.{wheel}" for part in "ABC")
        name = get(a + ".photo").get("media")
        require(isinstance(name, str) and Path(name).name == name and "\0" not in name,
                a + ".photo")
        photo = folder / name
        require(name not in {"state.json", "record.md", "missing.md", "serial.log",
                             "summary.csv", "voltage_sweep.csv", "stall_current.csv",
                             "step_response.csv"} and not photo.is_symlink()
                and photo.is_file() and photo.stat().st_size, a + ".photo")

        slits = get(a + ".slits")
        counts = slits.get("各回")
        require(isinstance(counts, list) and len(counts) in (2, 3)
                and all(type(n) is int and n > 0 for n in counts), a + ".slits")
        require(len(counts) == (2 if counts[0] == counts[1] else 3), a + ".slits")
        common = next((n for n in counts if counts.count(n) >= 2), None)
        require("目視代表値" in slits and slits["目視代表値"] == common
                and (common is not None or slits.get("不足")), a + ".slits")
        pulses = []
        stats = get(b + ".stats")
        for trial in range(1, 4):
            key = f"{b}.{trial}"
            pair = get(key, list)
            require(len(pair) == 2 and all(type(n) is int for n in pair)
                    and pair[index] > 0 and pair[1 - index] == 0, key)
            pulses.append(pair[index])
            require(isinstance(stats.get("各回"), list)
                    and stats["各回"][:trial] == pulses, key + " / " + b + ".stats")
        require(stats["各回"] == pulses and stats.get("代表値（中央値）") == median(pulses),
                b + ".stats")

        sweep = reading(c + ".sweep.48", "設定 V", 4.8)
        require(sweep.get("回転") is True and not sweep["CC"], c + ".sweep.48 no-load")
        stall = []
        # Follow the kit's conditional sequence, retaining unresolved CC readings.
        for limit in (0.3, 0.5, 0.8, 1.0):
            row = reading(f"{c}.stall.{limit}", "制限 A", limit)
            stall.append(row)
            if not row["CC"]:
                break
        keys = {k for k in items if k.startswith(c + ".stall.")}
        require(len(keys) == len(stall), c + ".stall unexpected rows")
        get(c + ".done", str)
        result[wheel] = {
            "mark": get(a + ".mark", str), "photo": name, "slits": slits,
            "pulses": pulses, "median": median(pulses), "sweep_48": sweep,
            "no_load_current_a": sweep["電流 A"], "stall": stall,
        }
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    try:
        print(json.dumps(check(args.folder), ensure_ascii=False, indent=2, allow_nan=False))
    except (ValueError, OSError) as error:
        parser.error(str(error))
