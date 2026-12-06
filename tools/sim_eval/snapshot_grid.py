"""Snapshot the saved synthetic grid into a run directory (Issue #258).

The synthetic grid node saves its map as map_server files
(<map_name>.pgm and <map_name>.yaml) in its output directory
(default /tmp/synthetic_grid). eval_mapping.py judges a mapping run
against the saved PGM, but run_mapping.sh used to copy only the
sonar placement record into the run directory, so the PGM had to be
fetched from the grid node's output directory -- which the next run
overwrites. run_mapping.sh now calls this module after the drive
phase, so the grid that belongs to the run stays in the run
directory and the evaluation's inputs are complete there.

Best effort, like the other run-record processing (Issues #249 and
#250): a missing grid file is not an error (the node may not have
saved one), and a copy failure is reported on stderr with exit code
2 so the run script can warn without failing the run. Nothing here
changes how eval_mapping reads the PGM; passing the copied file to
--grid works exactly as passing the original.
"""

import argparse
import shutil
import sys
from pathlib import Path

DEFAULT_GRID_DIR = "/tmp/synthetic_grid"
DEFAULT_MAP_NAME = "synthetic_grid"
GRID_EXTENSIONS = (".pgm", ".yaml")


def snapshot_grid(grid_dir, run_dir, map_name=DEFAULT_MAP_NAME):
    """Copy the saved grid files into run_dir; return copied names.

    Only files that exist in grid_dir are copied; a missing file is
    skipped silently (its absence is information for the caller, not
    an error). Raises OSError when a copy itself fails.
    """
    grid_dir = Path(grid_dir)
    run_dir = Path(run_dir)
    copied = []
    for ext in GRID_EXTENSIONS:
        src = grid_dir / (map_name + ext)
        if not src.is_file():
            continue
        shutil.copyfile(src, run_dir / src.name)
        copied.append(src.name)
    return copied


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Copy the saved synthetic grid files (PGM + YAML) "
                    "into a run directory.")
    parser.add_argument("run_dir", help="run directory to snapshot into")
    parser.add_argument("--grid-dir", default=DEFAULT_GRID_DIR,
                        help="grid node output directory "
                             f"(default {DEFAULT_GRID_DIR})")
    parser.add_argument("--map-name", default=DEFAULT_MAP_NAME,
                        help="saved map name "
                             f"(default {DEFAULT_MAP_NAME})")
    args = parser.parse_args(argv)
    try:
        copied = snapshot_grid(args.grid_dir, args.run_dir, args.map_name)
    except OSError as e:
        print(f"snapshot_grid: {e}", file=sys.stderr)
        return 2
    if copied:
        print("synthetic grid snapshot: " + ", ".join(copied))
    else:
        print("synthetic grid snapshot: no saved grid files found in "
              f"{args.grid_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
