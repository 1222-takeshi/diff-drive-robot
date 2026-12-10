"""Sweep parameters: names, base files, variants, grids (Issue #293).

Stage-3 design 2 (docs/psim-lsim-stage3-design.md): a parameter
sweep is a special form of a suite. The grid is declared as part
of the suite directive (no separate format); each grid point
becomes one session whose parameters are substituted by the
suite runner, outside the session, without rewriting the
contents of the version under test (target.commit). The
inventory of what can be swept is
docs/psim-lsim-sweep-parameter-inventory.md (Issue #292): the
individual profile's physical values are all applied on the
player side, and the four sim parameter files have launch-side
``params_file`` inlets; what was missing was the session-side
supply, which this split item adds.

A sweep parameter is named ``<kind>.<key>``:

- ``profile.<dotted path>``: a value of the individual profile
  (robots-unity-sim ``profiles/diffdrive/default.yaml``). The
  path walks the YAML under the ``/**`` node's
  ``ros__parameters`` (e.g. ``profile.vehicle.wheel_diameter_m``,
  ``profile.wheels.left.motor.gain``).
- ``base_driver.<key>``, ``rtabmap.<key>``,
  ``synthetic_grid.<key>``, ``go_to_goal.<key>``: a flat
  ``ros__parameters`` key of the matching sim parameter file of
  the version under test (e.g. ``go_to_goal.max_linear_speed``,
  ``rtabmap.Rtabmap/DetectionRate`` -- the key itself may
  contain ``/`` but no further dots are split off).

A variant file is a full copy of the base file with the point's
values applied; a name whose key does not exist in the base file
is refused, so a typo cannot silently sweep nothing. The base
files are read at the directive's own commits (``git show``), so
the variant always derives from the version that will run, never
from a checkout's working tree. The grid's values themselves are
yardsticks: they are fixed per execution by a pre-registration
on the issue, and this module holds no values of its own.
"""

import copy
import itertools
import subprocess
from pathlib import Path

PROFILE_KIND = "profile"
PARAMS_KINDS = ("base_driver", "rtabmap", "synthetic_grid",
                "go_to_goal")
KINDS = (PROFILE_KIND,) + PARAMS_KINDS

PROFILE_REPO_PATH = "profiles/diffdrive/default.yaml"
PARAMS_REPO_PATHS = {
    "base_driver": "ros2_ws/src/ddr_base_driver/config/params_sim.yaml",
    "rtabmap": "ros2_ws/src/ddr_navigation/config/"
               "rtabmap_params_sim.yaml",
    "synthetic_grid": "ros2_ws/src/ddr_navigation/config/"
                      "synthetic_grid_params_sim.yaml",
    "go_to_goal": "ros2_ws/src/ddr_navigation/config/"
                  "go_to_goal_params_sim.yaml",
}
PROFILE_NODE = "/**"


class SweepError(ValueError):
    """A sweep declaration or parameter is invalid."""


def parse_parameter(name):
    """Split a sweep parameter name into (kind, key).

    The key is a tuple of path segments for the profile kind and
    the flat parameter key (a string) for the parameter-file
    kinds. Raises SweepError for an unknown kind or a malformed
    name.
    """
    if not isinstance(name, str) or "." not in name:
        raise SweepError(
            f"sweep parameter {name!r}: expected '<kind>.<key>' "
            f"with kind one of {list(KINDS)}")
    kind, _, rest = name.partition(".")
    if kind not in KINDS:
        raise SweepError(
            f"sweep parameter {name!r}: unknown kind {kind!r} "
            f"(known: {list(KINDS)})")
    if not rest:
        raise SweepError(f"sweep parameter {name!r}: empty key")
    if kind == PROFILE_KIND:
        segments = tuple(rest.split("."))
        if any(not segment for segment in segments):
            raise SweepError(
                f"sweep parameter {name!r}: empty path segment")
        return kind, segments
    return kind, rest


def _validate_value(name, value):
    if isinstance(value, bool) or isinstance(value, (int, float, str)):
        return value
    raise SweepError(
        f"sweep parameter {name!r}: value {value!r} is not a "
        "scalar (int, float, str or bool)")


def expand_points(sweep):
    """The grid points of a sweep block, in declaration order.

    `sweep` is the suite directive's ``sweep`` mapping:
    ``parameters`` maps parameter names to the list of their
    values (the grid is the Cartesian product, in declaration
    order) and ``combinations`` lists explicit assignments
    (mappings of parameter name to one value) appended after the
    product points. Returns [{"point": "g1", "parameters":
    {name: value, ...}}, ...]; every point names at least one
    parameter. Raises SweepError for a malformed block.
    """
    if not isinstance(sweep, dict):
        raise SweepError("sweep: must be a mapping with "
                         "parameters and/or combinations")
    unknown = [key for key in sweep
               if key not in ("id", "parameters", "combinations")]
    if unknown:
        raise SweepError(f"sweep: unknown item(s) {unknown} "
                         "(known: id, parameters, combinations)")
    points = []
    parameters = sweep.get("parameters")
    if parameters is not None:
        if not isinstance(parameters, dict) or not parameters:
            raise SweepError(
                "sweep.parameters: a non-empty mapping of "
                "parameter name to a list of values")
        names = []
        columns = []
        for name, values in parameters.items():
            parse_parameter(name)
            if not isinstance(values, list) or not values:
                raise SweepError(
                    f"sweep.parameters.{name}: a non-empty list "
                    "of values")
            names.append(name)
            columns.append([_validate_value(name, value)
                            for value in values])
        for combo in itertools.product(*columns):
            points.append(dict(zip(names, combo)))
    combinations = sweep.get("combinations")
    if combinations is not None:
        if not isinstance(combinations, list) or not combinations:
            raise SweepError(
                "sweep.combinations: a non-empty list of "
                "assignments (parameter name to value)")
        for index, combo in enumerate(combinations):
            if not isinstance(combo, dict) or not combo:
                raise SweepError(
                    f"sweep.combinations[{index}]: a non-empty "
                    "mapping of parameter name to value")
            point = {}
            for name, value in combo.items():
                parse_parameter(name)
                point[name] = _validate_value(name, value)
            points.append(point)
    if not points:
        raise SweepError(
            "sweep: declares no grid points (parameters and "
            "combinations are both absent)")
    return [{"point": f"g{index + 1}", "parameters": point}
            for index, point in enumerate(points)]


def sweep_id_of(sweep, suite_id):
    """The sweep's identifier: the block's id, else the suite's."""
    sweep_id = sweep.get("id") if isinstance(sweep, dict) else None
    if sweep_id is not None:
        if not isinstance(sweep_id, str) or not sweep_id.strip():
            raise SweepError("sweep.id: a non-empty string")
        return sweep_id
    return suite_id


def read_base(kind, target_repo, target_commit, player_repo,
              player_commit, runner=None):
    """The parsed base YAML a variant of `kind` derives from.

    The profile comes from the player repo at the player commit;
    the parameter files come from the target repo at the target
    commit -- in both cases the exact version the session will
    run, read with ``git show`` so no checkout state leaks in.
    """
    runner = runner or _default_runner
    if kind == PROFILE_KIND:
        repo, commit, path = player_repo, player_commit, \
            PROFILE_REPO_PATH
    else:
        repo, commit, path = target_repo, target_commit, \
            PARAMS_REPO_PATHS[kind]
    result = runner(["git", "-C", str(repo), "show",
                     f"{commit}:{path}"])
    if result.returncode != 0:
        raise SweepError(
            f"cannot read the {kind} base file {path} at "
            f"{commit} in {repo}: {result.stderr.strip()}")
    import yaml

    try:
        data = yaml.safe_load(result.stdout)
    except yaml.YAMLError as e:
        raise SweepError(f"{path} at {commit}: invalid YAML: {e}")
    if not isinstance(data, dict):
        raise SweepError(f"{path} at {commit}: expected a mapping")
    return data


def _default_runner(argv):
    return subprocess.run(argv, capture_output=True, text=True)


def _node_parameters(data, kind, source):
    """The ros__parameters mapping of a base file's single node."""
    if len(data) != 1:
        raise SweepError(
            f"{source}: expected exactly one top-level node, "
            f"found {sorted(data)}")
    node = next(iter(data.values()))
    if not isinstance(node, dict) \
            or not isinstance(node.get("ros__parameters"), dict):
        raise SweepError(f"{source}: no ros__parameters mapping")
    return node["ros__parameters"]


def variant_data(kind, base, assignments):
    """A copy of the base YAML with one point's values applied.

    `assignments` maps sweep parameter names of this kind to the
    point's values. Every named key must already exist in the
    base: a sweep changes values, it does not invent parameters,
    and a misspelled name is refused instead of silently
    producing an unswept variant.
    """
    data = copy.deepcopy(base)
    params = _node_parameters(data, kind, f"the {kind} base file")
    for name, value in assignments.items():
        parsed_kind, key = parse_parameter(name)
        if parsed_kind != kind:
            continue
        if kind == PROFILE_KIND:
            target = params
            for segment in key[:-1]:
                if not isinstance(target.get(segment), dict):
                    raise SweepError(
                        f"sweep parameter {name!r}: no mapping at "
                        f"{segment!r} in the profile base file")
                target = target[segment]
            if key[-1] not in target:
                raise SweepError(
                    f"sweep parameter {name!r}: not present in "
                    "the profile base file")
            target[key[-1]] = value
        else:
            if key not in params:
                raise SweepError(
                    f"sweep parameter {name!r}: not present in "
                    f"the {kind} base file")
            params[key] = value
    return data


def kinds_of(point_parameters):
    """The kinds a grid point touches, in canonical order."""
    touched = {parse_parameter(name)[0] for name in point_parameters}
    return [kind for kind in KINDS if kind in touched]


def dump_variant(data, path):
    """Write a variant YAML file; returns the path."""
    import yaml

    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        yaml.safe_dump(data, sort_keys=False, allow_unicode=True),
        encoding="utf-8")
    return path
