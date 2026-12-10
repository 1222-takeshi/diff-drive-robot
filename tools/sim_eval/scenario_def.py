"""Load and validate scenario YAML and detect dynamic features (Issues #294/#295).

CLI: python3 -m tools.sim_eval.scenario_def --is-dynamic <scenario.yaml>
exits 0 when the scenario declares dynamic features, 1 when it
declares none and 2 on usage or input errors (Issue #329, so
run_mapping.sh can key the dynamic recording on the declaration
instead of the scenario name). --arrival-mode <scenario.yaml>
validates the declaration and prints scored (a registered
``arrival`` block), probe (an unscored ``arrival_probe`` block)
or none, exiting 2 on usage or input errors (Issue #331).
"""

import math
import sys


def load(path):
    """Read a scenario mapping or raise ValueError with the source path."""
    import yaml

    try:
        with open(path, encoding="utf-8") as source:
            doc = yaml.safe_load(source)
    except (OSError, yaml.YAMLError, ValueError, KeyError, AttributeError,
            OverflowError) as exc:
        raise ValueError(f"{path}: cannot load scenario YAML: {exc}") from exc
    if not isinstance(doc, dict):
        raise ValueError(f"{path}: scenario YAML must contain a mapping")
    return doc


def _number(value):
    return type(value) is int or (type(value) is float and math.isfinite(value))


def _positive(value):
    return _number(value) and value > 0


def _nonnegative(value):
    return _number(value) and value >= 0


def _coordinates(value, count=2):
    return (isinstance(value, list) and len(value) == count
            and all(_number(item) for item in value))


def _name(value):
    return isinstance(value, str) and bool(value.strip())


def _entries(doc, key, errors):
    entries = doc.get(key, [])
    if not isinstance(entries, list):
        errors.append(f"{key}: expected a list")
        return
    for index, entry in enumerate(entries):
        path = f"{key}[{index}]"
        if isinstance(entry, dict):
            yield path, entry
        else:
            errors.append(f"{path}: expected a mapping")


def _register(entry, path, names, errors):
    name = entry.get("name")
    if not _name(name):
        errors.append(f"{path}.name: expected a non-empty string")
    elif name in names:
        errors.append(f"{path}.name: duplicate name {name!r}")
    else:
        names[name] = entry


def _check(entry, path, key, predicate, expected, errors, *, optional=False):
    if optional and key not in entry:
        return
    if not predicate(entry.get(key)):
        errors.append(f"{path}.{key}: expected {expected}")


def _trigger(trigger, path, errors):
    kind = trigger.get("type") if isinstance(trigger, dict) else None
    if kind == "time":
        _check(trigger, path, "at", _nonnegative, "a nonnegative number", errors)
    elif kind == "ego_within":
        _check(trigger, path, "center", _coordinates, "[x, y]", errors)
        _check(trigger, path, "radius", _positive, "a positive number", errors)
    else:
        errors.append(f"{path}.type: expected time or ego_within")


def _shape(entry, path, errors):
    _check(entry, path, "kind", _name, "a non-empty string", errors)
    _check(entry, path, "size", _coordinates, "two numbers", errors)
    _check(entry, path, "height", _number, "a number", errors)


def _actor(actor, path, errors):
    _shape(actor, path, errors)
    _check(actor, path, "speed", _positive, "a positive number", errors, optional=True)
    _check(actor, path, "mode", lambda mode: mode in ("once", "loop", "pingpong"),
           "once, loop or pingpong", errors, optional=True)
    _check(actor, path, "initial_yaw", _number, "a number", errors, optional=True)
    _check(actor, path, "face_motion", lambda value: isinstance(value, bool),
           "a boolean", errors, optional=True)
    if "start" in actor:
        start = actor["start"]
        kind = start.get("type") if isinstance(start, dict) else None
        if kind not in ("at_start", "triggered", "hidden"):
            errors.append(f"{path}.start.type: expected at_start, triggered or hidden")
        elif kind == "triggered":
            _trigger(start.get("trigger"), f"{path}.start.trigger", errors)

    waypoints = actor.get("waypoints")
    if not isinstance(waypoints, list) or not waypoints:
        errors.append(f"{path}.waypoints: expected a non-empty list")
        return
    for index, waypoint in enumerate(waypoints):
        point_path = f"{path}.waypoints[{index}]"
        if isinstance(waypoint, dict):
            _check(waypoint, point_path, "at", _coordinates, "[x, y]", errors)
            _check(waypoint, point_path, "speed", _positive, "a positive number",
                   errors, optional=True)
            _check(waypoint, point_path, "dwell", _nonnegative, "a nonnegative number",
                   errors, optional=True)
            speed = waypoint.get("speed", actor.get("speed"))
        else:
            if not _coordinates(waypoint):
                errors.append(f"{point_path}: expected [x, y] or a mapping")
            speed = actor.get("speed")
        if index > 0 and not _positive(speed):
            errors.append(f"{point_path}: incoming segment requires a positive speed")


def _event(event, path, names, doors, errors):
    _trigger(event.get("trigger"), f"{path}.trigger", errors)
    _check(event, path, "repeat_every", _positive, "a positive number",
           errors, optional=True)
    actions = event.get("actions")
    if not isinstance(actions, list) or not actions:
        errors.append(f"{path}.actions: expected a non-empty list")
        return
    for index, action in enumerate(actions):
        action_path = f"{path}.actions[{index}]"
        kind = action.get("type") if isinstance(action, dict) else None
        if kind in ("show", "hide"):
            _check(action, action_path, "target", lambda name: _name(name) and name in names,
                   "the name of an existing object or actor", errors)
        elif kind == "set_door":
            doorway = action.get("doorway")
            if not _name(doorway) or doorway not in doors or "panel" not in doors[doorway]:
                errors.append(f"{action_path}.doorway: expected a doorway with a panel")
            _check(action, action_path, "open", lambda value: isinstance(value, bool),
                   "a boolean", errors)
        elif kind == "set_environment":
            if "key" not in action:
                errors.append(f"{action_path}.key: required")
        else:
            errors.append(f"{action_path}.type: expected show, hide, set_door or set_environment")


def _arrival_probe(doc, errors):
    if "arrival" in doc and "arrival_probe" in doc:
        errors.append("arrival_probe: mutually exclusive with arrival")
    if "arrival_probe" not in doc:
        return
    probe = doc["arrival_probe"]
    if not isinstance(probe, dict):
        errors.append("arrival_probe: expected a mapping")
        return
    goals = probe.get("goals")
    if not isinstance(goals, list) or not goals:
        errors.append("arrival_probe.goals: expected a non-empty list")
        return
    for index, goal in enumerate(goals):
        path = f"arrival_probe.goals[{index}]"
        if not isinstance(goal, dict):
            errors.append(f"{path}: expected a mapping")
            continue
        _check(goal, path, "name", _name, "a non-empty string", errors)
        for key in ("x", "y", "yaw"):
            _check(goal, path, key, _number, "a number", errors)


def validate(doc):
    """Return all declaration errors found in a scenario mapping."""
    if not isinstance(doc, dict):
        return ["scenario YAML must contain a mapping"]
    errors = []
    _check(doc, "document", "scenario", _name, "a non-empty string", errors)

    names = {}
    for path, obj in _entries(doc, "objects", errors):
        _register(obj, path, names, errors)
        _shape(obj, path, errors)
        _check(obj, path, "center", _coordinates, "[x, y]", errors)
        _check(obj, path, "initially_hidden", lambda value: isinstance(value, bool),
               "a boolean", errors, optional=True)

    actors = {}
    for path, actor in _entries(doc, "actors", errors):
        _register(actor, path, names, errors)
        if _name(actor.get("name")):
            actors[actor["name"]] = actor
        _actor(actor, path, errors)

    doors = {}
    for path, door in _entries(doc, "doorways", errors):
        _register(door, path, doors, errors)
        _check(door, path, "rect", lambda rect: _coordinates(rect, 4),
               "four numbers", errors)
        if "panel" in door:
            panel = door["panel"]
            if not _name(panel) or panel not in actors:
                errors.append(f"{path}.panel: expected the name of an existing actor")
            else:
                waypoints = actors[panel].get("waypoints")
                if not isinstance(waypoints, list) or len(waypoints) != 2:
                    errors.append(f"{path}.panel: actor must have exactly two waypoints")

    events = {}
    for path, event in _entries(doc, "events", errors):
        _register(event, path, events, errors)
        _event(event, path, names, doors, errors)

    faults = {}
    for path, fault in _entries(doc, "faults", errors):
        _register(fault, path, faults, errors)
        for key in ("target", "kind"):
            if key not in fault:
                errors.append(f"{path}.{key}: required")
        _trigger(fault.get("trigger"), f"{path}.trigger", errors)
    _check(doc, "document", "environment", lambda value: isinstance(value, dict),
           "a mapping", errors, optional=True)
    _arrival_probe(doc, errors)
    return errors


def _mappings(doc, key):
    entries = doc.get(key)
    if isinstance(entries, list):
        yield from (entry for entry in entries if isinstance(entry, dict))


def _event_actions(doc):
    for event in _mappings(doc, "events"):
        actions = event.get("actions")
        if isinstance(actions, list):
            yield from (action for action in actions if isinstance(action, dict))


def dynamic_features(doc):
    """Return the dynamic features declared by a scenario mapping."""
    features = {key for key in ("events", "faults", "environment") if doc.get(key)}
    if any(action.get("type") == "set_environment" for action in _event_actions(doc)):
        features.add("environment")
    actors = doc.get("actors")
    if isinstance(actors, list) and actors:
        features.add("actors")
    if any("panel" in door for door in _mappings(doc, "doorways")):
        features.add("door_panels")
    actor_starts = (actor.get("start") for actor in _mappings(doc, "actors"))
    if (any(obj.get("initially_hidden") is True for obj in _mappings(doc, "objects"))
            or any(isinstance(start, dict) and start.get("type") == "hidden"
                   for start in actor_starts)):
        features.add("hidden_objects")
    return features


def unsupported_features(doc):
    """Return declared features the player cannot yet interpret."""
    return dynamic_features(doc) & {"faults", "environment"}


def is_dynamic(doc):
    return bool(dynamic_features(doc))


def arrival_mode(doc):
    """Return scored, probe or none for a scenario declaration.

    A registered ``arrival`` block is scored by verify_arrival.py;
    an ``arrival_probe`` block is only observed, with no criteria.
    Declaring both is a validation error, so it is refused here
    rather than silently preferring one of them.
    """
    if "arrival" in doc and "arrival_probe" in doc:
        raise ValueError("arrival_probe: mutually exclusive with arrival")
    if "arrival" in doc:
        return "scored"
    if "arrival_probe" in doc:
        return "probe"
    return "none"


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if len(argv) != 2 or argv[0] not in ("--is-dynamic", "--arrival-mode"):
        print("usage: scenario_def.py --is-dynamic|--arrival-mode "
              "<scenario.yaml>", file=sys.stderr)
        return 2
    try:
        doc = load(argv[1])
    except ValueError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    if argv[0] == "--is-dynamic":
        return 0 if is_dynamic(doc) else 1
    errors = validate(doc)
    if errors:
        print(f"error: {argv[1]}: " + "; ".join(errors), file=sys.stderr)
        return 2
    print(arrival_mode(doc))
    return 0


if __name__ == "__main__":
    sys.exit(main())
