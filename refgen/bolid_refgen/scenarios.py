"""The scenario catalogue: which reference runs make up a dataset.

A catalogue is a JSON file with `defaults` and a list of `scenarios`. Any list
of values inside a scenario is a sweep: the scenario expands into one run per
combination of its sweeps (a cartesian product), each with a stable id such
as `step_steer__speed20__amplitude0.04`.
"""

import copy
import hashlib
import itertools
import json

REQUIRED = ("id", "speed", "manoeuvre")
STEERING_MODES = {"path", "hold", "profile"}
LONGITUDINAL_MODES = {"speed", "hold", "pedals"}


class CatalogueError(ValueError):
    pass


def _merge(base, over):
    out = copy.deepcopy(base)
    for k, v in over.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def _sweeps(node, path=()):
    """Yield (path, values) for every list in a nested dict."""
    if isinstance(node, dict):
        for k in node:
            yield from _sweeps(node[k], path + (k,))
    elif isinstance(node, list):
        yield path, node


def _set(node, path, value):
    for k in path[:-1]:
        node = node[k]
    node[path[-1]] = value


def _fmt(v):
    if isinstance(v, float) and v.is_integer():
        v = int(v)
    return str(v)


def expand(scenario):
    """Expand one scenario into its runs (list of dicts with a `run_id`)."""
    sweeps = list(_sweeps(scenario))
    names = [p[-1] for p, _ in sweeps]
    if len(set(names)) != len(names):
        raise CatalogueError(f"{scenario['id']}: two sweeps share the key name {names}")
    runs = []
    for combo in itertools.product(*[vals for _, vals in sweeps]) if sweeps else [()]:
        run = copy.deepcopy(scenario)
        suffix = []
        for (path, _), value in zip(sweeps, combo):
            _set(run, path, value)
            suffix.append(f"{path[-1]}{_fmt(value)}")
        run["scenario"] = scenario["id"]
        run["sweep"] = {p[-1]: v for (p, _), v in zip(sweeps, combo)}
        run["run_id"] = "__".join([scenario["id"]] + suffix)
        runs.append(run)
    return runs


def _check(run):
    rid = run.get("run_id", run.get("id"))
    for key in REQUIRED:
        if key not in run:
            raise CatalogueError(f"{rid}: missing '{key}'")
    m = run["manoeuvre"]
    for key in ("duration", "steering", "longitudinal"):
        if key not in m:
            raise CatalogueError(f"{rid}: manoeuvre is missing '{key}'")
    if m["steering"].get("mode") not in STEERING_MODES:
        raise CatalogueError(f"{rid}: steering mode must be one of {sorted(STEERING_MODES)}")
    if m["longitudinal"].get("mode") not in LONGITUDINAL_MODES:
        raise CatalogueError(f"{rid}: longitudinal mode must be one of {sorted(LONGITUDINAL_MODES)}")
    if run["speed"] < 0:
        raise CatalogueError(f"{rid}: speed must not be negative")


def load(path):
    with open(path, "rb") as f:
        raw = f.read()
    cat = json.loads(raw)
    cat["sha256"] = hashlib.sha256(raw).hexdigest()
    return cat


def runs(catalogue, only=None):
    """All runs of a catalogue, defaults applied, optionally filtered by
    scenario id or run id."""
    defaults = catalogue.get("defaults", {})
    out, seen = [], set()
    for sc in catalogue["scenarios"]:
        if "id" not in sc:
            raise CatalogueError("a scenario has no id")
        for run in expand(_merge(defaults, sc)):
            _check(run)
            if run["run_id"] in seen:
                raise CatalogueError(f"duplicate run id {run['run_id']}")
            seen.add(run["run_id"])
            if only and run["scenario"] not in only and run["run_id"] not in only:
                continue
            out.append(run)
    return out
