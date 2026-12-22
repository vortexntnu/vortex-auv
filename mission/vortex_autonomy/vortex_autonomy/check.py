"""Finds mistakes in a mission file before the vehicle does.

python3 -m vortex_autonomy.check config/robosub.yaml
"""

import difflib
import sys

import yaml

from .tasks import PARAMS

TASK_KEYS = set("name template area budget_s attempts min_s final".split())
CLASS_KEYS = "prefer classes centre side targets fallback board openings face".split()


def check(cfg) -> tuple[list[str], list[str]]:
    """(errors, warnings), each one line that says what to change."""
    errors, warnings = [], []
    classes, areas, tools = cfg["classes"], cfg["areas"], cfg["vehicle"]["tools"]

    def known(where, name, among, what):
        if name not in among:
            near = difflib.get_close_matches(str(name), [str(a) for a in among], 1)
            errors.append(
                f"{where}: no {what} named {name!r}"
                + (
                    f", did you mean {near[0]!r}?"
                    if near
                    else f" (there are: {', '.join(map(str, among))})"
                )
            )

    names = set()
    role = cfg["mission"]["role"]
    for i, t in enumerate(cfg["mission"]["tasks"]):
        w = f"task {t.get('name', i + 1)}"
        errors += [
            f"{w}: {k} is missing"
            for k in ("name", "template", "budget_s")
            if k not in t
        ]
        if t.get("name") in names:
            errors.append(f"{w}: two tasks have this name")
        names.add(t.get("name"))
        if "template" not in t:
            continue
        known(w, t["template"], PARAMS, "template")
        if t["template"] not in PARAMS:
            continue
        need, may = (set(x.split()) for x in PARAMS[t["template"]])
        errors += [f"{w}: {k} is missing" for k in sorted(need - set(t))]
        for k in sorted(set(t) - TASK_KEYS - need):
            known(
                w, k, sorted(need | may | TASK_KEYS), "setting"
            ) if k not in may else None
        for k in CLASS_KEYS:
            v = t.get(k, [])
            for c in [v] if isinstance(v, str) else v:
                known(f"{w}, {k}", c.format(role=role), classes, "class")
        if "area" in t:
            known(w, t["area"], areas, "area")
        if "tool" in t:
            known(w, t["tool"], tools, "tool")
    for a, d in areas.items():
        for c in d["classes"]:
            known(f"area {a}", c, classes, "class")
    seen = {}
    for c, d in classes.items():
        if "type" not in d or "subtype" not in d:
            warnings.append(f"class {c}: no type/subtype, so only the mock can see it")
            continue
        for s in d["subtype"]:
            if (d["type"], s) in seen:
                errors.append(
                    f"class {c}: same type and subtype as {seen[d['type'], s]}"
                )
            seen[d["type"], s] = c
    return errors, warnings


def main():
    with open(sys.argv[1]) as f:
        errors, warnings = check(yaml.safe_load(f))
    for e in errors:
        print("ERROR  ", e)
    for w in warnings:
        print("warning", w)
    if not errors:
        print("ok")
    sys.exit(bool(errors))


if __name__ == "__main__":
    main()
