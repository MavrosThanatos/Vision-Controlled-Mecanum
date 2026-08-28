"""Cross-module signature checks, by AST. No camera, no OpenCV, no Pi.

Python catches a bad keyword or an undefined name only at run time, so
`py_compile` passing means nothing here. These modules also cannot be imported
on a laptop: `detect.py` needs OpenCV and `capture.py` needs picamera2. So the
check reads the source instead.

Deliberately narrow. It is not a type checker; it verifies the specific seams
that have actually broken, and the right response to a new break is to add the
seam here rather than to make this clever.
"""

import ast
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / "raspberry_pi"
FAILURES = []


def check(label, ok, detail=""):
    if ok:
        print(f"  ok    {label}")
    else:
        FAILURES.append(f"{label}{': ' + detail if detail else ''}")
        print(f"  FAIL  {label}{': ' + detail if detail else ''}")


def parse(rel):
    return ast.parse((ROOT / rel).read_text(encoding="utf-8"), filename=rel)


def functions(tree):
    """{name: FunctionDef} for module-level and class-level defs."""
    out = {}
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            out[node.name] = node
    return out


def arg_names(fn):
    a = fn.args
    return ([x.arg for x in a.posonlyargs] + [x.arg for x in a.args]
            + [x.arg for x in a.kwonlyargs])


def returns_tuple_len(fn):
    """Length of the widest tuple this function returns, or 1."""
    best = 1
    for node in ast.walk(fn):
        if isinstance(node, ast.Return) and isinstance(node.value, ast.Tuple):
            best = max(best, len(node.value.elts))
    return best


def calls(tree):
    return [n for n in ast.walk(tree) if isinstance(n, ast.Call)]


def call_named(tree, attr):
    """Calls of the form `<anything>.attr(...)` or bare `attr(...)`."""
    out = []
    for c in calls(tree):
        f = c.func
        if isinstance(f, ast.Attribute) and f.attr == attr:
            out.append(c)
        elif isinstance(f, ast.Name) and f.id == attr:
            out.append(c)
    return out


def kwargs_of(call):
    return {k.arg for k in call.keywords if k.arg}


def main():
    detect = parse("cards/detect.py")
    calib = parse("tools/calibrate_cards.py")
    drive = parse("tools/gesture_drive.py")
    filt = parse("cards/filter.py")
    mapping = parse("cards/mapping.py")

    dfn = functions(detect)
    cfn = functions(calib)

    print("\ncards.json carries the 3A it was measured through")
    save = dfn.get("save")
    check("CardDetector.save exists", save is not None)
    if save:
        check("save() accepts capture=", "capture" in arg_names(save),
              f"args are {arg_names(save)}")
    check("CardDetector.load_capture exists", "load_capture" in dfn)
    for c in call_named(calib, "save"):
        if any(isinstance(a, ast.Name) and a.id == "CONFIG" for a in c.args):
            check("calibrate saves with capture=", "capture" in kwargs_of(c))
    for c in call_named(drive, "load_capture"):
        check("gesture_drive reads it back", True)
        break
    else:
        check("gesture_drive reads it back", False, "no load_capture call")

    print("\nmeasure() and its caller agree on arity")
    measure = cfn.get("measure")
    check("measure exists", measure is not None)
    if measure:
        n = returns_tuple_len(measure)
        unpacked = 0
        for node in ast.walk(calib):
            if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Tuple):
                if isinstance(node.value, ast.Call) and \
                        getattr(node.value.func, "id", None) == "measure":
                    unpacked = len(node.targets[0].elts)
        check("caller unpacks what measure returns", unpacked == n,
              f"returns {n}, unpacked {unpacked}")

    print("\nevery function called in calibrate_cards is defined somewhere")
    # Classes count as callables too -- LiveView(cap) is a call site.
    local = set(cfn) | {n.name for n in ast.walk(calib) if isinstance(n, ast.ClassDef)}
    imported = set()
    for node in ast.walk(calib):
        if isinstance(node, ast.ImportFrom):
            imported |= {a.asname or a.name for a in node.names}
        elif isinstance(node, ast.Import):
            imported |= {(a.asname or a.name).split(".")[0] for a in node.names}
    builtins_ok = set(dir(__builtins__)) if isinstance(__builtins__, dict) is False \
        else set(__builtins__)
    for c in calls(calib):
        f = c.func
        if isinstance(f, ast.Name):
            name = f.id
            if name not in local and name not in imported and name not in builtins_ok:
                check(f"{name}() is defined", False, "called but not defined or imported")
    check("no undefined bare calls", True)

    print("\nlink properties are read, not called")
    # RmpLink exposes connected/stat/sect/has_scanner/counters as @property, and
    # Stat.state_name likewise. Calling one works right up until it returns
    # None, at which point `'NoneType' object is not callable` appears.
    link = parse("tcp_client/link.py")
    props = set()
    for node in ast.walk(link):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            for dec in node.decorator_list:
                if isinstance(dec, ast.Name) and dec.id == "property":
                    props.add(node.name)
    check("found the property names", bool(props), "none parsed")
    for mod_name, tree in (("gesture_drive", drive), ("calibrate_cards", calib)):
        for c in calls(tree):
            f = c.func
            if isinstance(f, ast.Attribute) and f.attr in props:
                check(f"{mod_name} calls .{f.attr}() which is a property",
                      False, f"line {f.lineno}")
    check("no property is called", True)

    print("\nthe filter and mapper agree on the Stable fields")
    stable_fields = set()
    for node in ast.walk(filt):
        if isinstance(node, ast.ClassDef) and node.name == "Stable":
            for st in node.body:
                if isinstance(st, ast.AnnAssign) and isinstance(st.target, ast.Name):
                    stable_fields.add(st.target.id)
    used = set()
    for node in ast.walk(mapping):
        if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) \
                and node.value.id == "stable":
            used.add(node.attr)
    missing = used - stable_fields
    check("mapping only reads fields Stable defines", not missing,
          f"missing {sorted(missing)}")

    print()
    if FAILURES:
        print(f"{len(FAILURES)} FAILED")
        for f in FAILURES:
            print("  " + f)
        return 1
    print("contracts hold")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
