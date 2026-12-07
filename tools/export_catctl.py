#!/usr/bin/env python3
"""Zero-dependency Python bridge to catctl (stdlib only; Python >= 3.8).

Write a ``plant.toml`` in the catctl plant.toml schema (see README) from Python lists or NumPy arrays (anything with
``.tolist()``; NumPy is never imported), then run ``catctl check`` / ``catctl build`` and get structured results.

    from export_catctl import write_plant_toml, check_controller, build_controller
    write_plant_toml("plant.toml", "thermal", A, B, K, state_bounds=[20, 20], input_bounds=[1, 1])
    r = check_controller("plant.toml", catctl_bin="./catctl")
    r.status, r.exit_code, r.rho_cl            # "STRICT PASS", 0, 0.7685...
    build_controller("plant.toml", "fw/", lang="both").cert["tier"]   # "Strict"

CLI:
    export_catctl.py write OUT.toml --name N --A '[[...]]' --B '[[...]]' --K '[[...]]' \\
        --state-bounds '[...]' --input-bounds '[...]' [--kind saturated_linear --limits '[...]']
    export_catctl.py check PLANT.toml [--catctl BIN]
    export_catctl.py build PLANT.toml --out DIR [--lang both] [--allow-weak] [--catctl BIN]
    export_catctl.py --self-test [--catctl BIN]

Exit-code contract (catctl): 0 strict pass, 1 FAIL / weak / refused build, 2 invalid input.
"""

import argparse
import json
import math
import os
import subprocess
import sys
import tempfile
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence

KINDS = ("linear", "saturated_linear", "switched_linear")
MAX_DIM = 4


class CatctlError(Exception):
    """catctl could not run, or rejected its input (exit 2)."""

    def __init__(self, message: str, exit_code: Optional[int] = None, stderr: str = ""):
        super().__init__(message)
        self.exit_code = exit_code
        self.stderr = stderr


class CatctlRefused(Exception):
    """Raised by ``check_controller(..., raise_on_fail=True)`` / ``build_controller`` when catctl refuses (exit 1)."""

    def __init__(self, result: Any):
        super().__init__(f"catctl refused: {getattr(result, 'status', '')} -- {getattr(result, 'reason', '')}")
        self.result = result


# ------------------------------------------------------------------------------------------------ TOML writer


def _tolist(x: Any) -> Any:
    return x.tolist() if hasattr(x, "tolist") else x


def _num(v: Any, where: str) -> float:
    if isinstance(v, bool):
        raise ValueError(f"{where}: booleans are not numbers")
    try:
        f = float(v)
    except (TypeError, ValueError):
        raise ValueError(f"{where}: not a number: {v!r}") from None
    if math.isnan(f) or math.isinf(f):
        raise ValueError(f"{where}: must be finite, got {f}")
    return f


def _vector(v: Any, where: str, n: Optional[int] = None) -> List[float]:
    v = _tolist(v)
    if not isinstance(v, (list, tuple)):
        raise ValueError(f"{where}: expected a 1-D sequence, got {type(v).__name__}")
    out = [_num(x, f"{where}[{i}]") for i, x in enumerate(v)]
    if n is not None and len(out) != n:
        raise ValueError(f"{where}: expected {n} entries, got {len(out)}")
    return out


def _matrix(m: Any, where: str, rows: Optional[int] = None, cols: Optional[int] = None) -> List[List[float]]:
    m = _tolist(m)
    if not isinstance(m, (list, tuple)) or not m:
        raise ValueError(f"{where}: expected a non-empty 2-D sequence")
    out = [_vector(r, f"{where}[{i}]") for i, r in enumerate(m)]
    if rows is not None and len(out) != rows:
        raise ValueError(f"{where}: expected {rows} rows, got {len(out)}")
    width = cols if cols is not None else len(out[0])
    for i, r in enumerate(out):
        if len(r) != width:
            raise ValueError(f"{where}: row {i} has {len(r)} entries, expected {width}")
    return out


def _f(x: float) -> str:
    # repr() is the shortest string that round-trips to the same double, and always valid TOML for finite values.
    return repr(float(x))


def _row(v: Sequence[float]) -> str:
    return "[" + ", ".join(_f(x) for x in v) + "]"


def _mat(m: Sequence[Sequence[float]]) -> str:
    return "[" + ", ".join(_row(r) for r in m) + "]"


def _str(s: str) -> str:
    return json.dumps(s)  # a JSON string literal is a valid TOML basic string


def plant_toml(name: str, A: Any, B: Any, K: Any = None, *, state_bounds: Any, input_bounds: Any,
               kind: str = "linear", limits: Any = None, switch_state: Optional[int] = None,
               K_pos: Any = None, K_neg: Any = None, description: Optional[str] = None) -> str:
    """Return the plant.toml text (validated shapes, finite values). See ``write_plant_toml``."""
    if kind not in KINDS:
        raise ValueError(f"kind must be one of {KINDS}, got {kind!r}")
    if not isinstance(name, str) or not name.strip():
        raise ValueError("name must be a non-empty string")
    a = _matrix(A, "A")
    nz = len(a)
    if nz > MAX_DIM or len(a[0]) != nz:
        raise ValueError(f"A must be square with 1 <= NZ <= {MAX_DIM}, got {nz} x {len(a[0])}")
    b = _matrix(B, "B", rows=nz)
    nu = len(b[0])
    if nu > MAX_DIM:
        raise ValueError(f"B: NU = {nu} exceeds {MAX_DIM}")
    zb = _vector(state_bounds, "state_bounds", nz)
    ub = _vector(input_bounds, "input_bounds", nu)
    for where, v in (("state_bounds", zb), ("input_bounds", ub)):
        if any(x <= 0 for x in v):
            raise ValueError(f"{where}: entries must be > 0")
    lines = ["[meta]", f"name = {_str(name)}"]
    if description is not None:
        lines.append(f"description = {_str(description)}")
    lines += ["", "[plant]", f"A = {_mat(a)}", f"B = {_mat(b)}", f"state_bounds = {_row(zb)}", f"input_bounds = {_row(ub)}",
              "", "[controller]", f"kind = {_str(kind)}"]
    if kind in ("linear", "saturated_linear"):
        if K is None:
            raise ValueError(f"kind = {kind} requires K")
        lines.append(f"K = {_mat(_matrix(K, 'K', rows=nu, cols=nz))}")
        if kind == "saturated_linear":
            if limits is None:
                raise ValueError("kind = saturated_linear requires limits")
            lim = _vector(limits, "limits", nu)
            if any(x <= 0 for x in lim):
                raise ValueError("limits: entries must be > 0")
            lines.append(f"limits = {_row(lim)}")
        elif limits is not None:
            raise ValueError("limits is only valid with kind = saturated_linear")
    else:
        if K is not None or limits is not None:
            raise ValueError("kind = switched_linear takes switch_state, K_pos, K_neg (not K / limits)")
        if not isinstance(switch_state, int) or isinstance(switch_state, bool) or not 0 <= switch_state < nz:
            raise ValueError(f"switch_state must be an int in 0..{nz - 1}")
        lines.append(f"switch_state = {switch_state}")
        lines.append(f"K_pos = {_mat(_matrix(K_pos, 'K_pos', rows=nu, cols=nz))}")
        lines.append(f"K_neg = {_mat(_matrix(K_neg, 'K_neg', rows=nu, cols=nz))}")
    return "\n".join(lines) + "\n"


def write_plant_toml(path: str, name: str, A: Any, B: Any, K: Any = None, *, state_bounds: Any, input_bounds: Any,
                     kind: str = "linear", limits: Any = None, switch_state: Optional[int] = None,
                     K_pos: Any = None, K_neg: Any = None, description: Optional[str] = None) -> str:
    """Write a catctl plant.toml and return its path.

    A: NZ x NZ, B: NZ x NU, K: NU x NZ (u = K z), 1 <= NZ, NU <= 4; state_bounds (NZ) and input_bounds (NU) are the
    model's validity envelope. kind="saturated_linear" adds ``limits`` (NU); kind="switched_linear" takes
    ``switch_state``, ``K_pos``, ``K_neg`` instead of K. Lists or array-likes with ``.tolist()``.
    """
    text = plant_toml(name, A, B, K, state_bounds=state_bounds, input_bounds=input_bounds, kind=kind, limits=limits,
                      switch_state=switch_state, K_pos=K_pos, K_neg=K_neg, description=description)
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(text)
    return path


# ------------------------------------------------------------------------------------------------ catctl runner


@dataclass
class CheckResult:
    exit_code: int
    status: str
    tier: str
    claim: str
    rho_cl: float
    invariant_radius: Optional[float]
    exact_origin: str
    reason: Optional[str]
    report: Dict[str, Any] = field(repr=False)

    @property
    def passed(self) -> bool:
        return self.exit_code == 0


@dataclass
class BuildResult:
    exit_code: int
    out_dir: str
    files: List[str]
    cert: Optional[Dict[str, Any]]
    stdout: str = field(repr=False)

    @property
    def built(self) -> bool:
        return self.exit_code == 0


def _run(args: List[str]) -> subprocess.CompletedProcess:
    try:
        return subprocess.run(args, capture_output=True, text=True, check=False)
    except FileNotFoundError:
        raise CatctlError(f"catctl binary not found: {args[0]!r} (download it from the catctl-releases GitHub release, or pass --catctl / $CATCTL_BIN)") from None


def check_controller(toml_path: str, catctl_bin: str = "catctl", *, allow_weak: bool = False,
                     raise_on_fail: bool = False) -> CheckResult:
    """Run ``catctl check --json``. Raises CatctlError on invalid input (exit 2); with ``raise_on_fail``, raises
    CatctlRefused unless the exit code is 0."""
    args = [catctl_bin, "check", "--json", str(toml_path)] + (["--allow-weak"] if allow_weak else [])
    p = _run(args)
    if p.returncode not in (0, 1):
        raise CatctlError(p.stderr.strip() or f"catctl check exited {p.returncode}", p.returncode, p.stderr)
    try:
        rep = json.loads(p.stdout)
    except json.JSONDecodeError:
        raise CatctlError(f"unparseable catctl output: {p.stdout[:200]!r}", p.returncode, p.stderr) from None
    r = CheckResult(exit_code=p.returncode, status=rep["status"], tier=rep["tier"], claim=rep["claim"],
                    rho_cl=rep["rho_cl"], invariant_radius=rep["invariant_radius"], exact_origin=rep["exact_origin"],
                    reason=rep.get("reason"), report=rep)
    if raise_on_fail and not r.passed:
        raise CatctlRefused(r)
    return r


def build_controller(toml_path: str, out_dir: str, lang: str = "both", allow_weak: bool = False,
                     catctl_bin: str = "catctl", *, raise_on_fail: bool = False) -> BuildResult:
    """Run ``catctl build``. Returns the written files and the parsed cert.json (None when refused). Raises CatctlError
    on invalid input (exit 2); with ``raise_on_fail``, raises CatctlRefused when the build is refused (exit 1)."""
    if lang not in ("rust", "c99", "both"):
        raise ValueError("lang must be 'rust', 'c99' or 'both'")
    args = [catctl_bin, "build", str(toml_path), "--lang", lang, "--out", str(out_dir)] + (["--allow-weak"] if allow_weak else [])
    p = _run(args)
    if p.returncode not in (0, 1):
        raise CatctlError(p.stderr.strip() or f"catctl build exited {p.returncode}", p.returncode, p.stderr)
    cert, files = None, []
    if p.returncode == 0:
        with open(os.path.join(out_dir, "cert.json"), encoding="utf-8") as fh:
            cert = json.load(fh)
        files = sorted(list(cert.get("outputs_sha256", {})) + ["cert.json"])
    r = BuildResult(exit_code=p.returncode, out_dir=str(out_dir), files=files, cert=cert, stdout=p.stdout)
    if raise_on_fail and not r.built:
        raise CatctlRefused(r)
    return r


# ------------------------------------------------------------------------------------------------ self-test


class _ArrayLike:
    """Stands in for a NumPy array (only ``.tolist()``), so the self-test needs no NumPy."""

    def __init__(self, data: Any):
        self._data = data

    def tolist(self) -> Any:
        return self._data


def self_test(catctl_bin: str) -> int:
    import hashlib

    thermal = dict(A=[[0.96, 0.03], [0.03, 0.95]], B=[[0.12, 0.0], [0.0, 0.10]], state_bounds=[20.0, 20.0],
                   input_bounds=[1.0, 1.0])
    failures = 0

    def expect(label: str, ok: bool, detail: str) -> None:
        nonlocal failures
        failures += not ok
        print(f"  [{'ok' if ok else 'FAIL'}] {label}: {detail}")

    with tempfile.TemporaryDirectory(prefix="catctl-py-") as tmp:
        print(f"catctl self-test (binary: {catctl_bin})")
        # 1. Stable gain, from array-likes (the NumPy path without NumPy): STRICT PASS, exit 0, same certificate as
        #    examples/thermal_mimo.toml.
        stable = write_plant_toml(os.path.join(tmp, "stable.toml"), "thermal (python export)",
                                  _ArrayLike(thermal["A"]), _ArrayLike(thermal["B"]), _ArrayLike([[-2.0, 0.0], [0.0, -2.0]]),
                                  state_bounds=_ArrayLike(thermal["state_bounds"]), input_bounds=thermal["input_bounds"])
        r = check_controller(stable, catctl_bin)
        expect("stable gain K = -2 I", r.exit_code == 0 and r.status == "STRICT PASS" and r.claim == "Contraction",
               f"exit {r.exit_code}, {r.status}, claim {r.claim}, rho_cl {r.rho_cl:.9f}, invariant_radius {r.invariant_radius!r}, {r.exact_origin}")
        expect("parity with examples/thermal_mimo.toml", f"{r.rho_cl:.9f}" == "0.768541020" and r.invariant_radius == 0.7292031388947591,
               f"rho_cl {r.rho_cl!r}, invariant_radius {r.invariant_radius!r}")
        # 2. Unstable gain: FAIL, exit 1, and the build is refused with nothing written.
        unstable = write_plant_toml(os.path.join(tmp, "unstable.toml"), "quadrotor hover, under-gained",
                                    [[1.05, 0.02], [0.02, 1.05]], [[0.15, 0.0], [0.0, 0.15]], [[-0.1, 0.0], [0.0, -0.1]],
                                    state_bounds=[1.0, 1.0], input_bounds=[1.0, 1.0])
        r = check_controller(unstable, catctl_bin)
        expect("unstable gain K = -0.1 I", r.exit_code == 1 and r.status == "FAIL",
               f"exit {r.exit_code}, {r.status}, claim {r.claim}, rho_cl {r.rho_cl:.9f}, reason: {r.reason}")
        try:
            check_controller(unstable, catctl_bin, raise_on_fail=True)
            expect("raise_on_fail", False, "no exception")
        except CatctlRefused as e:
            expect("raise_on_fail", True, f"CatctlRefused({e.result.status})")
        b = build_controller(unstable, os.path.join(tmp, "fw_unstable"), catctl_bin=catctl_bin)
        expect("unstable build refused", b.exit_code == 1 and not os.path.exists(b.out_dir), f"exit {b.exit_code}, out_dir exists: {os.path.exists(b.out_dir)}")
        # 3. Stable build: firmware + cert.json whose hashes match the files.
        b = build_controller(stable, os.path.join(tmp, "fw"), lang="both", catctl_bin=catctl_bin)
        ok = b.built and b.cert["tier"] == "Strict"
        ok &= b.cert.get("assumptions", {}).get("precision") == "f64" and b.cert["assumptions"].get("model_scope") == "nominal_single_point"
        for f, h in (b.cert or {}).get("outputs_sha256", {}).items():
            with open(os.path.join(b.out_dir, f), "rb") as fh:
                ok &= hashlib.sha256(fh.read()).hexdigest() == h
        expect("stable build", ok, f"exit {b.exit_code}, files {b.files}, tier {b.cert and b.cert['tier']}, hashes + assumptions verified")
        # 4. Weak tier (switched gain): refused by default, built with allow_weak.
        weak = write_plant_toml(os.path.join(tmp, "weak.toml"), "switched", [[1.2, 0.0], [0.0, 0.5]], [[1.0], [0.0]],
                                kind="switched_linear", switch_state=1, K_pos=[[-1.1, 0.0]], K_neg=[[-1.0, 0.0]],
                                state_bounds=[10.0, 10.0], input_bounds=[100.0])
        r = check_controller(weak, catctl_bin)
        bw = build_controller(weak, os.path.join(tmp, "fw_weak"), allow_weak=True, catctl_bin=catctl_bin)
        expect("weak tier", r.exit_code == 1 and r.tier == "Weak" and bw.built and bw.cert["tier"] == "Weak",
               f"check exit {r.exit_code} ({r.status}); build --allow-weak exit {bw.exit_code}, tier {bw.cert and bw.cert['tier']}")
        # 5. Saturated export round-trips through catctl.
        sat = write_plant_toml(os.path.join(tmp, "sat.toml"), "thermal saturated", thermal["A"], thermal["B"], [[-2.0, 0.0], [0.0, -2.0]],
                               kind="saturated_linear", limits=[0.5, 0.5], state_bounds=thermal["state_bounds"], input_bounds=thermal["input_bounds"])
        r = check_controller(sat, catctl_bin)
        expect("saturated_linear", r.exit_code == 0 and r.claim == "Contraction", f"exit {r.exit_code}, {r.status}, rho_cl {r.rho_cl:.9f}")
        # 6. Invalid input: the exporter refuses NaN; catctl's exit 2 surfaces as CatctlError.
        try:
            plant_toml("bad", [[float("nan")]], [[1.0]], [[-0.5]], state_bounds=[1.0], input_bounds=[1.0])
            expect("exporter refuses NaN", False, "no exception")
        except ValueError as e:
            expect("exporter refuses NaN", True, str(e))
        bad = os.path.join(tmp, "bad.toml")
        with open(bad, "w") as fh:
            fh.write("[meta]\nname = 'x'\n")
        try:
            check_controller(bad, catctl_bin)
            expect("catctl exit 2 -> CatctlError", False, "no exception")
        except CatctlError as e:
            expect("catctl exit 2 -> CatctlError", e.exit_code == 2, f"exit {e.exit_code}: {str(e).splitlines()[0][:90]}")
        # 7. Real NumPy arrays, only if NumPy happens to be installed (never required).
        try:
            import numpy as np  # noqa: F401
        except ImportError:
            print("  [skip] numpy not installed (array-like path covered by step 1)")
        else:
            p = write_plant_toml(os.path.join(tmp, "np.toml"), "numpy", np.array(thermal["A"]), np.array(thermal["B"]),
                                 -2.0 * np.eye(2), state_bounds=np.array([20.0, 20.0]), input_bounds=np.ones(2))
            r = check_controller(p, catctl_bin)
            expect("numpy arrays", r.exit_code == 0 and f"{r.rho_cl:.9f}" == "0.768541020", f"exit {r.exit_code}, rho_cl {r.rho_cl:.9f}")
    print(f"self-test: {'PASS' if failures == 0 else f'FAIL ({failures})'}")
    return 0 if failures == 0 else 1


# ------------------------------------------------------------------------------------------------ CLI


def _json_arg(s: str) -> Any:
    return json.loads(s)


def main(argv: Optional[List[str]] = None) -> int:
    default_bin = os.environ.get("CATCTL_BIN", "catctl")
    ap = argparse.ArgumentParser(description="Export plant.toml for catctl and run check / build.")
    ap.add_argument("--self-test", action="store_true", help="run the exporter self-test against --catctl")
    ap.add_argument("--catctl", default=default_bin, help="catctl binary (default: $CATCTL_BIN or 'catctl')")
    sub = ap.add_subparsers(dest="cmd")
    w = sub.add_parser("write", help="write a plant.toml (matrices as JSON)")
    w.add_argument("out")
    w.add_argument("--name", required=True)
    w.add_argument("--description")
    w.add_argument("--A", required=True, type=_json_arg)
    w.add_argument("--B", required=True, type=_json_arg)
    w.add_argument("--K", type=_json_arg)
    w.add_argument("--state-bounds", required=True, type=_json_arg)
    w.add_argument("--input-bounds", required=True, type=_json_arg)
    w.add_argument("--kind", default="linear", choices=KINDS)
    w.add_argument("--limits", type=_json_arg)
    w.add_argument("--switch-state", type=int)
    w.add_argument("--K-pos", type=_json_arg)
    w.add_argument("--K-neg", type=_json_arg)
    c = sub.add_parser("check", help="catctl check (prints the JSON report)")
    c.add_argument("toml")
    c.add_argument("--allow-weak", action="store_true")
    b = sub.add_parser("build", help="catctl build")
    b.add_argument("toml")
    b.add_argument("--out", required=True)
    b.add_argument("--lang", default="both", choices=("rust", "c99", "both"))
    b.add_argument("--allow-weak", action="store_true")
    a = ap.parse_args(argv)
    try:
        if a.self_test:
            return self_test(a.catctl)
        if a.cmd == "write":
            write_plant_toml(a.out, a.name, a.A, a.B, a.K, state_bounds=a.state_bounds, input_bounds=a.input_bounds,
                             kind=a.kind, limits=a.limits, switch_state=a.switch_state, K_pos=a.K_pos, K_neg=a.K_neg,
                             description=a.description)
            print(f"wrote {a.out}")
            return 0
        if a.cmd == "check":
            r = check_controller(a.toml, a.catctl, allow_weak=a.allow_weak)
            print(json.dumps(r.report, indent=2))
            return r.exit_code
        if a.cmd == "build":
            r = build_controller(a.toml, a.out, a.lang, a.allow_weak, a.catctl)
            sys.stdout.write(r.stdout)
            return r.exit_code
    except ValueError as e:
        print(f"export_catctl: invalid input: {e}", file=sys.stderr)
        return 2
    except CatctlError as e:
        print(f"export_catctl: {e}", file=sys.stderr)
        return e.exit_code if e.exit_code is not None else 2
    ap.print_help()
    return 2


if __name__ == "__main__":
    sys.exit(main())
