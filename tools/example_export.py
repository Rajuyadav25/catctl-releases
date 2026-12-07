#!/usr/bin/env python3
"""Example: design a gain in Python, export it, and let catctl decide whether it may ship.

    python3 tools/example_export.py            # uses ./catctl (./catctl.exe on Windows) or $CATCTL_BIN

Exit 0 when the stable gain passes strict mode AND the unstable gain is refused (exit 1); else 1.
"""

import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from export_catctl import check_controller, write_plant_toml  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CATCTL = os.environ.get("CATCTL_BIN", os.path.join(ROOT, "catctl.exe" if os.name == "nt" else "catctl"))

# Quadrotor pitch/roll hover (open-loop unstable), discrete time.
A = [[1.05, 0.02], [0.02, 1.05]]
B = [[0.15, 0.00], [0.00, 0.15]]

with tempfile.TemporaryDirectory() as tmp:
    results = {}
    for label, k in (("stable", -4.0), ("unstable", -0.1)):
        path = write_plant_toml(os.path.join(tmp, f"{label}.toml"), f"hover, K = {k} I", A, B, [[k, 0.0], [0.0, k]],
                                state_bounds=[1.0, 1.0], input_bounds=[5.0, 5.0])
        r = check_controller(path, CATCTL)
        results[label] = r
        print(f"{label:>8}: K = {k:+.1f} I -> exit {r.exit_code}  {r.status:<36} claim {r.claim:<12} rho_cl {r.rho_cl:.9f}")

ok = results["stable"].exit_code == 0 and results["unstable"].exit_code == 1
print("example: OK" if ok else "example: UNEXPECTED")
sys.exit(0 if ok else 1)
