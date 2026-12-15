# catctl — prebuilt binaries

`catctl` is a fail-closed stability verifier and compiler for embedded control loops. You describe a discrete-time plant
(one nominal model or a polytope of models) and a state-feedback controller in `plant.toml`. `catctl` certifies the
closed loop (a proven common-norm contraction). Only a strict certificate lets it emit bare-metal firmware: freestanding
C99 and `#![no_std]` Rust, in IEEE-754 `f64` or `f32`, plus a `cert.json` that binds the certificate to the exact spec
and output files by SHA-256. The certificate carries the mathematical witness behind the claim.

This repository holds:

* the **prebuilt binaries** (GitHub Releases): `catctl` and the checker `catctl-verify`;
* the six examples, and a stdlib-only Python exporter;
* the **source of `catctl-verify`** (`catctl-verify/`, open source under `MIT OR Apache-2.0`). It is a small standalone
  program that re-checks a `cert.json` without trusting `catctl`.

The `catctl` compiler itself is not open source. Source-code audit access and commercial licensing are available by
inquiry (open a GitHub Issue).

## What's new in v0.2.2

* **Direct, minimal `f32` firmware for `linear` and `saturated_linear`.**
  * Each actuator is the controller law in plain binary32: `u_m = fl(K_m0) x_0 + fl(K_m1) x_1 + ...`, summed in a
    fixed ascending order, then clamped with `if (u < -L) u = -L; if (u > L) u = L;`.
  * Gains are exact hex-float literals `fl(K)` (round to nearest).
  * Rails are `fl_rz(L)`, the largest binary32 value `<= L`: `5.9` is emitted as `5.8999996f`, while `6.0` stays
    `6.0f`. So `|u_m| <= L_m` holds for every input.
  * Same interface as before (`controller_step(x[4], s[4], y[4], s_next[4])`); about 2.5 KB of C source instead of
    about 14 KB for `servo_polytopic`.
  * `f64` firmware is unchanged.
* **Tighter `f32` rounding bound.** `delta_u` is a forward error analysis of exactly that multiply-accumulate and
  clamp. It includes input rounding, gain rounding, every product and sum, and the rail error `L - fl_rz(L)`.
  * `servo_polytopic`: `delta_u` 8.79e-6, down from 8.06e-5.
* **`saturated_actuator` now certifies an operating envelope in `f32`** (`invariant_radius` 13.421). Its emitted rail
  is exactly `6.0f`, inside `input_bounds`. An actuator clamped at or inside its input bound no longer has that bound
  shrunk by `delta_u`.
* **`catctl-verify --spec` checks the firmware constants.** For `f32`, every gain and rail constant in `controller.c`
  and `controller.rs` must equal `fl(K)` / `fl_rz(L)` of the spec bit for bit. A changed constant fails even when its
  file hash in `cert.json` was updated to match. `f32` certificates are now witness version 2 (`codegen: "direct"`,
  `rails_f32`); `f64` certificates stay version 1.

## What's new in v0.2.1

`catctl-verify` is hardened against certificate tampering:

* **The list of emitted files is checked, not just the hashes.** The list must be non-empty, with no duplicate or
  unsafe names, and with `controller.c` and `controller.h` together. A certificate without files verifies only with an
  explicit `--no-files`.
* **New `--spec <plant.toml>`.** It checks the certificate against the spec it was built from:
  * the spec's SHA-256;
  * the plant vertices and bounds, bit for bit;
  * mode completeness: every closed-loop matrix the spec's plant and controller require must be exported, and no
    other;
  * for `f32`, a lower floor on `delta_u` from the unavoidable input and gain quantization.
* **An `f32` certificate with an identically zero `delta_u` is refused** for any non-trivial controller, even
  without `--spec`.

The `catctl` compiler is unchanged apart from its version number.

## What's new in v0.2.0

* **`--precision f32` for single-precision FPUs.**
  * The emitted C and Rust use IEEE-754 binary32 only, with no `double` anywhere. On Cortex-M4F they make zero
    `__aeabi_d*` soft-float calls.
  * A rigorous forward error analysis of the emitted program bounds each actuator's deviation `delta_u` from the
    certified controller.
  * The closed-loop effect is certified: `eps_t` and the ultimate bound `eps_t / (1 - rho_cl)`, in the certificate's
    norm, with per-state bounds.
  * `--error-tol` refuses the build if the ultimate bound is too large.
* **Polytopic plant uncertainty.** `[[plant.vertices]]` lists several `(A, B)` models. One common quadratic contraction
  over every (vertex, controller cell) mode certifies every plant in their convex hull, even one that changes every tick.
* **Certified operating envelope.** `invariant_radius` is now a rigorous bound: floating-point rounding is bounded, not
  estimated. On every point of a positively invariant ball, every state bound holds, and every input bound holds in
  every controller cell. Saturated controllers are covered too.
* **`catctl-verify`, open source.** It ships in every release archive, and its source is in this repository. From the
  witness in `cert.json` it re-verifies the contraction bound, the operating envelope, the `f32` rounding bound and the
  SHA-256 of every emitted file.
* **Smaller firmware.** The emitted tick is unrolled over its static schedule, with messages in a few reused scratch
  slots. For example, `saturated_actuator`'s `controller_step` stack fell from 7.3 to 7.7 KB (v0.1.0) to 104 to 360 B
  (`f64`) and 0 to 184 B (`f32`).

## Download and verify (v0.2.2)

Release assets: `catctl-v0.2.2-linux-x86_64.tar.gz`, `catctl-v0.2.2-macos-arm64.tar.gz`,
`catctl-v0.2.2-windows-x86_64.zip`, `SHA256SUMS.txt`. Each archive contains both `catctl` and `catctl-verify`
(`catctl.exe` and `catctl-verify.exe` on Windows).

**Linux (x86_64)**

```sh
BASE=https://github.com/Rajuyadav25/catctl-releases/releases/download/v0.2.2
curl -LO $BASE/catctl-v0.2.2-linux-x86_64.tar.gz
curl -LO $BASE/SHA256SUMS.txt
sha256sum --check --ignore-missing SHA256SUMS.txt     # catctl-v0.2.2-linux-x86_64.tar.gz: OK
tar -xzf catctl-v0.2.2-linux-x86_64.tar.gz            # catctl, catctl-verify
./catctl --version                                    # catctl 0.2.2
```

**macOS (Apple Silicon, arm64)**

```sh
BASE=https://github.com/Rajuyadav25/catctl-releases/releases/download/v0.2.2
curl -LO $BASE/catctl-v0.2.2-macos-arm64.tar.gz
curl -LO $BASE/SHA256SUMS.txt
shasum -a 256 --check --ignore-missing SHA256SUMS.txt # catctl-v0.2.2-macos-arm64.tar.gz: OK
tar -xzf catctl-v0.2.2-macos-arm64.tar.gz             # catctl, catctl-verify
./catctl --version                                    # catctl 0.2.2
```

**Windows (x86_64, PowerShell)**

```powershell
$Base = "https://github.com/Rajuyadav25/catctl-releases/releases/download/v0.2.2"
Invoke-WebRequest "$Base/catctl-v0.2.2-windows-x86_64.zip" -OutFile catctl-v0.2.2-windows-x86_64.zip
Invoke-WebRequest "$Base/SHA256SUMS.txt" -OutFile SHA256SUMS.txt
(Get-FileHash catctl-v0.2.2-windows-x86_64.zip -Algorithm SHA256).Hash.ToLower()
Select-String "windows-x86_64.zip" SHA256SUMS.txt      # the two hashes must match
Expand-Archive catctl-v0.2.2-windows-x86_64.zip -DestinationPath .
.\catctl.exe --version                                 # catctl 0.2.2
```

### Unsigned binaries

The binaries are not signed with a platform developer certificate. Verify every download against `SHA256SUMS.txt`
before running it.

* **macOS:** the binaries carry only the linker's ad-hoc code signature.
  * Downloading with `curl -LO` (as above) does not set the quarantine attribute, so they run directly.
  * If you downloaded the archive in a web browser, clear the attribute with
    `xattr -d com.apple.quarantine ./catctl ./catctl-verify`, or allow them in System Settings -> Privacy & Security.
* **Windows:** Windows Defender SmartScreen may warn the first time you run `catctl.exe` or `catctl-verify.exe`.
  Verify the hash against `SHA256SUMS.txt` before choosing to run them.

You can also build `catctl-verify` from source yourself (see below) instead of using the shipped binary.

## 60-second quickstart

Run these from the directory holding the extracted binaries and this repository's `examples/` (on Windows use
`.\catctl.exe` and `.\catctl-verify.exe`):

```sh
./catctl --version                                       # catctl 0.2.2

./catctl check examples/thermal_mimo.toml                # status: STRICT PASS ... rho_cl: 0.768541020   (exit 0)
./catctl build examples/thermal_mimo.toml --lang both --out fw
#   wrote fw/controller.rs, fw/controller.c, fw/controller.h, fw/cert.json (tier Strict)
cc -std=c99 -Wall -Wextra -Werror -pedantic -c fw/controller.c   # freestanding, no libc / libm, no heap
./catctl-verify fw/cert.json --spec examples/thermal_mimo.toml   # catctl-verify 0.2.2: PASS ...       (exit 0)

./catctl build examples/servo_polytopic.toml --precision f32 --lang both --out fw32
cc -std=c99 -Wall -Wextra -Werror -pedantic -ffp-contract=off -c fw32/controller.c   # float only
./catctl-verify fw32/cert.json --spec examples/servo_polytopic.toml   # PASS, incl. f32 bound + spec  (exit 0)

./catctl check examples/unstable_plant.toml              # status: FAIL ... no common norm: 1.055000 ...   (exit 1)
./catctl build examples/unstable_plant.toml --lang both --out fw_bad
#   build: REFUSED -- ...  build: nothing written to fw_bad                                         (exit 1)
```

* **Exit codes:** `0` strict pass, `1` FAIL / weak tier / refused build, `2` invalid input.
* **JSON report:** `catctl check --json` prints the full report.
* **Options of `check` and `build`:**
  * `--precision f64|f32` (default `f64`);
  * `--error-tol <tol>` (`f32` only);
  * `--allow-weak`.

## Examples

Every example's comments spell out its model and assumptions. The certificate holds only inside the stated validity
envelope (`state_bounds`, `input_bounds`).

| example | plant | controller | `catctl check` | assumptions |
|---|---|---|---|---|
| `thermal_mimo.toml` | 2-zone coupled thermal plant, 1 s step (NZ = 2, NU = 2) | `linear`, `K = -2 I` | `STRICT PASS`, `rho_cl` 0.768541020, `invariant_radius` 0.72920, exit 0 | nominal model; \|dT\| <= 20 degC, \|u\| <= 1 (duty) |
| `buck_pi.toml` | averaged CCM buck 12 V -> 5 V, L = C = 100 u, R = 5 ohm, ZOH at 20 us, plus a scaled discrete integrator (NZ = 3, NU = 1) | `linear` voltage-only PI, Kp = 0.01, Ki = 0.012 | `STRICT PASS`, `rho_cl` 0.987730928, `invariant_radius` 5.9320, exit 0 | averaged CCM at nominal load, no PWM ripple / ESR / DCR / dead time; \|di_L\| <= 0.7 A keeps CCM; unsaturated PI, \|dd\| <= 0.4 |
| `saturated_actuator.toml` | DC servo (current, speed), ZOH at 1 ms, open-loop stable (NZ = 2, NU = 1) | `saturated_linear`, `K = [-0.3, -0.2]`, +-6 V | `STRICT PASS`, `rho_cl` 0.977466226 (all saturation regions), exit 0; `invariant_radius` 13.421 with `--precision f32`, none with `f64` (see limits) | linear motor, no cogging or current limit; \|di\| <= 10 A, \|dw\| <= 200 rad/s |
| `servo_polytopic.toml` | the same servo with R and J +-20%: a 4-vertex polytope | `saturated_linear`, `K = [-0.3, -0.2]`, +-5.9 V | `STRICT PASS`, `rho_cl` 0.983830807 over all 4 vertices, `invariant_radius` 14.158, exit 0; also with `--precision f32` | every plant in the convex hull of the vertices (`polytopic_convex_hull`) |
| `unstable_plant.toml` | quadrotor pitch/roll hover, open-loop unstable | `linear`, `K = -0.1 I` (too weak) | `FAIL`, no common norm (1.055), exit 1 | refused: `build` writes nothing |
| `weak_switched.toml` | diag(1.2, 0.5), scalar input | `switched_linear` on `z1 > 0` | `WEAK PASS (refused by strict mode)`, `SwitchedHomogeneous`, exit 1 | discontinuous law: emitted only with `--allow-weak`, labelled `WEAK`; refused with `--precision f32` |

The `buck_pi`, `saturated_actuator` and `servo_polytopic` matrices are zero-order-hold discretisations of the physical
models described in their comments. The derivation script lives in the private source repository.

## What is certified

For the plant `z+ = A z + B u` (or every `(A, B)` in the convex hull of the vertices) with the compiled controller
`u = y(z)`, in deviation coordinates:

* the controller net's raw and reduced forms are proved equivalent (piecewise-linear extraction, LP-decided cells);
* a common quadratic norm `T`, with `rho_cl = max ||T A_cl T^-1||_2 < 1 - 1e-6` bounded rigorously in IEEE-754 over every
  (plant vertex, controller cell) mode;
* the claim:
  * `Contraction` holds when the closed-loop map is continuous;
  * `SwitchedHomogeneous` / `UltimateBound` are discontinuous, almost-everywhere claims;
* `exact_origin`: `F(0) = 0` and every closed-loop cell at the origin has a zero affine term;
* `invariant_radius` (on top of `Contraction` + `ExactOrigin`): a rigorous lower bound on the radius of a positively
  invariant ball `||T xi||_2 <= r`.
  * On every point of it, every state bound holds, and every input bound holds in every controller cell.
  * When it is refused, the radius is `null` and `invariant_radius_note` says why. The stability verdict is
    unchanged.
* with `--precision f32`, the rounding bound below.

| status | condition | `check` exit | `build` |
|---|---|---|---|
| `STRICT PASS` | `Contraction` + `ExactOrigin` + tier `Strict` (+ the `f32` rounding bound and `--error-tol`, if requested) | 0 | writes firmware |
| `WEAK PASS (refused by strict mode)` | `SwitchedHomogeneous` / `UltimateBound` (tier `Weak`) | 1 (0 with `--allow-weak`) | refused; with `--allow-weak`, emits code labelled `WEAK` |
| `FAIL` | anything else (no common norm, unproved equivalence, extraction refusal, realization mismatch, refused `f32` bound) | 1 | refused, nothing written |
| invalid input | unreadable / malformed / out-of-range spec or options | 2 | 2 |

### `--precision f32`

* **Direct binary32 law.** The `f32` firmware computes `u_m = fl(K_m0) x_0 + fl(K_m1) x_1 + ...` in ascending `j`
  (exactly zero gains skipped), then clamps at `+-fl_rz(L_m)` for `saturated_linear`. Gains are hex-float `fl(K)`;
  rails are rounded toward zero, so the output never exceeds `L_m`. It is bit-exact on `y` and `s_next` with `catctl`'s
  own `f32` reference evaluation, in C99 (with `-ffp-contract=off`) and in Rust.
* **`delta_u`.** A forward error analysis of exactly that program, over the box `|z_i| <= state_bounds[i]`, bounds the
  deviation `delta_u[m]` of every actuator from the controller in exact arithmetic. It covers input rounding, gain
  rounding, every product and sum, the rail error `L - fl_rz(L)`, and the realization tolerance.
* **Closed loop.** The plant is `z+ = A z + B u`, so `||xi+||_T <= rho_cl ||xi||_T + eps_t`, with
  `eps_t = max_v sum_m delta_u[m] ||T [B_v e_m; 0]||_2`. Trajectories that stay where `delta_u` holds end up in
  `||xi||_T <= eps_t / (1 - rho_cl)`, with per-state bounds `ultimate_bound_state[i]`.
* **Operating envelope.** An actuator clamped at `fl_rz(L_m) <= input_bounds[m]` meets its input bound for every
  input, so it imposes no cap. Every other actuator's input bound is shrunk by `delta_u`. The envelope is refused unless the certified ball
  contains the ultimate bound, because only then is the ball invariant under the perturbation.
* **Refusals.** `f32` refuses:
  * a switched (`Select`) controller, because its discontinuity has no finite-precision bound;
  * an ultimate bound above `--error-tol`;
  * a parameter that overflows or flushes to zero in `f32`.

| example (`--precision f32`) | `delta_u` | `eps_t` | ultimate bound (T-norm) | max per-state bound | `invariant_radius` | `controller.c` |
|---|---|---:|---:|---:|---:|---:|
| `thermal_mimo` | 4.77e-6 (each of 2) | 1.57e-6 | 6.80e-6 | 4.66e-6 | 0.72920 | 2480 B |
| `buck_pi` | 4.26e-9 | 9.43e-8 | 7.68e-6 | 1.07e-6 | 5.93200 | 2475 B |
| `saturated_actuator` | 8.40e-6 | 9.80e-6 | 4.35e-4 | 3.24e-4 | 13.421 | 2683 B |
| `servo_polytopic` | 8.79e-6 | 5.01e-6 | 3.10e-4 | 3.10e-4 | 14.158 | 2704 B |

On about 2,500 random points plus the box corners per example, the observed deviation `|u_f32 - u|` stayed between 8
and 53 % of `delta_u`. (v0.2.1 had `delta_u` 8.06e-5 and a 14,060-byte `controller.c` for `servo_polytopic`, and no
`saturated_actuator` envelope.)

### `cert.json`

`cert.json` records:

* `catctl_version`, `status`, `tier`, `claim`, `rho_cl`, `exact_origin`, `precision`, `plant_vertices`,
  `invariant_radius` (and `invariant_radius_note`);
* `spec_sha256` and `outputs_sha256` (per emitted file);
* the net fingerprint and the step budget;
* an `assumptions` block (also in `check --json`). For `--precision f32`, `precision` is `"f32"` and the note reads
  "Bit-exactness assumes IEEE-754 binary32 (f32) compilation without -ffast-math or FMA contraction (use
  -ffp-contract=off in C99)."

  ```json
  "assumptions": {
    "contraction_margin": 1e-06,
    "ieee754_note": "Bit-exactness assumes IEEE-754 f64 compilation; do not compile emitted C99 with -ffast-math.",
    "model_scope": "nominal_single_point",
    "precision": "f64",
    "state_feedback": "full_state"
  }
  ```

  `model_scope` is `polytopic_convex_hull` when the spec has several `[[plant.vertices]]`.
* a `witness` object (`null` on `FAIL`) holding:
  * the scaling `T`;
  * every closed-loop mode with its formation-error bound;
  * the plant vertices;
  * the inputs of the envelope proof;
  * for `f32`, `rounding_bound` (`delta_u`, `eps_t`, `ultimate_bound_t`, `ultimate_bound_state`, `error_tol`).

  Every number round-trips through JSON bit for bit.

## `catctl-verify`

```sh
./catctl-verify fw/cert.json                              # exit 0 = PASS, 1 = FAIL, 2 = usage / unreadable input
./catctl-verify fw/cert.json --spec examples/plant.toml   # also check against the spec (recommended)
./catctl-verify fw/cert.json --no-files                   # verify the mathematics only, not the emitted files
./catctl-verify fw/cert.json --allow-weak                 # accept a Weak-tier certificate (contraction still checked)
```

`--spec` also accepts `--spec=plant.toml`, in any position.

From the witness alone, `catctl-verify` re-derives:

* **The contraction bound.** `max ||T A_k T^-1||_2 < 1 - 1e-6`, with rounding and the inexact inverse of `T` bounded.
  `rho_cl` may not understate it.
* **The operating envelope.** `invariant_radius` may not overstate the recomputed bound.
* **The `f32` rounding bound.** `eps_t`, the ultimate bounds, `error_tol`, and the envelope with the shrunk input
  bounds, recomputed from `T`, the plant vertices and `delta_u`.
* **The emitted files.** A non-empty list with no duplicate or unsafe names and with `controller.c` and `controller.h`
  together, and the SHA-256 of every file. `--no-files` skips this.
* **`f32` sanity.** An identically zero `delta_u` is refused for a non-trivial controller.

With `--spec <plant.toml>`, it also checks:

* **Integrity.** The SHA-256 of the spec file equals the certificate's `spec_sha256`.
* **Plant and bounds.** The spec is parsed independently, with unknown keys refused. Its plant vertices and bounds
  must equal the witness bit for bit.
* **Mode completeness.** For every plant vertex and every controller mode, the checker re-derives `A_v + B_v G`:
  * `linear`: `G = K`;
  * `switched_linear`: both branches;
  * `saturated_linear`: every saturation pattern that has a cell.

  Each of these matrices must be exported, to a relative 1e-12, and every exported mode must be one of them. A mode
  can therefore not be dropped, added or altered.
* **`f32` floor.** Every `delta_u[m]` must be at least the error that rounding the input and the gain to `f32` alone
  causes. That floor is strictly below catctl's bound; catctl's `delta_u` is 26 to 135 times the floor on the
  examples.

It depends only on `serde`, `serde_json`, `sha2` and `toml`, and contains no `catctl` code: 1,053 lines of Rust in
`catctl-verify/src/`.

**Trust boundary.**

* **Without `--spec`,** the exported mode matrices, controller cell rows, plant vertices and `delta_u` are taken from
  the witness. Every bound is re-derived from them, but nothing ties them to the controller and plant you intended.
* **`--spec` closes:**
  * a substituted or edited spec;
  * a plant or bounds that differ from it;
  * dropped, added or altered modes;
  * a `delta_u` below the unavoidable quantization error.
* **What remains outside the checker, even with `--spec`:**
  * the controller cell rows of the envelope proof (including saturated cells' affine terms);
  * `delta_u` above its floor (catctl's forward error analysis);
  * the exact-origin proof;
  * whether the firmware realizes the spec's gains. catctl's own tests cover that; the checker verifies the firmware's
    SHA-256.

Build it from source (Rust 1.85+, edition 2024):

```sh
cd catctl-verify
cargo test --release && cargo build --release        # target/release/catctl-verify
```

## plant.toml

```toml
[meta]
name = "2-zone coupled thermal plant (1s step)"
description = "optional"

[plant]
A = [[0.96, 0.03], [0.03, 0.95]]    # NZ x NZ, 1 <= NZ <= 4
B = [[0.12, 0.00], [0.00, 0.10]]    # NZ x NU, 1 <= NU <= 4
state_bounds = [20.0, 20.0]         # |z_i| <= bound (finite, > 0)
input_bounds = [1.0, 1.0]           # |u_m| <= bound (finite, > 0)

[controller]
kind = "linear"                     # u = K z
K = [[-2.0, 0.0], [0.0, -2.0]]      # NU x NZ
```

* **Controller kinds:**
  * `kind = "saturated_linear"`, `K`, `limits = [...]`: `u_m = clamp((K z)_m, -limits[m], limits[m])`.
  * `kind = "switched_linear"`, `switch_state = l`, `K_pos`, `K_neg`: `u = K_pos z` if `z[l] > 0`, else `K_neg z`.
* **Polytopic plants:** instead of the top-level `A` / `B` (never together), give 1 to 64 `[[plant.vertices]]` tables,
  each with `A`, `B` and an optional `name`, all with the same `(NZ, NU)`. See `examples/servo_polytopic.toml`.
* **Validation:** these are errors (exit 2):
  * unknown keys, a dimension mismatch, NaN / Inf, a non-positive bound or an all-zero gain;
  * both `A`/`B` and vertices, neither, or an empty vertex list.

## Python

`tools/export_catctl.py` is stdlib-only (Python 3.8+). It accepts lists or NumPy arrays (anything with `.tolist()`) and
calls the `catctl` binary:

```python
import sys; sys.path.insert(0, "tools")
from export_catctl import write_plant_toml, check_controller, build_controller

write_plant_toml("plant.toml", "thermal", A, B, K, state_bounds=[20, 20], input_bounds=[1, 1])
r = check_controller("plant.toml", catctl_bin="./catctl")
print(r.exit_code, r.status, r.claim, r.rho_cl)        # 0 STRICT PASS Contraction 0.7685...
b = build_controller("plant.toml", "fw", lang="both", catctl_bin="./catctl")
print(b.cert["tier"], b.files)                         # Strict ['cert.json', 'controller.c', ...]
```

* `python3 tools/export_catctl.py --self-test --catctl ./catctl` runs an end-to-end check.
* `python3 tools/example_export.py` is a stable-vs-unstable example.
* The exporter writes single-model plants and `f64` builds.

## MCU footprint (Cortex-M4F)

Measured on the firmware emitted for each example by v0.2.0. The `f32` columns have not been re-measured for the
v0.2.2 direct tick, which is smaller C source (about 2.5 KB per example):

* **Toolchain:** target `thumbv7em-none-eabihf`, rustc 1.100.0, Apple clang 17.
* **C flags:** `-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -ffreestanding -ffp-contract=off`.
* **Sizes:** section sizes of the controller object from `llvm-size -A`.
* **Stack frames:**
  * C: from clang `-fstack-usage`, all `static`;
  * Rust: read exactly from the Thumb-2 prologues, with no dynamic stack allocation, indirect call or recursion.

In every row `.rodata`, `.data` and `.bss` are 0 B. `__aeabi_d*` counts the soft-float `f64` helpers the object calls.

| example | artifact | `.text` `f64` | `.text` `f32` | `controller_step` stack `f64` | `controller_step` stack `f32` | `__aeabi_d*` `f64` / `f32` |
|---|---|---:|---:|---:|---:|---:|
| `thermal_mimo` | C `-Os` | 806 | 522 | 192 | 80 | 2 / 0 |
| `thermal_mimo` | C `-O3` | 488 | 272 | 88 | 0 | 2 / 0 |
| `thermal_mimo` | Rust `opt-level=z` | 754 | 598 | 256 | 132 | 2 / 0 |
| `thermal_mimo` | Rust `opt-level=3` | 402 | 216 | 72 | 8 | 2 / 0 |
| `buck_pi` | C `-Os` | 1270 | 842 | 224 | 104 | 3 / 0 |
| `buck_pi` | C `-O3` | 448 | 300 | 80 | 0 | 3 / 0 |
| `buck_pi` | Rust `opt-level=z` | 1052 | 898 | 296 | 152 | 3 / 0 |
| `buck_pi` | Rust `opt-level=3` | 608 | 240 | 64 | 8 | 3 / 0 |
| `saturated_actuator` | C `-Os` | 3846 | 2518 | 304 | 136 | 4 / 0 |
| `saturated_actuator` | C `-O3` | 1008 | 656 | 120 | 0 | 4 / 0 |
| `saturated_actuator` | Rust `opt-level=z` | 2834 | 2534 | 360 | 184 | 5 / 0 |
| `saturated_actuator` | Rust `opt-level=3` | 930 | 608 | 104 | 8 | 5 / 0 |

* **No RAM statics.** The gains are immediates in `.text`, and the controller state is the caller's 4-value array. No
  artifact contains an allocator or `std` symbol.
* **Stack.**
  * A tick needs the `controller_tick` frame plus the `controller_step` frame. The `controller_tick` frame is 48 B
    (C `f64`), 32 B or 0 B (C `f32`), and 8 to 88 B (Rust).
  * A 0 B frame means clang kept everything in registers.
  * Stack used inside the soft-float helpers (`f64` only) is not included.
* **`f64` on Cortex-M4F runs in software.** The FPU is single precision, so the `f64` objects call `__aeabi_dadd` /
  `__aeabi_dmul` and so on. In a linked `f64` firmware, about 1.6 KB of `.text` is those routines. `--precision f32`
  runs on the FPU instead.
* **Undefined symbols in the `f32` objects:** none, or `__aeabi_memclr4` (C `-Os`), which zeroes the scratch slots.
* **Not measured:** cycle counts.

## Release verification

Every release is gated by an automated 107-test CI suite on Linux x86_64. It covers:

* strict C99 compilation (`-Wall -Wextra -Werror -pedantic`, and for `f32` also `-ffp-contract=off -Wdouble-promotion`);
* `#![no_std]` Rust (`-D warnings`);
* fail-closed refusal cases;
* bit-exact `y` and `s_next` parity of the emitted C99 and Rust with the certified controller (`f64`) and with its
  `f32` reference evaluation;
* a check that the `f32` rounding bound covers the observed deviation on random inputs;
* tampering cases for `catctl-verify`;
* `catctl-verify` on every built example.

## v0.2.2 limits

* **Dimensions and scope.** `NZ, NU <= 4`; full-state feedback only.
* **The plant model.** Plants are one nominal model or a polytope of up to 64 vertices. The polytope is only as good as
  its vertices: wide uncertainty can make a common quadratic contraction impossible even when every vertex is stable.
  For example, `buck_pi` with L and C +-10% is refused, while load R +-20% certifies.
* **Global saturation certificates.** `saturated_linear` is certified over every saturation pattern:
  * an open-loop-unstable plant is refused;
  * `rho_cl` is bounded below by the open-loop plant's own rate;
  * the saturation level is realized to at most 2 ulp of `L`.
  * With `--precision f64`, any saturated rail beyond `input_bounds` refuses the operating envelope. In
    `saturated_actuator` the realized `f64` rail is one ulp beyond `input_bounds = [6.0]`, so it gets no `f64`
    `invariant_radius`. With `--precision f32` the emitted rail is exactly `6.0f` and the envelope is certified
    (13.421). `servo_polytopic` clamps at 5.9 V and is certified in both.
* **The verifier fails closed on near-degenerate cells.** Example: `K = [[-0.8, 0.02], [0.01, -0.8]]` with
  `limits = [0.7, 0.7]` gives `FAIL` ("thin cone"), while nearby gains certify.
* **`f32`.**
  * Switched (`Select`) controllers are refused.
  * The ultimate bound holds while the state stays inside `state_bounds`. That is guaranteed when an `invariant_radius`
    is certified (the ball contains the ultimate bound), not otherwise.
  * `delta_u` also includes the net-vs-spec realization tolerance, which is checked on probe points rather than proved.
* **`catctl-verify`'s trust boundary.** It re-derives every bound from the witness.
  * With `--spec`, it also ties the plant, the bounds and the closed-loop modes to the spec, and floors `delta_u`.
  * For `f32` with `--spec`, it also checks `rails_f32 = fl_rz(limits)` and that every gain and rail constant in the
    firmware equals `fl(K)` / `fl_rz(L)`. It checks the constants, not the arithmetic around them. Without `--spec` it
    has no spec to compare against, so a changed constant with a matching updated hash is not detected.
  * It still takes from `catctl`: the controller cell rows of the envelope proof, `delta_u` above its floor, and the
    exact-origin proof.
* **Compile the emitted C with `-ffp-contract=off`, never `-ffast-math`.**
  * Bit-exactness covers every non-NaN value (including signed zeros and infinities).
  * A NaN result is a NaN on every platform, but its sign / payload bits are platform-defined (x86-64 generates
    `0xfff8…`, aarch64 `0x7ff8…`).
* **Not cryptographically signed.** `cert.json` is hash-bound, not signed; binaries carry no developer signature.

Planned: Ed25519 certificate signing.

## License

* **`catctl`:** binary evaluation license; see `LICENSE`. For commercial licensing or source-code audit access, open a
  GitHub Issue.
* **`catctl-verify`:** source and binary are licensed under `MIT OR Apache-2.0` at your option; see
  `catctl-verify/LICENSE-MIT` and `catctl-verify/LICENSE-APACHE`.
