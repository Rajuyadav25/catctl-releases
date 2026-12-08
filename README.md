# catctl — prebuilt binaries

`catctl` is a fail-closed stability verifier and compiler for embedded control loops. You describe a discrete-time plant
and a state-feedback controller in `plant.toml`. `catctl` certifies the closed loop (a proven common-norm contraction).
Only a strict certificate lets it emit bare-metal firmware: freestanding C99 and `#![no_std]` Rust, plus a `cert.json`
that binds the certificate to the exact spec and output files by SHA-256.

This repository holds the **prebuilt binaries** (GitHub Releases), the five examples, and a stdlib-only Python exporter.
It contains no source code. Source-code audit access and commercial licensing are available by inquiry (open a GitHub
Issue).

## Download and verify (v0.1.0)

Release assets: `catctl-v0.1.0-linux-x86_64.tar.gz`, `catctl-v0.1.0-macos-arm64.tar.gz`,
`catctl-v0.1.0-windows-x86_64.zip`, `SHA256SUMS.txt`.

**Linux (x86_64)**

```sh
BASE=https://github.com/Rajuyadav25/catctl-releases/releases/download/v0.1.0
curl -LO $BASE/catctl-v0.1.0-linux-x86_64.tar.gz
curl -LO $BASE/SHA256SUMS.txt
sha256sum --check --ignore-missing SHA256SUMS.txt     # catctl-v0.1.0-linux-x86_64.tar.gz: OK
tar -xzf catctl-v0.1.0-linux-x86_64.tar.gz
./catctl --version                                    # catctl 0.1.0
```

**macOS (Apple Silicon, arm64)**

```sh
BASE=https://github.com/Rajuyadav25/catctl-releases/releases/download/v0.1.0
curl -LO $BASE/catctl-v0.1.0-macos-arm64.tar.gz
curl -LO $BASE/SHA256SUMS.txt
shasum -a 256 --check --ignore-missing SHA256SUMS.txt # catctl-v0.1.0-macos-arm64.tar.gz: OK
tar -xzf catctl-v0.1.0-macos-arm64.tar.gz
./catctl --version                                    # catctl 0.1.0
```

**Windows (x86_64, PowerShell)**

```powershell
$Base = "https://github.com/Rajuyadav25/catctl-releases/releases/download/v0.1.0"
Invoke-WebRequest "$Base/catctl-v0.1.0-windows-x86_64.zip" -OutFile catctl-v0.1.0-windows-x86_64.zip
Invoke-WebRequest "$Base/SHA256SUMS.txt" -OutFile SHA256SUMS.txt
(Get-FileHash catctl-v0.1.0-windows-x86_64.zip -Algorithm SHA256).Hash.ToLower()
Select-String "windows-x86_64.zip" SHA256SUMS.txt      # the two hashes must match
Expand-Archive catctl-v0.1.0-windows-x86_64.zip -DestinationPath .
.\catctl.exe --version                                 # catctl 0.1.0
```

### Unsigned binaries (v0.1.0)

The v0.1.0 binaries are not signed with a platform developer certificate. Verify every download against
`SHA256SUMS.txt` before running it.

* **macOS:** the binary carries only the linker's ad-hoc code signature.
  * Downloading with `curl -LO` (as above) does not set the quarantine attribute, so it runs directly.
  * If you downloaded the archive in a web browser, clear the quarantine attribute with
    `xattr -d com.apple.quarantine ./catctl`, or allow it in System Settings -> Privacy & Security.
* **Windows:** Windows Defender SmartScreen may warn the first time you run `catctl.exe`, because v0.1.0 is unsigned.
  Verify the hash against `SHA256SUMS.txt` before choosing to run it.

## 60-second quickstart

Run these from the directory holding the extracted `catctl` and this repository's `examples/` (on Windows use
`.\catctl.exe`):

```sh
./catctl --version                                       # catctl 0.1.0

./catctl check examples/thermal_mimo.toml                # status: STRICT PASS ... rho_cl: 0.768541020   (exit 0)
./catctl build examples/thermal_mimo.toml --lang both --out fw
#   wrote fw/controller.rs, fw/controller.c, fw/controller.h, fw/cert.json (tier Strict)
cc -std=c99 -Wall -Wextra -Werror -pedantic -c fw/controller.c   # freestanding, no libc / libm, no heap

./catctl check examples/unstable_plant.toml              # status: FAIL ... no common norm: 1.055000 ...   (exit 1)
./catctl build examples/unstable_plant.toml --lang both --out fw_bad
#   build: REFUSED -- ...  build: nothing written to fw_bad                                         (exit 1)
```

Exit codes: `0` strict pass, `1` FAIL / weak tier / refused build, `2` invalid input. `catctl check --json` prints the
full report.

## Examples

Every example's comments spell out its model and assumptions. The certificate holds only inside the stated validity
envelope (`state_bounds`, `input_bounds`).

| example | plant | controller | `catctl check` | assumptions |
|---|---|---|---|---|
| `thermal_mimo.toml` | 2-zone coupled thermal plant, 1 s step (NZ = 2, NU = 2) | `linear`, `K = -2 I` | `STRICT PASS`, `rho_cl` 0.768541020, exit 0 | nominal model; \|dT\| <= 20 degC, \|u\| <= 1 (duty) |
| `buck_pi.toml` | averaged CCM buck 12 V -> 5 V, L = C = 100 u, R = 5 ohm, ZOH at 20 us, plus a scaled discrete integrator (NZ = 3, NU = 1) | `linear` voltage-only PI, Kp = 0.01, Ki = 0.012 | `STRICT PASS`, `rho_cl` 0.987730928, exit 0 | averaged CCM at nominal load, no PWM ripple / ESR / DCR / dead time; \|di_L\| <= 0.7 A keeps CCM; unsaturated PI, \|dd\| <= 0.4 |
| `saturated_actuator.toml` | DC servo (current, speed), ZOH at 1 ms, open-loop stable (NZ = 2, NU = 1) | `saturated_linear`, `K = [-0.3, -0.2]`, +-6 V | `STRICT PASS`, `rho_cl` 0.977466226 (all saturation regions), exit 0 | linear motor, no cogging or current limit; \|di\| <= 10 A, \|dw\| <= 200 rad/s |
| `unstable_plant.toml` | quadrotor pitch/roll hover, open-loop unstable | `linear`, `K = -0.1 I` (too weak) | `FAIL`, no common norm (1.055), exit 1 | refused: `build` writes nothing |
| `weak_switched.toml` | diag(1.2, 0.5), scalar input | `switched_linear` on `z1 > 0` | `WEAK PASS (refused by strict mode)`, `SwitchedHomogeneous`, exit 1 | discontinuous law: emitted only with `--allow-weak`, labelled `WEAK` |

The `buck_pi` and `saturated_actuator` matrices are zero-order-hold discretisations of the physical models described
in their comments. The derivation script lives in the private source repository.

## What is certified

For the plant `z+ = A z + B u` with the compiled controller `u = y(z)`, in deviation coordinates:

* the controller net's raw and reduced forms are proved equivalent (piecewise-linear extraction, LP-decided cells);
* a common quadratic norm `T`, with `rho_cl = max ||T A_cl T^-1||_2 < 1 - 1e-6` bounded rigorously in IEEE-754 over every
  controller cell;
* the claim:
  * `Contraction` holds when the closed-loop map is continuous;
  * `SwitchedHomogeneous` / `UltimateBound` are discontinuous, almost-everywhere claims;
* `exact_origin`: `F(0) = 0` and every closed-loop cell at the origin has a zero affine term.

| status | condition | `check` exit | `build` |
|---|---|---|---|
| `STRICT PASS` | `Contraction` + `ExactOrigin` + tier `Strict` | 0 | writes firmware |
| `WEAK PASS (refused by strict mode)` | `SwitchedHomogeneous` / `UltimateBound` (tier `Weak`) | 1 (0 with `--allow-weak`) | refused; with `--allow-weak`, emits code labelled `WEAK` |
| `FAIL` | anything else (no common norm, unproved equivalence, extraction refusal, realization mismatch) | 1 | refused, nothing written |
| invalid input | unreadable / malformed / out-of-range spec | 2 | 2 |

`cert.json` records:

* `catctl_version`, `tier`, `claim`, `rho_cl`, `invariant_radius`, `exact_origin`;
* `spec_sha256` and `outputs_sha256` (per emitted file);
* the net fingerprint and the step budget;
* an `assumptions` block (also in `check --json`):

```json
"assumptions": {
  "contraction_margin": 1e-06,
  "ieee754_note": "Bit-exactness assumes IEEE-754 f64 compilation; do not compile emitted C99 with -ffast-math.",
  "model_scope": "nominal_single_point",
  "precision": "f64",
  "state_feedback": "full_state"
}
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

* `kind = "saturated_linear"`, `K`, `limits = [...]`: `u_m = clamp((K z)_m, -limits[m], limits[m])`.
* `kind = "switched_linear"`, `switch_state = l`, `K_pos`, `K_neg`: `u = K_pos z` if `z[l] > 0`, else `K_neg z`.
* Unknown keys, a dimension mismatch, NaN / Inf, a non-positive bound or an all-zero gain is an error (exit 2).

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

## MCU footprint (Cortex-M4F)

Measured on the firmware emitted for `examples/thermal_mimo.toml`:

* target `thumbv7em-none-eabihf`, rustc 1.100.0, Apple clang 17;
* section sizes from `llvm-size -A`.

| artifact | `.text` | `.rodata` | `.data` | `.bss` | `controller_step` stack (`-fstack-usage`) | undefined symbols |
|---|---:|---:|---:|---:|---:|---|
| Rust `controller.rs` object, `-C opt-level=z` | 1188 | 0 | 0 | 0 | not measured | `__aeabi_dadd/dsub/dmul/dcmpeq`, `__aeabi_memcpy/memcpy8` |
| Rust `controller.rs` object, `-C opt-level=3` | 690 | 0 | 0 | 0 | not measured | `__aeabi_dadd/dmul/dcmpeq`, `__aeabi_memclr8` |
| Rust linked firmware, `opt-level=z` | 3862 | 0 | 0 | 0 | not measured | none |
| Rust linked firmware, `opt-level=3` | 2728 | 0 | 0 | 0 | not measured | none |
| C `controller.c` object, clang `-Os` | 1490 | 0 | 0 | 0 | 1760 B, `static` | `__aeabi_dadd/dsub/dmul/dcmpeq` |
| C `controller.c` object, clang `-O3` | 760 | 0 | 0 | 0 | 144 B, `static` | `__aeabi_dadd/dmul/dcmpeq` |

Static stack frames of the emitted C for all three passing examples (Apple clang 17, `-fstack-usage`, same target and
flags; bytes from the `.su` files):

| example | `controller_step` `-Os` | `controller_step` `-O3` | `controller_tick` (calls `controller_step`) | `controller_init` |
|---|---:|---:|---:|---:|
| `thermal_mimo` | 1760 B, `static` | 144 B, `static` | 48 B, `static` | 0 B, `static` |
| `buck_pi` | 2544 B, `static` | 2544 B, `static` | 48 B, `static` | 0 B, `static` |
| `saturated_actuator` | 7304 B, `static` | 7704 B, `static` | 48 B, `static` | 0 B, `static` |

`clang -fstack-usage` measures the emitted controller function's own static stack frame. It excludes stack used inside
the soft-float `f64` runtime helpers (`compiler-rt` / `libgcc`), and execution cycle counts remain unmeasured in v0.1.0.

The C objects were built with `-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -ffreestanding -ffp-contract=off`.

* **No RAM statics.** There is no `.rodata`, `.data` or `.bss`; the controller state is the caller's 4-double array. No
  artifact contains an allocator or `std` symbol.
* **Stack is the RAM cost.** Every frame is bounded (`static`: no VLAs, `alloca` or recursion). `controller_step` keeps
  its per-tick message arrays on the stack, so the frame grows with the controller's size: from 144 B up to about 7.7 KB
  for the saturated controller. A tick needs the `controller_tick` frame plus the `controller_step` frame. Size the task
  stack accordingly.
* **Software f64.** The Cortex-M4F FPU is single precision, so f64 runs in software (`__aeabi_dadd` / `__aeabi_dmul`).
  * "Linked firmware" is the controller plus a 10-line `no_std` shim, linked with `--gc-sections`. It includes those
    routines; about 1.6 KB of its `.text` is `__adddf3` (864 B) and `__muldf3` (792 B).
  * The object rows exclude them.
* **Not measured:** stack frames of the Rust output, stack inside the soft-float helpers, and cycle counts.

## Release verification

Every release is gated by an automated 83-test Linux x86_64 CI suite. It covers strict C99 compilation
(`-Wall -Wextra -Werror -pedantic`), `#![no_std]` Rust (`-D warnings`), fail-closed refusal cases, and bit-exact parity
between the emitted code and the certified controller.

## v0.1.0 limits

* **Dimensions and scope.** `NZ, NU <= 4`; full-state feedback; one nominal plant model (`nominal_single_point`). No
  polytopic uncertainty yet.
* **Global saturation certificates.** `saturated_linear` is certified over every saturation pattern:
  * an open-loop-unstable plant is refused;
  * `rho_cl` is bounded below by the open-loop plant's own rate;
  * the saturation level is realized to at most 2 ulp of `L`;
  * no `invariant_radius` is reported.
* **The verifier fails closed on near-degenerate cells.** Example: `K = [[-0.8, 0.02], [0.01, -0.8]]` with
  `limits = [0.7, 0.7]` gives `FAIL` ("thin cone"), while nearby gains certify.
* **f64 only.** Compile the emitted C with `-ffp-contract=off` and never `-ffast-math`.
  * Bit-exactness covers every non-NaN value (including signed zeros and infinities).
  * A NaN result is a NaN on every platform, but its sign / payload bits are platform-defined (x86-64 generates
    `0xfff8…`, aarch64 `0x7ff8…`).
* **Not cryptographically signed.** `cert.json` is hash-bound, not signed; binaries carry no developer signature.

Planned for v0.2: `f32` FPU emission with quantization bounds, polytopic plant uncertainty, and Ed25519 certificate
signing.

## License

Binary evaluation license; see `LICENSE`. For commercial licensing or source-code audit access, open a GitHub Issue.
