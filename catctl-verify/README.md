# catctl-verify

A small standalone checker for the `cert.json` that `catctl build` writes. It re-derives every number that a passing
certificate claims, from the `witness` that the certificate exports. It depends only on `serde`, `serde_json` and
`sha2` and `toml`, and contains no catctl code: one library file of about 1,000 lines, written to be audited in one
sitting.

```sh
catctl-verify path/to/cert.json                            # exit 0 = PASS, 1 = FAIL, 2 = usage / unreadable input
catctl-verify path/to/cert.json --spec path/to/plant.toml  # also check the certificate against the spec (recommended)
catctl-verify path/to/cert.json --no-files                 # verify the mathematics only, not the emitted files
catctl-verify path/to/cert.json --allow-weak               # accept a Weak-tier certificate (its contraction is still checked)
```

`--spec` also accepts `--spec=plant.toml`, in any position.

## What it checks independently

* **Contraction.** For the exported upper-triangular scaling `T` and every exported closed-loop mode `A_k`, it bounds
  `||T A_k T^-1||_2` from above in IEEE-754 arithmetic. The bound accounts for the rounding of every product, the
  inverse residual of `T`, and the exported formation error of `A_k`. The maximum must be below `1 - 1e-6`, and the
  certificate's `rho_cl` may not be smaller than it.
* **Operating envelope.** When `invariant_radius` is claimed, it recomputes a rigorous lower bound on the radius of the
  `T`-ball where every state bound holds, and every input bound holds in every controller cell. Saturated rails must lie
  within their bounds. The claimed radius may not exceed the recomputed one.
* **f32 rounding bound.** For a `precision: "f32"` certificate, the exported actuator deviation bound `delta_u` enters
  the plant as `B delta`. It recomputes:
  * `eps_t = max_v sum_m delta_u[m] ||T [B_v e_m; 0]||_2` over every plant vertex;
  * the ultimate bound `eps_t / (1 - rho)`, and the per-state bounds;
  * the `error_tol` gate;
  * the envelope with the input bounds shrunk by `delta_u`. The ball must contain the ultimate bound. Witness version 2
    (`codegen: "direct"`): an actuator whose exported binary32 rail `rails_f32[m]` lies within `input_bounds[m]` is
    clamped by the firmware for every input, so its cell rows impose no cap.

  The exported values must equal the recomputation exactly.
* **Files.** `outputs_sha256` must list the emitted files. A missing or empty list fails unless you pass `--no-files`.
  The list fails on any of:
  * a duplicate name;
  * an absolute path, a directory component, `..` or a hidden file;
  * `controller.c` without `controller.h`, or the reverse.

  Every listed file must sit next to `cert.json` and have that SHA-256.
* **A non-trivial `f32` controller has non-zero rounding error.** An `f32` certificate whose `delta_u` is identically
  zero is refused, unless every exported mode equals an open-loop plant matrix.

## `--spec <plant.toml>`

With the `plant.toml` the certificate was built from, `catctl-verify` also checks:

* **Integrity.** The SHA-256 of the spec file's bytes equals the certificate's `spec_sha256`.
* **Plant and bounds.** The spec is parsed independently of catctl (unknown keys are refused). Its plant vertices
  `(A_v, B_v)` must equal the witness bit for bit, and so must its `state_bounds` / `input_bounds`, wherever the
  witness records them.
* **Mode completeness.** It re-derives the closed-loop matrices `[[A_v + B_v G, 0], [0, 0]]` that the controller
  requires on every plant vertex, where `G` is the gain in each controller mode:
  * `linear`: `K`;
  * `switched_linear`: `K_pos` and `K_neg`;
  * `saturated_linear`: `K` with the saturated rows zeroed, for every saturation pattern. A pattern is required when the
    checker can exhibit a point of it, which is every pattern when `K` has full row rank.

  Every required matrix must be among the exported modes, to a relative 1e-12 (the controller net realizes the gain to a
  few ulps). Every exported mode must be one of the candidates. `distinct_modes` must match. A mode can therefore
  not be dropped or replaced.
* **f32 floor.** Rounding the input (`|z_i| <= state_bounds[i]`) and the gain to `f32` alone causes an error of at least
  `|K_mi| 2^-24 state_bounds[i]` per actuator, and catctl's `delta_u[m]` always includes that term.
  * The checker requires `delta_u[m] >= max_i max(0.5 |K_mi - f32(K_mi)|, 0.25 2^-24 |K_mi|) state_bounds[i]`, a strict
    floor below catctl's value. For direct codegen the floor also includes the rail error `L_m - fl_rz(L_m)`. On the
    shipped examples catctl's `delta_u` is 8 to 24 times the floor.
  * So a shrunken `delta_u` is refused, even when `eps_t` and the ultimate bounds were recomputed consistently with it.
* **Rails (direct f32).** `rails_f32` must equal `fl_rz(limits)` (the largest binary32 `<= L`) bit for bit.
* **Firmware constants (direct f32).** It parses every `static const float CONTROLLER_*` in `controller.c` (C99 hex
  float literal, parsed exactly) and every `const *: f32 = f32::from_bits(..)` in `controller.rs` that `outputs_sha256`
  lists. There must be exactly one `K_m_j` per non-zero `fl(K[m][j])` and one `L_m` per rail, each bit-equal to
  `fl(K)` / `fl_rz(L)` of the spec and used in the tick, and no other float constant. A perturbed constant fails even
  when its file hash in `cert.json` was updated to match. With `--no-files` this check is skipped and says so.

## Trust boundary

**Without `--spec`,** these are taken from the witness:

* the exported mode matrices `A_cl`, the controller cell rows and the plant vertices;
* `delta_u`.

The checker re-derives every bound from them, but cannot tell whether they belong to the controller and plant you
intended.

**`--spec` closes:**

* a substituted or edited spec (hash);
* a plant or bounds that differ from the spec;
* dropped, added or altered closed-loop modes (completeness against the spec's plant and gains);
* a `delta_u` below the unavoidable `f32` quantization error;
* (direct f32) a rail or gain constant in the firmware, or a `rails_f32` entry, that differs from the spec's `fl(K)` /
  `fl_rz(L)`.

**What remains outside the checker, even with `--spec`:**

* **The controller cell rows used by the operating-envelope proof,** including the affine terms of saturated cells.
* **`delta_u` above its floor.** It comes from catctl's forward error analysis of the emitted `f32` program, which the
  checker does not repeat.
* **The exact-origin equilibrium proof.**
* **The arithmetic of the emitted tick beyond its constants.** With `--spec` the gain and rail constants are checked;
  the operation order, signs and clamp statements are not parsed. catctl's bit-exact parity tests cover those.
  Without `--spec`, `rails_f32` (which lifts the input-bound cap of a clamped actuator) is trusted like the modes.

The spectral-norm upper bound is a port of catctl's, including its fixed floating-point safety margin for the Jacobi
sweep.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.
