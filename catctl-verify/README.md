# catctl-verify

A small standalone checker for the `cert.json` that `catctl build` writes. It re-derives every number that a passing
certificate claims, from the `witness` that the certificate exports. It depends only on `serde`, `serde_json` and
`sha2`, and contains no catctl code: one library file of about 680 lines, written to be audited in one sitting.

```sh
catctl-verify path/to/cert.json                # exit 0 = PASS, 1 = FAIL, 2 = usage / unreadable input
catctl-verify path/to/cert.json --no-files     # skip the SHA-256 checks of the emitted files
catctl-verify path/to/cert.json --allow-weak   # accept a Weak-tier certificate (its contraction is still checked)
```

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
  * the envelope with the input bounds shrunk by `delta_u`. The ball must contain the ultimate bound.

  The exported values must equal the recomputation exactly.
* **Files.** Every file listed in `outputs_sha256` must sit next to `cert.json` and have that SHA-256.

## Trust boundary

These inputs are taken from the witness, not re-derived:

* **The exported mode matrices `A_cl` and the controller cell rows.** They come from catctl's piecewise-linear
  extraction of the controller net in closed loop with the plant vertices.
* **`delta_u`.** It comes from catctl's forward error analysis of the emitted `f32` program.
* **The exact-origin equilibrium proof and the net-vs-spec realization check.**

The spectral-norm upper bound is a port of catctl's, including its fixed floating-point safety margin for the Jacobi
sweep.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.
