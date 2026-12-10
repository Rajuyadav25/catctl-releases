//! `catctl-verify`: a standalone checker for the `cert.json` that `catctl build` writes (witness version 1).
//!
//! It depends only on `serde`, `serde_json` and `sha2`, never on catctl, and re-derives every number it accepts:
//!
//! 1. **Contraction.** For the exported upper-triangular scaling `T` and every exported closed-loop mode `A_k` (with the
//!    exported Frobenius bound `e_k` on the error of forming `A_k`), it bounds `||T A_k T^-1||_2` from above in IEEE-754
//!    arithmetic (`similarity_norm_upper`) and requires `max_k < 1 - 1e-6`. The certificate's `rho_cl` may not be
//!    smaller than this bound.
//! 2. **Operating envelope.** If `invariant_radius` is claimed, it recomputes a rigorous lower bound on the radius `r`
//!    of the ball `{ xi : ||T xi||_2 <= r }` on which every state bound and, in every controller cell, every input bound
//!    holds (`envelope_radius`). The claim may not exceed it.
//! 3. **f32 rounding.** For a `precision: "f32"` certificate, the exported actuator deviation bound `delta_u` enters the
//!    plant as `B delta`: it recomputes `eps_t = max_v sum_m delta_u[m] ||T [B_v e_m; 0]||_2`, the ultimate bound
//!    `eps_t / (1 - rho)` and the per-state bounds, which the certificate may not understate; checks `error_tol`; and
//!    shrinks the input bounds by `delta_u` and requires the envelope radius to contain the ultimate bound.
//! 4. **Files.** `outputs_sha256` must list the emitted files (non-empty, no duplicate or unsafe names, `controller.c`
//!    and `controller.h` together); every listed file (next to `cert.json`) must exist and have that SHA-256.
//! 5. **With `--spec <plant.toml>`:** the spec's SHA-256 must equal `spec_sha256`; its plant vertices and bounds must equal
//!    the witness; every closed-loop matrix the spec requires (each vertex with the controller's gain in every mode that
//!    can occur: one for `linear`, both branches for `switched_linear`, every saturation pattern that has a cell for
//!    `saturated_linear`) must be among the exported modes, and every exported mode must be one of them; and for `f32`,
//!    every `delta_u[m]` must be at least the rounding error that quantizing the input and the gain alone cause.
//!
//! Trust boundary (NOT re-derived here): without `--spec`, that the exported modes and cell rows are the ones of the
//! controller net and the plant vertices (catctl's piecewise-linear extraction); with `--spec`, the modes are checked
//! against the spec's plant and gains (to a relative 1e-12), but the cell rows of the envelope proof still are not. Also
//! not re-derived: the exact-origin equilibrium, the net-vs-spec realization check, that the emitted firmware realizes
//! the spec, and `delta_u` itself (catctl's forward error analysis of the emitted f32 program); `--spec` only enforces a
//! lower floor on it. The spectral-norm bound is a port of catctl's (`spectral_norm_upper`), including its fixed
//! floating-point safety margin for the Jacobi sweep.

use serde::de::{Deserializer, MapAccess, Visitor};
use serde::Deserialize;
use sha2::{Digest, Sha256};
use std::io::Write;
use std::path::Path;

/// The only contraction margin this checker accepts (catctl's `CL_MARGIN`).
pub const MARGIN: f64 = 1e-6;
/// Unit roundoff of f64.
const U: f64 = f64::EPSILON * 0.5;

type Mat = Vec<Vec<f64>>;

// ------------------------------------------------------------------------------------------------- cert.json schema

#[derive(Deserialize)]
struct Cert {
    certified: bool,
    tier: String,
    claim: String,
    rho_cl: Option<f64>,
    invariant_radius: Option<f64>,
    plant_vertices: Option<usize>,
    distinct_modes: Option<usize>,
    spec_sha256: Option<String>,
    outputs_sha256: Option<FileList>,
    assumptions: Option<Assumptions>,
    witness: Option<Witness>,
}

/// `outputs_sha256` as written, in order and WITH duplicate names (a JSON object with a repeated key would silently
/// collapse into a map).
struct FileList(Vec<(String, String)>);

impl<'de> Deserialize<'de> for FileList {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        struct V;
        impl<'de> Visitor<'de> for V {
            type Value = FileList;
            fn expecting(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
                f.write_str("a map from file name to SHA-256 hex")
            }
            fn visit_map<A: MapAccess<'de>>(self, mut a: A) -> Result<FileList, A::Error> {
                let mut v = Vec::new();
                while let Some(kv) = a.next_entry::<String, String>()? {
                    v.push(kv);
                }
                Ok(FileList(v))
            }
        }
        d.deserialize_map(V)
    }
}

#[derive(Deserialize)]
struct Assumptions {
    contraction_margin: f64,
    precision: Option<String>,
}

#[derive(Deserialize)]
struct Witness {
    witness_version: u32,
    n_dim: usize,
    contraction_margin: f64,
    scaling_t: Mat,
    modes: Vec<Mode>,
    plant_vertices: Vec<Vertex>,
    envelope_witness: Option<Envelope>,
    rounding_bound: Option<Rounding>,
}

#[derive(Deserialize)]
struct Rounding {
    precision: String,
    delta_u: Vec<f64>,
    eps_t: f64,
    ultimate_bound_t: f64,
    ultimate_bound_state: Vec<f64>,
    error_tol: Option<f64>,
}

#[derive(Deserialize)]
struct Mode {
    a_cl: Mat,
    form_err_f: f64,
}

#[derive(Deserialize)]
struct Vertex {
    a: Mat,
    b: Mat,
}

#[derive(Deserialize)]
struct Envelope {
    state_bounds: Vec<f64>,
    input_bounds: Vec<f64>,
    actuator_rows: Vec<Row>,
}

/// In controller cell `cell_index`: `u_actuator = gain * (y_row . xi + d_const)`.
#[derive(Deserialize)]
struct Row {
    cell_index: usize,
    actuator: usize,
    y_row: Vec<f64>,
    gain: f64,
    d_const: f64,
    d_err: f64,
}

// ------------------------------------------------------------------------------------------------- public API

#[derive(Debug, Clone, Copy, Default)]
pub struct Options {
    /// Skip the `outputs_sha256` file checks.
    pub no_files: bool,
    /// Accept a `Weak` tier certificate (its contraction bound is still verified).
    pub allow_weak: bool,
}

/// What was verified.
#[derive(Debug, Clone)]
pub struct Report {
    pub tier: String,
    pub verified_rho: f64,
    pub modes: usize,
    pub r_verified: Option<f64>,
    /// `f32` certificates: the recomputed `(eps_t, ultimate_bound_t)`.
    pub rounding: Option<(f64, f64)>,
    pub files: Vec<String>,
    /// With `--spec`: what was checked against the spec.
    pub spec: Option<SpecReport>,
}

/// The `--spec` checks: the spec hash matched, `vertices` plant vertices and the bounds matched, `required_modes`
/// (vertex, mode) matrices were found among the exported modes, and (f32) the per-actuator `delta_u` floor.
#[derive(Debug, Clone)]
pub struct SpecReport {
    pub vertices: usize,
    pub required_modes: usize,
    pub delta_u_floor: Option<Vec<f64>>,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Error {
    /// The input could not be read or is not a catctl `cert.json` (exit 2).
    Usage(String),
    /// The certificate does not verify (exit 1).
    Fail(String),
}

fn fail<T>(msg: impl Into<String>) -> Result<T, Error> {
    Err(Error::Fail(msg.into()))
}

/// Verify a `cert.json` file; output files are looked up in its directory.
pub fn verify_file(path: &Path, opts: Options) -> Result<Report, Error> {
    verify_file_with_spec(path, opts, None)
}

/// Verify a `cert.json` file, and (when `spec` is given) the certificate against that `plant.toml`.
pub fn verify_file_with_spec(path: &Path, opts: Options, spec: Option<&Path>) -> Result<Report, Error> {
    let text = std::fs::read_to_string(path).map_err(|e| Error::Usage(format!("cannot read {}: {e}", path.display())))?;
    let raw = match spec {
        None => None,
        Some(p) => Some(std::fs::read(p).map_err(|e| Error::Usage(format!("cannot read spec {}: {e}", p.display())))?),
    };
    let dir = path.parent().unwrap_or(Path::new("."));
    verify_json_with_spec(&text, dir, opts, raw.as_deref())
}

/// Verify the text of a `cert.json` (files in `outputs_sha256` are resolved against `dir`).
pub fn verify_json(text: &str, dir: &Path, opts: Options) -> Result<Report, Error> {
    verify_json_with_spec(text, dir, opts, None)
}

/// `verify_json`, plus the `--spec` checks against the raw bytes of a `plant.toml`.
pub fn verify_json_with_spec(text: &str, dir: &Path, opts: Options, spec: Option<&[u8]>) -> Result<Report, Error> {
    let cert: Cert = serde_json::from_str(text).map_err(|e| Error::Usage(format!("not a catctl cert.json: {e}")))?;
    if !cert.certified {
        return fail("certified is false");
    }
    match (cert.tier.as_str(), cert.claim.as_str()) {
        ("Strict", "Contraction") => {}
        ("Weak", "SwitchedHomogeneous" | "UltimateBound") if opts.allow_weak => {}
        ("Weak", _) => return fail(format!("tier Weak ({}) refused (pass --allow-weak)", cert.claim)),
        (t, c) => return fail(format!("tier {t} / claim {c} is not a passing certificate")),
    }
    let w = cert.witness.as_ref().ok_or(Error::Fail("no witness in cert.json".into()))?;
    if w.witness_version != 1 {
        return fail(format!("unsupported witness_version {}", w.witness_version));
    }
    if w.contraction_margin != MARGIN || cert.assumptions.as_ref().is_some_and(|a| a.contraction_margin != MARGIN) {
        return fail(format!("contraction margin must be {MARGIN:e}"));
    }
    let precision = cert.assumptions.as_ref().and_then(|a| a.precision.clone()).unwrap_or_else(|| "f64".into());
    match (precision.as_str(), &w.rounding_bound) {
        ("f64", None) => {}
        ("f32", Some(r)) if r.precision == "f32" => {}
        ("f32", None) => return fail("precision f32 without a rounding_bound"),
        (p, _) => return fail(format!("unsupported precision {p:?} / rounding_bound combination")),
    }
    let n = w.n_dim;
    let t = &w.scaling_t;
    if n == 0 || !is_square(t, n) || !finite(t) {
        return fail(format!("scaling_t is not a finite {n} x {n} matrix"));
    }
    if (0..n).any(|i| (0..i).any(|j| t[i][j] != 0.0) || t[i][i] == 0.0) {
        return fail("scaling_t is not upper triangular with a non-zero diagonal");
    }
    if w.plant_vertices.is_empty() || cert.plant_vertices.is_some_and(|p| p != w.plant_vertices.len()) {
        return fail("plant_vertices missing or inconsistent");
    }
    for (j, v) in w.plant_vertices.iter().enumerate() {
        let nz = v.a.len();
        if nz == 0 || nz >= n || !is_square(&v.a, nz) || !finite(&v.a) || v.b.len() != nz || !finite(&v.b) || v.b.iter().any(|r| r.len() != v.b[0].len()) {
            return fail(format!("plant vertex {j} is malformed"));
        }
    }
    if w.modes.is_empty() {
        return fail("witness has no modes");
    }
    // A non-trivial f32 controller over a non-empty state box cannot be free of rounding error.
    if let Some(rb) = &w.rounding_bound {
        let nz = w.plant_vertices[0].a.len();
        let trivial = w.modes.iter().all(|m| w.plant_vertices.iter().any(|v| (0..nz).all(|i| (0..nz).all(|j| m.a_cl.get(i).and_then(|r| r.get(j)) == Some(&v.a[i][j])))));
        if !trivial && rb.delta_u.iter().all(|d| *d == 0.0) {
            return fail("f32 rounding bound: delta_u is identically zero for a non-trivial f32 controller (impossible)");
        }
    }
    let spec_report = match spec {
        None => None,
        Some(raw) => Some(check_spec(&cert, w, raw).map_err(|e| Error::Fail(format!("--spec: {e}")))?),
    };
    // 1. Contraction.
    let x = inv_upper(t).ok_or(Error::Fail("T is singular (back substitution failed)".into()))?;
    let mut verified_rho = 0.0f64;
    for (k, m) in w.modes.iter().enumerate() {
        if !is_square(&m.a_cl, n) || !finite(&m.a_cl) || !(m.form_err_f.is_finite() && m.form_err_f >= 0.0) {
            return fail(format!("mode {k} is malformed (a_cl must be finite {n} x {n}, form_err_f finite >= 0)"));
        }
        let rho = similarity_norm_upper(t, &x, &m.a_cl, m.form_err_f);
        if !rho.is_finite() {
            return fail(format!("mode {k}: no finite bound on ||T A T^-1|| (inverse residual >= 0.5?)"));
        }
        verified_rho = verified_rho.max(rho);
    }
    if !(verified_rho < 1.0 - MARGIN) {
        return fail(format!("verified rho {verified_rho} is not < 1 - {MARGIN:e}"));
    }
    match cert.rho_cl {
        Some(r) if r >= verified_rho => {}
        r => return fail(format!("cert rho_cl {r:?} understates the verified bound {verified_rho}")),
    }
    // 3. f32 rounding: eps_t, the ultimate bound and the per-state bounds may not be understated.
    let rounding = match &w.rounding_bound {
        None => None,
        Some(rb) => Some(verify_rounding(t, &x, &w.plant_vertices, rb, verified_rho).map_err(|e| Error::Fail(format!("f32 rounding bound: {e}")))?),
    };
    // 2. Operating envelope (with f32: input bounds shrunk by delta_u, and the ball must contain the ultimate bound).
    let r_verified = match cert.invariant_radius {
        None => None,
        Some(claimed) => {
            let env = w.envelope_witness.as_ref().ok_or(Error::Fail("invariant_radius claimed without envelope_witness".into()))?;
            let du = w.rounding_bound.as_ref().map(|r| r.delta_u.as_slice());
            let r = envelope_radius(t, &x, env, du).map_err(|e| Error::Fail(format!("operating envelope: {e}")))?;
            if !(claimed <= r) {
                return fail(format!("invariant_radius {claimed} overstates the verified bound {r}"));
            }
            if let Some((_, ub)) = rounding {
                if !(r >= ub) {
                    return fail(format!("verified radius {r} does not contain the f32 ultimate bound {ub}"));
                }
            }
            Some(r)
        }
    };
    // 3. Files.
    let mut files = Vec::new();
    if !opts.no_files {
        let list = cert.outputs_sha256.as_ref().map(|l| l.0.as_slice()).unwrap_or(&[]);
        if list.is_empty() {
            return fail("outputs_sha256 lists no emitted files (pass --no-files to verify the mathematics only)");
        }
        let names: Vec<&str> = list.iter().map(|(n, _)| n.as_str()).collect();
        for (i, n) in names.iter().enumerate() {
            if names[..i].contains(n) {
                return fail(format!("outputs_sha256 lists {n:?} twice"));
            }
        }
        if names.contains(&"controller.c") != names.contains(&"controller.h") {
            return fail("outputs_sha256 must list controller.c and controller.h together");
        }
        for (name, want) in list {
            // Flat file names only: no absolute path, no directory component, no `..`, no hidden file.
            if name.is_empty() || name.starts_with('.') || name.contains(['/', '\\', ':']) || name.split(['/', '\\']).any(|c| c == "..") {
                return fail(format!("refusing output file name {name:?}"));
            }
            let bytes = std::fs::read(dir.join(name)).map_err(|e| Error::Fail(format!("{name}: {e}")))?;
            let got: String = Sha256::digest(&bytes).iter().map(|b| format!("{b:02x}")).collect();
            if !got.eq_ignore_ascii_case(want) {
                return fail(format!("{name}: SHA-256 {got} != {want}"));
            }
            files.push(name.clone());
        }
    }
    // f32 with --spec: delta_u may not be below the rounding that quantizing the input and the gain alone cause.
    if let (Some(sr), Some(rb)) = (&spec_report, &w.rounding_bound) {
        if let Some(floor) = &sr.delta_u_floor {
            for (m, (d, f)) in rb.delta_u.iter().zip(floor).enumerate() {
                if d < f {
                    return fail(format!("--spec: delta_u[{m}] = {d:e} is below the unavoidable f32 quantization floor {f:e}"));
                }
            }
        }
    }
    Ok(Report { tier: cert.tier, verified_rho, modes: w.modes.len(), r_verified, rounding, files, spec: spec_report })
}

/// The command line: `catctl-verify <cert.json> [--no-files] [--allow-weak]`. Returns the exit code (0 pass, 1 fail,
/// 2 usage / unreadable input).
pub fn run(args: &[String], out: &mut dyn Write) -> i32 {
    const USAGE: &str = "usage: catctl-verify <cert.json> [--spec <plant.toml>] [--no-files] [--allow-weak]";
    let mut opts = Options::default();
    let (mut path, mut spec): (Option<String>, Option<String>) = (None, None);
    let mut it = args.iter();
    while let Some(a) = it.next() {
        let set_spec = |spec: &mut Option<String>, v: Option<&String>| -> bool {
            match v {
                Some(v) if spec.is_none() && !v.is_empty() => {
                    *spec = Some(v.clone());
                    true
                }
                _ => false,
            }
        };
        let ok = match a.as_str() {
            "--no-files" => { opts.no_files = true; true }
            "--allow-weak" => { opts.allow_weak = true; true }
            "--spec" => set_spec(&mut spec, it.next()),
            s if s.starts_with("--spec=") => set_spec(&mut spec, Some(&s["--spec=".len()..].to_string())),
            "-h" | "--help" => {
                let _ = writeln!(out, "{USAGE}");
                return 0;
            }
            s if s.starts_with('-') || path.is_some() => false,
            s => { path = Some(s.to_string()); true }
        };
        if !ok {
            let _ = writeln!(out, "catctl-verify: usage error: unexpected or incomplete argument {a:?}\n{USAGE}");
            return 2;
        }
    }
    let Some(path) = path else {
        let _ = writeln!(out, "{USAGE}");
        return 2;
    };
    match verify_file_with_spec(Path::new(&path), opts, spec.as_deref().map(Path::new)) {
        Ok(r) => {
            let _ = writeln!(out, "catctl-verify {}: PASS ({path})", env!("CARGO_PKG_VERSION"));
            let _ = writeln!(out, "  tier: {} | verified rho: {:?} (< 1 - {MARGIN:e}) over {} modes", r.tier, r.verified_rho, r.modes);
            let _ = writeln!(out, "  operating envelope: {}", r.r_verified.map_or("not claimed".into(), |v| format!("r_verified {v:?}")));
            if let Some((eps, ub)) = r.rounding {
                let _ = writeln!(out, "  f32 rounding: eps_t verified {eps:e}, ultimate bound (T-norm) verified {ub:e}");
            }
            if let Some(sr) = &r.spec {
                let _ = writeln!(out, "  spec: SHA-256 matches; {} plant vertices and the bounds match; all {} required (vertex, mode) matrices present{}", sr.vertices, sr.required_modes,
                                 sr.delta_u_floor.as_ref().map_or(String::new(), |f| format!("; delta_u above its f32 quantization floor {f:?}")));
            }
            let _ = writeln!(out, "  files: {}", if opts.no_files { "not checked (--no-files)".into() } else { format!("{} SHA-256 verified ({})", r.files.len(), r.files.join(", ")) });
            let _ = writeln!(out, "  trust boundary: independently verified matrix contraction, operating envelope, and file hashes against exported mode witness");
            0
        }
        Err(Error::Fail(e)) => {
            let _ = writeln!(out, "catctl-verify: FAIL ({path}): {e}");
            1
        }
        Err(Error::Usage(e)) => {
            let _ = writeln!(out, "catctl-verify: error: {e}");
            2
        }
    }
}

// ------------------------------------------------------------------------------------------------- arithmetic

/// `gamma(n) = n u / (1 - n u)`: bound on the relative error of an n-term floating-point dot product.
fn gamma(n: usize) -> f64 {
    let nu = n as f64 * U;
    nu / (1.0 - nu)
}

fn is_square(m: &Mat, n: usize) -> bool {
    m.len() == n && m.iter().all(|r| r.len() == n)
}

fn finite(m: &Mat) -> bool {
    m.iter().flatten().all(|v| v.is_finite())
}

/// Matrix product in the same operation order as catctl (zero entries of `a` skipped).
fn mul(a: &Mat, b: &Mat) -> Mat {
    let (n, p) = (a.len(), b[0].len());
    let mut c = vec![vec![0.0; p]; n];
    for i in 0..n {
        for k in 0..b.len() {
            let aik = a[i][k];
            if aik == 0.0 {
                continue;
            }
            for j in 0..p {
                c[i][j] += aik * b[k][j];
            }
        }
    }
    c
}

fn abs_m(a: &Mat) -> Mat {
    a.iter().map(|r| r.iter().map(|v| v.abs()).collect()).collect()
}

fn frob(a: &Mat) -> f64 {
    a.iter().flatten().map(|v| v * v).sum::<f64>().sqrt()
}

/// Inverse of an upper-triangular matrix by back substitution (`None` on a zero pivot or a non-finite result).
fn inv_upper(t: &Mat) -> Option<Mat> {
    let n = t.len();
    let mut x = vec![vec![0.0f64; n]; n];
    for c in 0..n {
        for i in (0..n).rev() {
            if !(t[i][i].abs() > 0.0) {
                return None;
            }
            let mut s = if i == c { 1.0 } else { 0.0 };
            for k in (i + 1)..n {
                s -= t[i][k] * x[k][c];
            }
            x[i][c] = s / t[i][i];
        }
    }
    finite(&x).then_some(x)
}

/// Upper bound on `||M||_2`: the minimum of `||M||_F`, `sqrt(||M||_1 ||M||_inf)` and the Jacobi eigenvalue bound on
/// `M^T M` (largest diagonal entry plus the remaining off-diagonal mass and a fixed rounding margin), times
/// `(1 + 1e-12)`. A port of catctl's `spectral_norm_upper`; non-finite input gives `+inf`.
fn spectral_norm_upper(m: &Mat) -> f64 {
    if !finite(m) {
        return f64::INFINITY;
    }
    let n = m[0].len();
    let (mut frob2, mut col, mut max_row) = (0.0f64, vec![0.0f64; n], 0.0f64);
    for row in m {
        let mut rs = 0.0;
        for j in 0..n {
            frob2 += row[j] * row[j];
            col[j] += row[j].abs();
            rs += row[j].abs();
        }
        max_row = max_row.max(rs);
    }
    if frob2 == 0.0 {
        return 0.0;
    }
    let max_col = col.iter().cloned().fold(0.0, f64::max);
    let mut bound = frob2.sqrt().min((max_col * max_row).sqrt());
    let mut g = vec![vec![0.0f64; n]; n];
    for row in m {
        for j in 0..n {
            for k in 0..n {
                g[j][k] += row[j] * row[k];
            }
        }
    }
    let gf: f64 = g.iter().flatten().map(|v| v * v).sum::<f64>().sqrt();
    let off = |g: &Mat| (0..n).flat_map(|p| (0..n).map(move |q| (p, q))).filter(|(p, q)| p != q).map(|(p, q)| g[p][q] * g[p][q]).sum::<f64>();
    for _sweep in 0..64 {
        if off(&g).sqrt() <= 1e-15 * gf {
            break;
        }
        for p in 0..n {
            for q in (p + 1)..n {
                if g[p][q].abs() <= 1e-300 {
                    continue;
                }
                let theta = (g[q][q] - g[p][p]) / (2.0 * g[p][q]);
                let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
                let t = if theta == 0.0 { 1.0 } else { t };
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for k in 0..n {
                    let (gkp, gkq) = (g[k][p], g[k][q]);
                    g[k][p] = c * gkp - s * gkq;
                    g[k][q] = s * gkp + c * gkq;
                }
                for k in 0..n {
                    let (gpk, gqk) = (g[p][k], g[q][k]);
                    g[p][k] = c * gpk - s * gqk;
                    g[q][k] = s * gpk + c * gqk;
                }
            }
        }
    }
    let lam_hat = (0..n).map(|i| g[i][i]).fold(f64::NEG_INFINITY, f64::max);
    let lam_up = lam_hat + (off(&g).sqrt() + 256.0 * f64::EPSILON * (n as f64) * gf.max(frob2));
    if !frob2.is_finite() || !bound.is_finite() || !(lam_up >= 0.0) || !lam_up.is_finite() {
        return f64::INFINITY;
    }
    bound = bound.min(lam_up.sqrt());
    bound * (1.0 + 1e-12)
}

/// Rigorous upper bound on `||T A T^-1||_2` given an approximate inverse `x` of `T` and a Frobenius bound `e` on the
/// error of `A` itself:
/// * products: `|fl(T fl(A X)) - T A X| <= gamma(N) (|T| |A| |X| + |T| |fl(A X)|)` entrywise;
/// * error of `A`: `||T dA X||_2 <= ||T||_F e ||X||_F`;
/// * inverse residual `T X = I + R`: `T A T^-1 = (T A X) (I + R)^-1`, so divide by `1 - ||R||_2`, requiring `< 0.5`.
fn similarity_norm_upper(t: &Mat, x: &Mat, a: &Mat, e: f64) -> f64 {
    let n = t.len();
    let g = gamma(n);
    let ax = mul(a, x);
    let m = mul(t, &ax);
    let (at, ati) = (abs_m(t), abs_m(x));
    let w1 = mul(&at, &mul(&abs_m(a), &ati));
    let w2 = mul(&at, &abs_m(&ax));
    let w: Mat = (0..n).map(|i| (0..n).map(|j| w1[i][j] + w2[i][j]).collect()).collect();
    let prod_err = g * frob(&w) * (1.0 + 4.0 * gamma(2 * n + 2));
    let form_err = frob(t) * e * frob(x) * (1.0 + 1e-12);
    let mut r = mul(t, x);
    for i in 0..n {
        r[i][i] -= 1.0;
    }
    let r_err = g * frob(&mul(&at, &ati)) + U * frob(&r);
    let r_norm = (spectral_norm_upper(&r) + r_err) * (1.0 + 1e-12);
    if !(r_norm < 0.5) {
        return f64::INFINITY;
    }
    let b = (spectral_norm_upper(&m) + prod_err + form_err) / (1.0 - r_norm) * (1.0 + 1e-12);
    if b.is_finite() { b } else { f64::INFINITY }
}

/// Rigorous upper bound on `||R||_F`, `R = T X - I` (`None` unless finite and `< 0.5`).
fn inverse_residual_upper(t: &Mat, x: &Mat) -> Option<f64> {
    let mut r = mul(t, x);
    for i in 0..r.len() {
        r[i][i] -= 1.0;
    }
    let err = gamma(t.len()) * frob(&mul(&abs_m(t), &abs_m(x))) + U * frob(&r);
    let rn = (frob(&r) + err) * (1.0 + 1e-12);
    (rn.is_finite() && rn < 0.5).then_some(rn)
}

/// Rigorous upper bound on `||c^T T^-1||_2`: `T^-1 = X (I + R)^-1`, `|fl(c^T X) - c^T X| <= gamma(N + 1) |c|^T |X|`
/// (the `+ 1` covers forming `c = gain * y`), divided by `1 - ||R||_F`.
fn row_inv_norm_upper(c: &[f64], x: &Mat, r_norm: f64) -> f64 {
    let n = x.len();
    let (mut v2, mut w2) = (0.0f64, 0.0f64);
    for j in 0..n {
        let (mut s, mut w) = (0.0f64, 0.0f64);
        for k in 0..n {
            s += c[k] * x[k][j];
            w += (c[k] * x[k][j]).abs();
        }
        v2 += s * s;
        w2 += w * w;
    }
    let b = (v2.sqrt() + gamma(n + 1) * w2.sqrt()) * (1.0 + 1e-12) / (1.0 - r_norm) * (1.0 + 1e-12);
    if b.is_finite() { b } else { f64::INFINITY }
}

/// Rigorous upper bound on `||T b||_2` for an exact column `b` (`gamma(N + 1) |T| |b|` rounding, `(1 + 1e-12)`).
fn col_norm_upper(t: &Mat, b: &[f64]) -> f64 {
    let n = t.len();
    let (mut v2, mut w2) = (0.0f64, 0.0f64);
    for i in 0..n {
        let (mut s, mut w) = (0.0f64, 0.0f64);
        for k in 0..n {
            s += t[i][k] * b[k];
            w += (t[i][k] * b[k]).abs();
        }
        v2 += s * s;
        w2 += w * w;
    }
    let r = (v2.sqrt() + gamma(n + 1) * w2.sqrt()) * (1.0 + 1e-12);
    if r.is_finite() { r } else { f64::INFINITY }
}

/// Recompute the f32 rounding bound from `T`, the plant vertices' `B` and `delta_u`: `eps_t = max_v sum_m delta_u[m]
/// ||T [B_v e_m; 0]||_2` (`(1 + 1e-12)` on the sum), `ultimate = eps_t / (1 - rho) (1 + 4u)`, per state `ultimate
/// ||e_i^T T^-1||_2 (1 + 4u)`. Returns `(eps_t, ultimate)`; refuses any understated claim or a violated `error_tol`.
fn verify_rounding(t: &Mat, x: &Mat, vertices: &[Vertex], rb: &Rounding, rho: f64) -> Result<(f64, f64), String> {
    let n = t.len();
    let nu = vertices[0].b[0].len();
    if rb.delta_u.len() != nu || rb.delta_u.iter().any(|d| !(d.is_finite() && *d >= 0.0)) {
        return Err(format!("delta_u must hold {nu} finite values >= 0"));
    }
    if !(rb.eps_t.is_finite() && rb.eps_t >= 0.0 && rb.ultimate_bound_t.is_finite()) || rb.error_tol.is_some_and(|e| !(e.is_finite() && e > 0.0)) {
        return Err("eps_t / ultimate_bound_t / error_tol must be finite and non-negative".into());
    }
    let mut eps = 0.0f64;
    for v in vertices {
        if v.b[0].len() != nu {
            return Err("plant vertices disagree on NU".into());
        }
        let mut e = 0.0f64;
        for m in 0..nu {
            let col: Vec<f64> = (0..n).map(|q| if q < v.b.len() { v.b[q][m] } else { 0.0 }).collect();
            e += rb.delta_u[m] * col_norm_upper(t, &col);
        }
        eps = eps.max(e * (1.0 + 1e-12));
    }
    let ub = eps / (1.0 - rho) * (1.0 + 4.0 * U);
    if !(eps.is_finite() && ub.is_finite()) {
        return Err("non-finite recomputed bound".into());
    }
    // Sound: no claim may be below the recomputation. Consistent: catctl computes the same formulas, so every claim
    // must equal it exactly (this also catches an edited delta_u whose derived numbers were left unchanged).
    if rb.eps_t < eps {
        return Err(format!("eps_t {:e} understates the verified {eps:e}", rb.eps_t));
    }
    if rb.ultimate_bound_t < ub {
        return Err(format!("ultimate_bound_t {:e} understates the verified {ub:e}", rb.ultimate_bound_t));
    }
    if rb.eps_t.to_bits() != eps.to_bits() || rb.ultimate_bound_t.to_bits() != ub.to_bits() {
        return Err(format!("eps_t / ultimate_bound_t ({:e}, {:e}) are not the values of delta_u ({eps:e}, {ub:e})", rb.eps_t, rb.ultimate_bound_t));
    }
    if let Some(tol) = rb.error_tol {
        if ub > tol {
            return Err(format!("verified ultimate bound {ub:e} exceeds error_tol {tol:e}"));
        }
    }
    let nz = vertices[0].a.len();
    let r_norm = inverse_residual_upper(t, x).ok_or("inverse residual of T not below 0.5")?;
    if rb.ultimate_bound_state.len() != nz {
        return Err(format!("ultimate_bound_state must hold {nz} values"));
    }
    for i in 0..nz {
        let mut e = vec![0.0; n];
        e[i] = 1.0;
        let s = ub * row_inv_norm_upper(&e, x, r_norm) * (1.0 + 4.0 * U);
        if !(rb.ultimate_bound_state[i] >= s) {
            return Err(format!("ultimate_bound_state[{i}] {:e} understates the verified {s:e}", rb.ultimate_bound_state[i]));
        }
        if rb.ultimate_bound_state[i].to_bits() != s.to_bits() {
            return Err(format!("ultimate_bound_state[{i}] {:e} is not the value of delta_u ({s:e})", rb.ultimate_bound_state[i]));
        }
    }
    Ok((eps, ub))
}

/// Rigorous lower bound on the radius `r` such that every `xi` with `||T xi||_2 <= r` has `|z_i| <= state_bounds[i]`
/// and, in every listed controller cell, `|u_m| <= input_bounds[m]` (shrunk to `(input_bounds[m] - delta_u[m]) (1 -
/// 4u)` for an f32 certificate). A constant cell output (a saturated rail) must lie within its bound; every quotient
/// is rounded down by `(1 - 4u)`.
fn envelope_radius(t: &Mat, x: &Mat, env: &Envelope, delta_u: Option<&[f64]>) -> Result<f64, String> {
    let n = t.len();
    let nu = env.input_bounds.len();
    let input_bounds: Vec<f64> = match delta_u {
        None => env.input_bounds.clone(),
        Some(du) if du.len() == nu => {
            let v: Vec<f64> = env.input_bounds.iter().zip(du).map(|(ub, d)| (ub - d) * (1.0 - 4.0 * U)).collect();
            if v.iter().any(|b| !(b.is_finite() && *b > 0.0)) {
                return Err("delta_u leaves no room in input_bounds".into());
            }
            v
        }
        Some(_) => return Err("delta_u has the wrong length".into()),
    };
    if env.state_bounds.is_empty() || env.state_bounds.len() >= n || nu == 0 {
        return Err("bounds have the wrong dimension".into());
    }
    if env.state_bounds.iter().chain(&env.input_bounds).any(|b| !(b.is_finite() && *b > 0.0)) {
        return Err("bounds must be finite and > 0".into());
    }
    if env.actuator_rows.is_empty() || env.actuator_rows.len() % nu != 0 {
        return Err(format!("expected (cells x {nu}) actuator rows, got {}", env.actuator_rows.len()));
    }
    let r_norm = inverse_residual_upper(t, x).ok_or("inverse residual of T not below 0.5")?;
    let down = 1.0 - 4.0 * U;
    let mut rad = f64::INFINITY;
    for (i, &b) in env.state_bounds.iter().enumerate() {
        let mut e = vec![0.0; n];
        e[i] = 1.0;
        let un = row_inv_norm_upper(&e, x, r_norm);
        if !(un.is_finite() && un > 0.0) {
            return Err(format!("no finite bound for state {i}"));
        }
        rad = rad.min(b / un * down);
    }
    for (idx, r) in env.actuator_rows.iter().enumerate() {
        if (r.cell_index, r.actuator) != (idx / nu, idx % nu) || r.y_row.len() != n {
            return Err(format!("actuator row {idx} is out of order or has the wrong length"));
        }
        if !(r.gain.is_finite() && r.d_const.is_finite() && r.d_err.is_finite() && r.d_err >= 0.0 && r.y_row.iter().all(|v| v.is_finite())) {
            return Err(format!("actuator row {idx} has a non-finite or negative entry"));
        }
        let ub = input_bounds[r.actuator];
        let c: Vec<f64> = r.y_row.iter().map(|v| r.gain * v).collect();
        let d = r.gain * r.d_const;
        // gain = +-1: the product is exact; otherwise one rounding (u |d|), then the addition ((1 + 4u)).
        let d_up = if r.gain.abs() == 1.0 { d.abs() + r.d_err } else { (d.abs() + r.d_err.max(U * d.abs())) * (1.0 + 4.0 * U) };
        if !d_up.is_finite() || c.iter().any(|v| !v.is_finite()) {
            return Err(format!("actuator row {idx}: non-finite output"));
        }
        if r.gain == 0.0 || r.y_row.iter().all(|v| *v == 0.0) {
            if d_up > ub {
                return Err(format!("cell {}: constant u[{}] (|.| <= {d_up:e}) exceeds input bound {ub:e}", r.cell_index, r.actuator));
            }
            continue;
        }
        if d_up >= ub {
            return Err(format!("cell {}: offset of u[{}] reaches input bound {ub:e}", r.cell_index, r.actuator));
        }
        let un = row_inv_norm_upper(&c, x, r_norm);
        if !(un.is_finite() && un > 0.0) {
            return Err(format!("cell {}: no finite bound for u[{}]", r.cell_index, r.actuator));
        }
        rad = rad.min((ub - d_up) / un * down);
    }
    if rad.is_finite() && rad > 0.0 { Ok(rad) } else { Err(format!("no finite positive radius ({rad})")) }
}

// ------------------------------------------------------------------------------------------------- --spec

/// The `plant.toml` schema, parsed independently of catctl (unknown keys are refused, as catctl refuses them).
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SpecFile {
    #[allow(dead_code)]
    meta: toml::Table,
    plant: SpecPlant,
    controller: SpecController,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SpecPlant {
    #[serde(rename = "A")]
    a: Option<Mat>,
    #[serde(rename = "B")]
    b: Option<Mat>,
    vertices: Option<Vec<SpecVertex>>,
    state_bounds: Vec<f64>,
    input_bounds: Vec<f64>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SpecVertex {
    #[allow(dead_code)]
    name: Option<String>,
    #[serde(rename = "A")]
    a: Mat,
    #[serde(rename = "B")]
    b: Mat,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields, tag = "kind", rename_all = "snake_case")]
enum SpecController {
    Linear {
        #[serde(rename = "K")]
        k: Mat,
    },
    SaturatedLinear {
        #[serde(rename = "K")]
        k: Mat,
        limits: Vec<f64>,
    },
    SwitchedLinear {
        switch_state: usize,
        #[serde(rename = "K_pos")]
        k_pos: Mat,
        #[serde(rename = "K_neg")]
        k_neg: Mat,
    },
}

fn same_bits(a: &Mat, b: &Mat) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(r, s)| r.len() == s.len() && r.iter().zip(s).all(|(x, y)| x.to_bits() == y.to_bits()))
}

/// `K` with the rows of the saturated actuators (bit `m` of `sat`) set to zero: the linear part of that cell.
fn gain_with_saturated(k: &Mat, sat: usize) -> Mat {
    k.iter().enumerate().map(|(m, r)| if sat >> m & 1 == 1 { vec![0.0; r.len()] } else { r.clone() }).collect()
}

/// The saturation pattern of the point `z` (bit `m` set iff `|K_m z| > L_m`), if every row is clearly away from its
/// limit (relative margin 1e-6): such a `z` proves that the cell exists (an open region of that pattern).
fn pattern_at(k: &Mat, limits: &[f64], z: &[f64]) -> Option<usize> {
    let mut sat = 0usize;
    for (m, (r, l)) in k.iter().zip(limits).enumerate() {
        let v: f64 = r.iter().zip(z).map(|(a, b)| a * b).sum::<f64>().abs();
        if v > l * (1.0 + 1e-6) {
            sat |= 1 << m;
        } else if !(v < l * (1.0 - 1e-6)) {
            return None;
        }
    }
    Some(sat)
}

/// Saturation patterns that certainly have a cell: each is proved by an explicit point. For full-row-rank `K`, the
/// least-norm solution of `K z = v` with `v_m = 2 L_m` (saturated) or `0` (linear) proves every pattern; points along
/// the coordinate axes and the gain rows add patterns for rank-deficient `K`. Patterns not proved here are allowed in
/// the witness but not required (never a false refusal).
fn feasible_patterns(k: &Mat, limits: &[f64]) -> Vec<bool> {
    let (nu, nz) = (k.len(), k[0].len());
    let mut ok = vec![false; 1 << nu];
    ok[0] = true;
    let try_point = |z: &[f64], ok: &mut Vec<bool>| {
        if let Some(p) = pattern_at(k, limits, z) {
            ok[p] = true;
        }
    };
    // Gram matrix K K^T and Gaussian elimination with partial pivoting.
    let g: Mat = (0..nu).map(|i| (0..nu).map(|j| (0..nz).map(|q| k[i][q] * k[j][q]).sum()).collect()).collect();
    for sat in 0..(1usize << nu) {
        let v: Vec<f64> = (0..nu).map(|m| if sat >> m & 1 == 1 { 2.0 * limits[m] } else { 0.0 }).collect();
        let mut a: Mat = g.iter().zip(&v).map(|(r, b)| { let mut r = r.clone(); r.push(*b); r }).collect();
        let mut solved = true;
        for c in 0..nu {
            let p = (c..nu).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs())).unwrap();
            if !(a[p][c].abs() > 1e-12 * g.iter().flatten().fold(0.0f64, |m, x| m.max(x.abs()))) {
                solved = false;
                break;
            }
            a.swap(c, p);
            for i in 0..nu {
                if i != c {
                    let f = a[i][c] / a[c][c];
                    for j in c..=nu {
                        a[i][j] -= f * a[c][j];
                    }
                }
            }
        }
        if solved {
            let y: Vec<f64> = (0..nu).map(|i| a[i][nu] / a[i][i]).collect();
            let z: Vec<f64> = (0..nz).map(|q| (0..nu).map(|i| k[i][q] * y[i]).sum()).collect();
            try_point(&z, &mut ok);
        }
    }
    for scale in [1e-6, 1e-3, 1.0, 1e3, 1e6] {
        for q in 0..nz {
            for sg in [1.0, -1.0] {
                let mut z = vec![0.0; nz];
                z[q] = sg * scale;
                try_point(&z, &mut ok);
            }
        }
        for r in k {
            let z: Vec<f64> = r.iter().map(|x| x * scale).collect();
            try_point(&z, &mut ok);
        }
    }
    ok
}

/// The `--spec` checks (see the module documentation).
fn check_spec(cert: &Cert, w: &Witness, raw: &[u8]) -> Result<SpecReport, String> {
    let digest: String = Sha256::digest(raw).iter().map(|b| format!("{b:02x}")).collect();
    match &cert.spec_sha256 {
        Some(h) if h.eq_ignore_ascii_case(&digest) => {}
        h => return Err(format!("SHA-256 of the spec {digest} does not match the certificate's spec_sha256 {h:?}")),
    }
    let text = std::str::from_utf8(raw).map_err(|_| "spec is not UTF-8".to_string())?;
    let sp: SpecFile = toml::from_str(text).map_err(|e| format!("spec does not parse: {}", e.to_string().trim_end()))?;
    let vertices: Vec<(Mat, Mat)> = match (sp.plant.a, sp.plant.b, sp.plant.vertices) {
        (Some(a), Some(b), None) => vec![(a, b)],
        (None, None, Some(v)) if !v.is_empty() => v.into_iter().map(|v| (v.a, v.b)).collect(),
        _ => return Err("spec must give either A and B or a non-empty [[plant.vertices]]".into()),
    };
    let nz = vertices[0].0.len();
    let nu = vertices[0].1.first().map_or(0, |r| r.len());
    let n = w.n_dim;
    if nz == 0 || nu == 0 || nz >= n {
        return Err(format!("spec dimensions NZ = {nz}, NU = {nu} do not fit the witness (n_dim {n})"));
    }
    for (a, b) in &vertices {
        if !is_square(a, nz) || b.len() != nz || b.iter().any(|r| r.len() != nu) || !finite(a) || !finite(b) {
            return Err("spec plant vertices are malformed".into());
        }
    }
    if sp.plant.state_bounds.len() != nz || sp.plant.input_bounds.len() != nu {
        return Err("spec bounds have the wrong length".into());
    }
    // The plant and the bounds: bit for bit, against the witness.
    if vertices.len() != w.plant_vertices.len() || vertices.iter().zip(&w.plant_vertices).any(|((a, b), v)| !same_bits(a, &v.a) || !same_bits(b, &v.b)) {
        return Err("the spec's plant vertices differ from the witness".into());
    }
    if let Some(env) = &w.envelope_witness {
        if !same_bits(&vec![sp.plant.state_bounds.clone()], &vec![env.state_bounds.clone()]) || !same_bits(&vec![sp.plant.input_bounds.clone()], &vec![env.input_bounds.clone()]) {
            return Err("the spec's state / input bounds differ from the witness".into());
        }
    }
    // Gains: every candidate mode, and those that must be present.
    let shape = |k: &Mat| k.len() == nu && k.iter().all(|r| r.len() == nz) && finite(k);
    let (candidates, required, nominal): (Vec<Mat>, Vec<bool>, Vec<Mat>) = match &sp.controller {
        SpecController::Linear { k } if shape(k) => (vec![k.clone()], vec![true], vec![k.clone()]),
        SpecController::SwitchedLinear { switch_state, k_pos, k_neg } if shape(k_pos) && shape(k_neg) && *switch_state < nz => {
            (vec![k_pos.clone(), k_neg.clone()], vec![true, true], vec![k_pos.clone(), k_neg.clone()])
        }
        SpecController::SaturatedLinear { k, limits } if shape(k) && limits.len() == nu && limits.iter().all(|l| l.is_finite() && *l > 0.0) => {
            let feasible = feasible_patterns(k, limits);
            ((0..1usize << nu).map(|sat| gain_with_saturated(k, sat)).collect(), feasible, vec![k.clone()])
        }
        _ => return Err("spec controller is malformed".into()),
    };
    // Expected closed-loop matrix [[A + B G, 0], [0, 0]] and its entrywise tolerance (relative 1e-12, covering the few
    // ulps by which the controller net realizes the spec's gain).
    let expected = |a: &Mat, b: &Mat, g: &Mat| -> (Mat, Mat) {
        let mut e = vec![vec![0.0; n]; n];
        let mut tol = vec![vec![1e-12; n]; n];
        for i in 0..nz {
            for j in 0..nz {
                let bg: f64 = (0..nu).map(|m| b[i][m] * g[m][j]).sum();
                let mag: f64 = (0..nu).map(|m| (b[i][m] * g[m][j]).abs()).sum();
                e[i][j] = a[i][j] + bg;
                tol[i][j] = 1e-12 * (1.0 + a[i][j].abs() + mag);
            }
        }
        (e, tol)
    };
    let close = |m: &Mat, (e, tol): &(Mat, Mat)| (0..n).all(|i| (0..n).all(|j| (m[i][j] - e[i][j]).abs() <= tol[i][j]));
    let mut all: Vec<((Mat, Mat), bool)> = Vec::new();
    for (a, b) in &vertices {
        for (g, req) in candidates.iter().zip(&required) {
            all.push((expected(a, b, g), *req));
        }
    }
    for (k, m) in w.modes.iter().enumerate() {
        if !all.iter().any(|(e, _)| close(&m.a_cl, e)) {
            return Err(format!("exported mode {k} is not A_v + B_v G for any plant vertex and controller mode of the spec"));
        }
    }
    let mut required_modes = 0;
    for (vi, (a, b)) in vertices.iter().enumerate() {
        for (gi, (g, req)) in candidates.iter().zip(&required).enumerate() {
            if !*req {
                continue;
            }
            required_modes += 1;
            let e = expected(a, b, g);
            if !w.modes.iter().any(|m| close(&m.a_cl, &e)) {
                return Err(format!("required closed-loop mode (vertex {vi}, controller mode {gi}) is missing from the witness"));
            }
        }
    }
    if cert.distinct_modes.is_some_and(|d| d != w.modes.len()) {
        return Err("distinct_modes does not match the exported modes".into());
    }
    // f32: quantizing the input (|z_i| <= state_bounds[i]) and the gain alone costs at least this much per actuator;
    // catctl's bound includes |K_mi| u state_bounds[i] (the input rounding carried through the gain) and more, so half of
    // that (and a quarter of it, for the gain's own rounding) is a strict floor.
    let delta_u_floor = w.rounding_bound.as_ref().map(|_| {
        (0..nu)
            .map(|m| {
                let mut f = 0.0f64;
                for k in &nominal {
                    for (i, &b) in sp.plant.state_bounds.iter().enumerate() {
                        let g = k[m][i];
                        if g != 0.0 && b > 0.0 {
                            f = f.max(0.5 * (g - g as f32 as f64).abs() * b).max(0.25 * U32 * g.abs() * b);
                        }
                    }
                }
                f
            })
            .collect()
    });
    Ok(SpecReport { vertices: vertices.len(), required_modes, delta_u_floor })
}

/// Unit roundoff of binary32 (`2^-24`).
const U32: f64 = 5.960464477539063e-8;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spectral_norm_upper_is_an_upper_bound() {
        // diag(3, 1): ||M||_2 = 3; [[1, 1], [0, 1]]: ||M||_2 = golden ratio.
        let d = spectral_norm_upper(&vec![vec![3.0, 0.0], vec![0.0, 1.0]]);
        assert!(d >= 3.0 && d <= 3.0 * (1.0 + 1e-11), "{d}");
        let phi = (1.0 + 5f64.sqrt()) / 2.0;
        let j = spectral_norm_upper(&vec![vec![1.0, 1.0], vec![0.0, 1.0]]);
        assert!(j >= phi && j <= phi * (1.0 + 1e-10), "{j}");
        assert_eq!(spectral_norm_upper(&vec![vec![f64::NAN, 0.0], vec![0.0, 1.0]]), f64::INFINITY);
    }

    #[test]
    fn inverse_and_residual() {
        let t = vec![vec![2.0, 1.0], vec![0.0, 4.0]];
        let x = inv_upper(&t).unwrap();
        assert_eq!(x, vec![vec![0.5, -0.125], vec![0.0, 0.25]]);
        assert!(inverse_residual_upper(&t, &x).unwrap() < 1e-15);
        assert!(inv_upper(&vec![vec![0.0, 1.0], vec![0.0, 1.0]]).is_none());
        // A wrong "inverse" has a large residual and is refused.
        assert!(inverse_residual_upper(&t, &vec![vec![1.0, 0.0], vec![0.0, 1.0]]).is_none());
    }

    #[test]
    fn similarity_norm_of_a_contraction() {
        let t = vec![vec![1.0, 0.0], vec![0.0, 1.0]];
        let a = vec![vec![0.5, 0.0], vec![0.0, 0.25]];
        let b = similarity_norm_upper(&t, &t, &a, 0.0);
        assert!(b >= 0.5 && b < 0.5 * (1.0 + 1e-11), "{b}");
        assert!(similarity_norm_upper(&t, &t, &a, 1e6) > 1e5);
    }
}
