//! The `catctl-verify` binary itself: exit codes of the thin `main` around `catctl_verify::run`.

use std::process::Command;

fn bin() -> Command {
    Command::new(env!("CARGO_BIN_EXE_catctl-verify"))
}

#[test]
fn binary_exit_codes() {
    let o = bin().output().unwrap();
    assert_eq!(o.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&o.stdout).contains("usage: catctl-verify"));
    assert_eq!(bin().arg("--help").output().unwrap().status.code(), Some(0));
    assert_eq!(bin().arg("/nonexistent/cert.json").output().unwrap().status.code(), Some(2));
    let dir = std::env::temp_dir().join(format!("catctl_verify_bin_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    // A syntactically valid cert.json that is not certified: exit 1.
    let p = dir.join("cert.json");
    std::fs::write(&p, r#"{"certified": false, "tier": "None", "claim": "Rejected", "rho_cl": null, "invariant_radius": null}"#).unwrap();
    let o = bin().arg(&p).output().unwrap();
    assert_eq!(o.status.code(), Some(1));
    assert!(String::from_utf8_lossy(&o.stdout).contains("FAIL") && String::from_utf8_lossy(&o.stdout).contains("certified is false"));
    let _ = std::fs::remove_dir_all(&dir);
}
