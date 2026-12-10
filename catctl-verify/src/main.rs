//! `catctl-verify <cert.json> [--no-files] [--allow-weak]`: exit 0 = PASS, 1 = FAIL, 2 = usage / unreadable input.

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    std::process::exit(catctl_verify::run(&args, &mut std::io::stdout()));
}
