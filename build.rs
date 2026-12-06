//! Link script is provided by cortex-m-rt via the `-Tlink.x` rustflag.

use std::process::Command;

fn main() {
    // nothing extra needed; time driver comes from embassy-nrf's rtc1 feature

    // Version: prefer the latest semver tag reachable from HEAD, falling
    // back to the crate version, then to `unknown`. Available to the
    // firmware via `env!("MDK_PV_VERSION")` and printed by the `VER`
    // serial command.
    let version = git_version().unwrap_or_else(|| env!("CARGO_PKG_VERSION").to_string());
    println!("cargo:rustc-env=MDK_PV_VERSION={version}");
    println!("cargo:rerun-if-changed=.git/HEAD");
    // Tags live in packed refs / loose ref files; cover both.
    println!("cargo:rerun-if-changed=.git/refs/tags");
    println!("cargo:rerun-if-changed=.git/packed-refs");
    // Branch refs too: an ordinary commit advances
    // .git/refs/heads/<branch> without touching HEAD or tags, and the
    // embedded `git describe` string changes with every commit.
    println!("cargo:rerun-if-changed=.git/refs/heads");
}

/// Best-effort `git describe --tags --match 'v*'` from HEAD; None if git
/// is unavailable, the tree has no matching tag, or HEAD is unreachable
/// (e.g. a fresh clone without tags).
fn git_version() -> Option<String> {
    let out = Command::new("git")
        .args(["describe", "--tags", "--abbrev=4", "--match", "v[0-9]*"])
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    let s = String::from_utf8(out.stdout).ok()?.trim().to_string();
    if s.is_empty() { None } else { Some(s) }
}
