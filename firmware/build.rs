//! Stamps the programs' version from git before the crate compiles: the
//! analog of the `MSBuild` target that `Nerdbank.GitVersioning` runs before a
//! .NET build, reading the `version.json` at the repository root.
//! `env!("FIRMWARE_VERSION")` in the programs reads it.

use std::process::Command;

use nerdbank_gitversioning::{GitContext, GitEngine, VersionOracle};

fn main() {
    let version = nbgv_version();
    // 0 without a version we can trust: a program that takes updates then does
    // not build.
    let number = version.as_deref().ok().and_then(number).unwrap_or(0);
    let version = version.unwrap_or_else(|reason| {
        // Not worth failing a build over, but worth saying why it looks odd.
        println!("cargo:warning=falling back to git describe: {reason}");
        git(&["describe", "--tags", "--always", "--dirty"])
            .unwrap_or_else(|| "0.0.0-unknown".to_owned())
    });
    println!("cargo:rustc-env=FIRMWARE_VERSION={version}");
    println!("cargo:rustc-env=FIRMWARE_VERSION_NUMBER={number}");

    println!("cargo:rerun-if-changed=../version.json");
    // Rerun on a commit or checkout. In a worktree `.git` is a file, so ask
    // git where HEAD, its log and the index are rather than naming `.git/HEAD`.
    for path in ["HEAD", "logs/HEAD", "index", "shallow"] {
        if let Some(p) = git(&["rev-parse", "--git-path", path])
            // Cargo reruns each time for one that is not there.
            && std::path::Path::new(&p).exists()
        {
            println!("cargo:rerun-if-changed={p}");
        }
    }
}

/// `major.minor.patch` in one number, as ab-boot's updates carry a version.
fn number(version: &str) -> Option<u64> {
    let mut parts = version.split(['+', '-']).next()?.split('.');
    let major: u16 = parts.next()?.parse().ok()?;
    let minor: u16 = parts.next()?.parse().ok()?;
    let patch: u32 = parts.next()?.parse().ok()?;
    Some(u64::from(major) << 48 | u64::from(minor) << 32 | u64::from(patch))
}

/// The version Nerdbank.GitVersioning calculates from `version.json` and the
/// number of commits since it last changed.
fn nbgv_version() -> Result<String, String> {
    // Without the repository it calculates one all the same, too low.
    if git(&["ls-files", "--error-unmatch", "../version.json"]).is_none() {
        return Err("version.json is not in a git repository".to_owned());
    }
    let context = GitContext::create(".", None, GitEngine::ReadOnly)
        .map_err(|e| format!("opening the repository: {e}"))?;
    // It counts commits, so without all of them too few.
    if context.is_shallow() || context.git_commit_id().is_none() {
        return Err("the repository does not have its whole history".to_owned());
    }
    let oracle =
        VersionOracle::new(&context, None).map_err(|e| format!("calculating the version: {e}"))?;
    Ok(oracle.assembly_informational_version())
}

fn git(args: &[&str]) -> Option<String> {
    let output = Command::new("git").args(args).output().ok()?;
    output
        .status
        .success()
        .then(|| String::from_utf8_lossy(&output.stdout).trim().to_owned())
}
