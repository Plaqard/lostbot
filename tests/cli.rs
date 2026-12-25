//! Runs the real binary.

use std::process::{Command, Output};

fn lostbot(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_lostbot-cli"))
        .args(args)
        .output()
        .unwrap()
}

#[test]
fn help_and_a_short_run_succeed() {
    let help = lostbot(&["--help"]);
    assert!(help.status.success());
    assert!(String::from_utf8_lossy(&help.stdout).contains("--kidnap-at"));

    let args = [
        "--steps=30",
        "--particles",
        "500",
        "--kidnap-at",
        "15",
        "--map",
    ];
    let run = lostbot(&args);
    let text = String::from_utf8(run.stdout).unwrap();
    assert!(run.status.success());
    assert!(text.contains("kidnapped after step 15") && text.contains('█'));
    assert_eq!(text.as_bytes(), lostbot(&args).stdout);
}

#[test]
fn bad_input_is_a_clear_error() {
    for args in [
        &["--particles", "0"][..],
        &["--particles", "many"],
        &["--particles", "99999999999999999999"],
        &["--particles"],
        &["--scan-noise", "NaN"],
        &["--scan-noise", "-1"],
        &["--odom-noise", "inf"],
        &["--steps", "10", "--kidnap-at", "10"],
        &["--every", "0"],
        &["--beams", "0"],
        &["--map=yes"],
        &["--nope"],
        &["stray"],
    ] {
        let out = lostbot(args);
        assert_eq!(out.status.code(), Some(2), "{args:?}");
        let err = String::from_utf8_lossy(&out.stderr);
        assert!(
            err.starts_with("error: ") && !err.contains("panicked"),
            "{err}"
        );
        assert!(out.stdout.is_empty());
    }
}

#[test]
fn extreme_settings_do_not_panic() {
    for args in [
        &["--particles", "1", "--beams", "1", "--steps", "50"][..],
        &["--odom-noise", "100", "--scan-noise", "5", "--steps", "50"],
        &["--scan-noise", "0", "--odom-noise", "0", "--steps", "50"],
        &[
            "--seed",
            "18446744073709551615",
            "--trials",
            "2",
            "--steps",
            "10",
        ],
    ] {
        assert!(lostbot(args).status.success(), "{args:?}");
    }
}
