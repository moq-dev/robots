use std::process::{Command, Output};

fn cli(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_moq-ros"))
        .args(args)
        .output()
        .unwrap()
}

#[test]
fn help_and_version() {
    let help = cli(&["--help"]);
    assert!(help.status.success());
    assert!(
        String::from_utf8(help.stdout)
            .unwrap()
            .contains("Usage: moq-ros")
    );
    let version = cli(&["--version"]);
    assert!(version.status.success());
    assert_eq!(
        version.stdout,
        concat!("moq-ros ", env!("CARGO_PKG_VERSION"), "\n").as_bytes()
    );
}

#[test]
fn rejects_unknown_and_extra_arguments() {
    for args in [&["up"][..], &["--version", "extra"]] {
        let output = cli(args);
        assert_eq!(output.status.code(), Some(2));
        assert!(output.stdout.is_empty());
        assert!(!output.stderr.is_empty());
    }
}
