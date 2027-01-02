use std::{
    net::TcpListener,
    process::{Command, Output, Stdio},
};

#[path = "common/dds.rs"]
mod dds;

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

#[cfg(unix)]
#[test]
fn up_exits_cleanly_when_it_is_stopped() {
    for signal in ["INT", "TERM"] {
        let domain = dds::claim_dds_domain();
        let relay = TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("tcp://{}/", relay.local_addr().unwrap());
        let up = Command::new(env!("CARGO_BIN_EXE_moq-ros"))
            .args(["up", &url])
            .env("ROS_DOMAIN_ID", domain.id().to_string())
            .env("ROS_LOCALHOST_ONLY", "1")
            .env_remove("AMENT_PREFIX_PATH")
            .stderr(Stdio::piped())
            .spawn()
            .unwrap();
        // It listens for signals before it dials.
        let session = relay.accept().unwrap();
        let sent = Command::new("kill")
            .args(["-s", signal, &up.id().to_string()])
            .status()
            .unwrap();
        assert!(sent.success());
        // An unhandled signal has no exit code.
        let output = up.wait_with_output().unwrap();
        assert_eq!(output.status.code(), Some(0), "SIG{signal}");
        let errors = String::from_utf8(output.stderr).unwrap();
        assert!(errors.contains("no message definitions found"), "{errors}");
        drop(session);
    }
}
