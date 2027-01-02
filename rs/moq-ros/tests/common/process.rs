use std::{
    io::{BufRead, BufReader},
    process::{Child, Command, Stdio},
};
pub struct Process(pub Child);
impl Drop for Process {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

pub async fn start(cmd: &mut Command, ready: &'static str) -> (Process, String) {
    let mut child = Process(
        cmd.stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .env_remove("MOQ_TOKEN")
            .env_remove("MOQ_RELAY_BIN")
            .env_remove("MOQ_URL")
            .env_remove("MOQ_OPERATOR_ID")
            .env_remove("AMENT_PREFIX_PATH")
            .env("NO_COLOR", "1")
            .spawn()
            .unwrap(),
    );
    let (tx, mut rx) = tokio::sync::mpsc::channel(1);
    let pipes: [Box<dyn std::io::Read + Send>; 2] = [
        Box::new(child.0.stdout.take().unwrap()),
        Box::new(child.0.stderr.take().unwrap()),
    ];
    for pipe in pipes {
        let sender = tx.clone();
        std::thread::spawn(move || {
            for line in BufReader::new(pipe)
                .lines()
                .map_while(std::result::Result::ok)
            {
                if !line.contains(" INFO ") && !line.contains(" WARN ") {
                    eprintln!("{line}");
                }
                if line.contains(ready) {
                    let _ = sender.try_send(line);
                }
            }
        });
    }
    drop(tx);
    let line = rx.recv().await.expect("child exited before ready");
    let address = line
        .split_once("127.0.0.1:")
        .map(|(_, port)| {
            format!(
                "127.0.0.1:{}",
                port.chars()
                    .take_while(char::is_ascii_digit)
                    .collect::<String>()
            )
        })
        .unwrap_or_default();
    (child, address)
}

pub async fn relay() -> (Process, String) {
    relay_at("127.0.0.1:0").await
}

pub async fn relay_at(address: &str) -> (Process, String) {
    start(
        Command::new(std::env::var("MOQ_RELAY_BIN").unwrap_or_else(|_| "moq-relay".into()))
            .args(["--listen-tcp-bind", address, "--auth-public", ""])
            .env("RUST_LOG", "info"),
        "listening (tcp)",
    )
    .await
}
