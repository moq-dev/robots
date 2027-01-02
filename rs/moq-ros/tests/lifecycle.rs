//! Verify MoQ client SETUP implementation tagging, graceful shutdown close,
//! and in-band JWT token-file rotation against an in-process moq-tokio server.
#![cfg(unix)]

use moq_ros::rpc::LeaseSnapshot;
use moq_ros_dds::CmdVelFrame;
use serde_json::json;
use std::{
    fs,
    io::{BufRead, BufReader, Read},
    process::{Child, Command, Stdio},
    sync::{
        Arc,
        atomic::{AtomicUsize, Ordering},
    },
    time::Duration,
};
use tokio::{sync::mpsc, time::timeout};

#[path = "common/dds.rs"]
mod dds;

const BIN: &str = env!("CARGO_BIN_EXE_moq-ros");
const SCHEMAS: &str = "../../tests/fixtures/ros_schema/jazzy/official";
const DEADLINE: Duration = Duration::from_secs(20);
const EXPECTED_IMPL: &str = concat!("moq-ros/", env!("CARGO_PKG_VERSION"));

struct ChildProcess {
    child: Child,
    lines: mpsc::UnboundedReceiver<String>,
}

impl ChildProcess {
    fn spawn(command: &mut Command) -> Self {
        let mut child = command
            .env_remove("MOQ_TOKEN")
            .env_remove("MOQ_OPERATOR_ID")
            .env_remove("AMENT_PREFIX_PATH")
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .unwrap();
        let (tx, lines) = mpsc::unbounded_channel();
        let pipes: [Box<dyn Read + Send>; 2] = [
            Box::new(child.stdout.take().unwrap()),
            Box::new(child.stderr.take().unwrap()),
        ];
        for pipe in pipes {
            let tx = tx.clone();
            std::thread::spawn(move || {
                for line in BufReader::new(pipe).lines().map_while(Result::ok) {
                    let _ = tx.send(line);
                }
            });
        }
        Self { child, lines }
    }

    fn signal(&self, name: &str) {
        let status = Command::new("kill")
            .args(["-s", name, &self.child.id().to_string()])
            .status()
            .unwrap();
        assert!(status.success());
    }

    async fn exit(&mut self) -> (Option<i32>, String) {
        let mut output = String::new();
        let drain = async {
            while let Some(line) = self.lines.recv().await {
                output.push_str(&line);
                output.push('\n');
            }
        };
        timeout(DEADLINE, drain)
            .await
            .expect("process still running");
        (self.child.wait().unwrap().code(), output)
    }
}

impl Drop for ChildProcess {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

struct AuthRelay {
    url: String,
    origin: moq_net::origin::Producer,
    accepted: Arc<AtomicUsize>,
    implementations: mpsc::UnboundedReceiver<Option<String>>,
    tokens: mpsc::UnboundedReceiver<String>,
    closes: mpsc::UnboundedReceiver<moq_net::Error>,
    task: tokio::task::JoinHandle<()>,
}

impl AuthRelay {
    async fn start() -> Self {
        let mut listen = moq_tokio::listen::Config::default();
        listen.tcp.bind = Some("127.0.0.1:0".parse().unwrap());
        let server = listen.init(Default::default()).unwrap();
        let mut server = server.listen().await.unwrap();
        let url = format!("tcp://{}", server.tcp_local_addr().unwrap());

        let mut config = moq_net::origin::Config::default();
        config.proxy = true;
        let origin = moq_tokio::origin::spawn_config(config);
        let shared = origin.clone();
        let accepted = Arc::new(AtomicUsize::new(0));
        let accepted_count = accepted.clone();
        let (impl_tx, implementations) = mpsc::unbounded_channel();
        let (tok_tx, tokens) = mpsc::unbounded_channel();
        let (close_tx, closes) = mpsc::unbounded_channel();

        let task = tokio::spawn(async move {
            while let Ok(mut request) = server.accept().await {
                accepted_count.fetch_add(1, Ordering::Relaxed);
                let peer_impl = request.peer_implementation().map(str::to_owned);
                let _ = impl_tx.send(peer_impl);
                let setup_token = request
                    .token()
                    .and_then(|t| std::str::from_utf8(&t.value).ok())
                    .map(str::to_owned);
                let mut auth_requests = request.requests();
                let tok_tx = tok_tx.clone();
                let close_tx = close_tx.clone();
                let shared = shared.clone();
                tokio::spawn(async move {
                    let mut issued = Vec::new();
                    let session = request
                        .with_publisher(shared.consume().with_hidden(true))
                        .with_subscriber(shared.clone())
                        .ok()
                        .await
                        .unwrap();
                    let tok_task = tokio::spawn(async move {
                        while let Some(req) = auth_requests.next().await {
                            let bytes = req.token();
                            let presented = if bytes.is_empty() {
                                setup_token.clone().unwrap_or_default()
                            } else {
                                String::from_utf8_lossy(bytes).into_owned()
                            };
                            let _ = tok_tx.send(presented);
                            let grant = moq_net::auth::Grant::all();
                            issued.push(req.accept(grant));
                        }
                    });
                    let err = session.closed().await;
                    let _ = close_tx.send(err);
                    tok_task.abort();
                });
            }
        });

        Self {
            url,
            origin,
            accepted,
            implementations,
            tokens,
            closes,
            task,
        }
    }
}

impl Drop for AuthRelay {
    fn drop(&mut self) {
        self.task.abort();
    }
}

#[tokio::test]
async fn up_sets_setup_implementation_and_closes_cleanly_on_exit() {
    let domain = dds::claim_dds_domain();
    let mut relay = AuthRelay::start().await;
    let mut up = ChildProcess::spawn(
        Command::new(BIN)
            .args(["up", &relay.url, "--rmw", "dds", "--msg-path", SCHEMAS])
            .env("ROS_DOMAIN_ID", domain.id().to_string())
            .env("ROS_LOCALHOST_ONLY", "1"),
    );

    let peer_impl = timeout(DEADLINE, relay.implementations.recv())
        .await
        .expect("up did not connect")
        .unwrap();
    assert_eq!(peer_impl.as_deref(), Some(EXPECTED_IMPL));

    // Wait for ros broadcast before signalling shutdown.
    let _ros = timeout(
        DEADLINE,
        relay
            .origin
            .consume()
            .follow("ros", None)
            .unwrap()
            .available(),
    )
    .await
    .expect("ros broadcast not announced")
    .unwrap()
    .unwrap();

    up.signal("TERM");
    let (code, output) = up.exit().await;
    assert_eq!(code, Some(0), "up exited abnormally:\n{output}");

    // Peer must observe a prompt explicit close (moq-lite 0x0 / SessionError::Cancel, no idle timeout).
    let close_err = timeout(Duration::from_secs(3), relay.closes.recv())
        .await
        .expect("relay did not see clean close")
        .unwrap();
    assert!(
        matches!(
            close_err,
            moq_net::Error::Session(moq_net::SessionError::Cancel)
        ),
        "expected clean MoQ session close (SessionError::Cancel), got: {close_err:?}"
    );
}

#[tokio::test]
async fn topic_list_sets_setup_implementation_and_closes_cleanly_on_exit() {
    let domain = dds::claim_dds_domain();
    let mut relay = AuthRelay::start().await;
    let mut up = ChildProcess::spawn(
        Command::new(BIN)
            .args(["up", &relay.url, "--rmw", "dds", "--msg-path", SCHEMAS])
            .env("ROS_DOMAIN_ID", domain.id().to_string())
            .env("ROS_LOCALHOST_ONLY", "1"),
    );

    let up_impl = timeout(DEADLINE, relay.implementations.recv())
        .await
        .expect("up did not connect")
        .unwrap();
    assert_eq!(up_impl.as_deref(), Some(EXPECTED_IMPL));

    let _ros = timeout(
        DEADLINE,
        relay
            .origin
            .consume()
            .follow("ros", None)
            .unwrap()
            .available(),
    )
    .await
    .expect("ros broadcast not announced")
    .unwrap()
    .unwrap();

    let output = tokio::task::spawn_blocking({
        let url = relay.url.clone();
        move || Command::new(BIN).args(["topic", "list", &url]).output()
    })
    .await
    .unwrap()
    .unwrap();
    assert!(
        output.status.success(),
        "topic list failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );

    let cli_impl = timeout(DEADLINE, relay.implementations.recv())
        .await
        .expect("topic list did not connect")
        .unwrap();
    assert_eq!(cli_impl.as_deref(), Some(EXPECTED_IMPL));

    let cli_close = timeout(Duration::from_secs(3), relay.closes.recv())
        .await
        .expect("relay did not see topic list clean close")
        .unwrap();
    assert!(
        matches!(
            cli_close,
            moq_net::Error::Session(moq_net::SessionError::Cancel)
        ),
        "expected clean MoQ session close for topic list, got: {cli_close:?}"
    );

    up.signal("TERM");
    let (code, logs) = up.exit().await;
    assert_eq!(code, Some(0), "up exited abnormally:\n{logs}");
}

#[tokio::test]
async fn up_rotates_token_file_in_band_without_reconnecting_or_latching_estop() {
    let domain = dds::claim_dds_domain();
    let mut relay = AuthRelay::start().await;
    let dir = tempfile::tempdir().unwrap();
    let token_path = dir.path().join("relay.jwt");
    let token_one = "secret-jwt-alpha-0001";
    let token_two = "secret-jwt-beta-0002";
    fs::write(&token_path, format!("{token_one}\n")).unwrap();

    let mut up = ChildProcess::spawn(
        Command::new(BIN)
            .args([
                "up",
                &relay.url,
                "--rmw",
                "dds",
                "--msg-path",
                SCHEMAS,
                "--token-file",
                token_path.to_str().unwrap(),
            ])
            .env("ROS_DOMAIN_ID", domain.id().to_string())
            .env("ROS_LOCALHOST_ONLY", "1"),
    );

    let first_tok = timeout(DEADLINE, relay.tokens.recv())
        .await
        .expect("initial token not presented")
        .unwrap();
    assert_eq!(first_tok, token_one);
    assert_eq!(relay.accepted.load(Ordering::Relaxed), 1);

    // Wait for robot broadcast and claim an active teleop lease.
    let ros = timeout(
        DEADLINE,
        relay
            .origin
            .consume()
            .follow("ros", None)
            .unwrap()
            .available(),
    )
    .await
    .expect("ros broadcast not announced")
    .unwrap()
    .unwrap();
    let mut leases = moq_json::snapshot::Consumer::<LeaseSnapshot>::new(
        ros.track("lease").unwrap(),
        Default::default(),
    );
    let initial = timeout(DEADLINE, leases.next())
        .await
        .unwrap()
        .unwrap()
        .unwrap()
        .value;

    let cmd_route = relay
        .origin
        .route(
            ".ros/cmd/rank-3/driver",
            moq_net::origin::RouteOptions::hidden(),
        )
        .unwrap();
    let mut commands = cmd_route
        .broadcast()
        .create_track(
            "lease",
            moq_net::track::Info::default().with_timescale(moq_net::Timescale::MICRO),
        )
        .unwrap();
    let mut velocity = cmd_route
        .broadcast()
        .create_datagrams(
            "cmd_vel",
            moq_net::datagram::Info::default().with_timescale(moq_net::Timescale::MICRO),
        )
        .unwrap();
    cmd_route.announce().unwrap();
    let mut demand = commands.demand();
    timeout(DEADLINE, async {
        while !demand.wanted() {
            demand.wanted_changed().await.unwrap();
        }
        while velocity.priority().is_none() {
            velocity.priority_changed().await;
        }
    })
    .await
    .unwrap();

    let claim = json!({
        "kind": "claim",
        "grant_id": 1u64,
        "expected_broadcast_identity": initial.broadcast_identity,
        "expected_lease_epoch": initial.lease_epoch,
    });
    commands
        .write_frame(moq_net::frame::Frame::new(
            moq_net::Timestamp::from_micros(1).unwrap(),
            serde_json::to_vec(&claim).unwrap(),
        ))
        .unwrap();
    let granted = timeout(DEADLINE, leases.next())
        .await
        .unwrap()
        .unwrap()
        .unwrap()
        .value;
    assert_eq!(granted.owner, moq_ros_dds::operator_key("driver"));
    assert!(!granted.estop);

    // Atomically rotate the token file and notify via SIGHUP.
    let tmp_path = dir.path().join("relay.jwt.tmp");
    fs::write(&tmp_path, format!("{token_two}\n")).unwrap();
    fs::rename(&tmp_path, &token_path).unwrap();
    up.signal("HUP");

    let rotated_tok = timeout(DEADLINE, relay.tokens.recv())
        .await
        .expect("rotated token not presented in band")
        .unwrap();
    assert_eq!(rotated_tok, token_two);

    // The QUIC/MoQ session must NOT have reconnected, and E-stop must NOT have latched.
    assert_eq!(
        relay.accepted.load(Ordering::Relaxed),
        1,
        "token rotation caused a reconnect"
    );
    // Heartbeat + velocity frame still work under the same lease epoch.
    let hb = json!({
        "kind": "heartbeat",
        "grant_id": 1u64,
        "expected_broadcast_identity": granted.broadcast_identity,
        "expected_lease_epoch": granted.lease_epoch,
    });
    commands
        .write_frame(moq_net::frame::Frame::new(
            moq_net::Timestamp::from_micros(2).unwrap(),
            serde_json::to_vec(&hb).unwrap(),
        ))
        .unwrap();
    let frame = CmdVelFrame::new(granted.lease_epoch, moq_ros_dds::zero_twist_payload())
        .unwrap()
        .encode()
        .unwrap();
    velocity
        .write(moq_net::datagram::Datagram::new(
            moq_net::Timestamp::from_micros(2).unwrap(),
            frame,
        ))
        .unwrap();
    // No E-stop snapshot should arrive while we hold the lease.
    assert!(
        timeout(Duration::from_millis(250), leases.next())
            .await
            .is_err(),
        "unexpected lease change or E-stop during token rotation"
    );

    // Overwriting with an empty file + SIGHUP must fail loudly without dropping the session or printing secrets.
    fs::write(&token_path, "   \n").unwrap();
    up.signal("HUP");
    let mut saw_reload_error = false;
    let deadline = tokio::time::Instant::now() + Duration::from_secs(3);
    while tokio::time::Instant::now() < deadline {
        if let Ok(Some(line)) = timeout(Duration::from_millis(200), up.lines.recv()).await {
            assert!(!line.contains(token_one), "secret leaked in log");
            assert!(!line.contains(token_two), "secret leaked in log");
            if line.contains("token") && line.contains("empty") {
                saw_reload_error = true;
                break;
            }
        }
    }
    assert!(
        saw_reload_error,
        "expected loud error on empty rotated token file"
    );
    assert_eq!(relay.accepted.load(Ordering::Relaxed), 1);

    up.signal("TERM");
    let (code, output) = up.exit().await;
    assert_eq!(code, Some(0), "up exit failed:\n{output}");
    assert!(!output.contains(token_one), "secret leaked in output");
    assert!(!output.contains(token_two), "secret leaked in output");
}

#[test]
fn token_file_fails_closed_without_printing_secrets() {
    let dir = tempfile::tempdir().unwrap();
    let missing = dir.path().join("missing.jwt");
    let empty = dir.path().join("empty.jwt");
    let oversized = dir.path().join("oversized.jwt");
    let invalid = dir.path().join("invalid.jwt");
    let secret = "top-secret-token-should-never-appear";
    fs::write(&empty, "  \n\t\n").unwrap();
    fs::write(&oversized, format!("{secret}{}", "a".repeat(70_000))).unwrap();
    fs::write(&invalid, format!("{secret} second-word\n")).unwrap();

    for (path, expected) in [
        (&missing, "failed to open token file"),
        (&empty, "is empty"),
        (&oversized, "exceeds"),
        (&invalid, "invalid token"),
    ] {
        let output = Command::new(BIN)
            .args([
                "up",
                "tcp://127.0.0.1:1/bot",
                "--token-file",
                path.to_str().unwrap(),
            ])
            .env_remove("MOQ_TOKEN")
            .output()
            .unwrap();
        assert!(
            !output.status.success(),
            "expected failure for {}",
            path.display()
        );
        let stderr = String::from_utf8_lossy(&output.stderr);
        let stdout = String::from_utf8_lossy(&output.stdout);
        assert!(
            !stderr.contains(secret),
            "secret leaked to stderr: {stderr}"
        );
        assert!(
            !stdout.contains(secret),
            "secret leaked to stdout: {stdout}"
        );
        assert!(
            stderr.contains(expected),
            "expected {expected:?} in stderr for {}, got: {stderr}",
            path.display()
        );
    }
}
