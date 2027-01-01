//! Stop a real `moq-ros up` while an operator drives it over a TCP MoQ origin, and watch `/cmd_vel` from DDS.
#![cfg(unix)]

use futures_util::StreamExt;
use moq_ros_dds::{DdsConfig, RawCdrAdapter, open_rtps_participant, zero_twist_payload};
use std::{
    io::{BufRead, BufReader, Read},
    process::{Child, Command, Stdio},
    time::{Duration, Instant},
};
use tokio::{sync::mpsc, time::timeout};

const BIN: &str = env!("CARGO_BIN_EXE_moq-ros");
const SCHEMAS: &str = "../../tests/fixtures/ros_schema/jazzy/official";
const TWIST: &str = r#"{"linear":{"x":0.25,"y":0,"z":0},"angular":{"x":0,"y":0,"z":0}}"#;
const DEADLINE: Duration = Duration::from_secs(20);
/// Well below the 5 seconds after which a silent operator loses the lease, so a stop within it is the shutdown's.
const PROMPT: Duration = Duration::from_secs(4);
type Reader = rustdds::no_key::DataReader<Vec<u8>, RawCdrAdapter>;

/// A child process and every line that it prints.
struct Process {
    child: Child,
    lines: mpsc::UnboundedReceiver<String>,
}

impl Process {
    fn spawn(command: &mut Command) -> Self {
        let mut child = command
            .env_remove("MOQ_TOKEN")
            .env_remove("MOQ_OPERATOR_ID")
            .env_remove("AMENT_PREFIX_PATH")
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .unwrap();
        let (sender, lines) = mpsc::unbounded_channel();
        let pipes: [Box<dyn Read + Send>; 2] = [
            Box::new(child.stdout.take().unwrap()),
            Box::new(child.stderr.take().unwrap()),
        ];
        for pipe in pipes {
            let sender = sender.clone();
            std::thread::spawn(move || {
                for line in BufReader::new(pipe).lines().map_while(Result::ok) {
                    eprintln!("{line}");
                    let _ = sender.send(line);
                }
            });
        }
        Self { child, lines }
    }

    /// Wait for a line that contains `text`.
    async fn until(&mut self, text: &str) {
        let found = async {
            while let Some(line) = self.lines.recv().await {
                if line.contains(text) {
                    return;
                }
            }
            panic!("exited before {text:?}");
        };
        timeout(DEADLINE, found)
            .await
            .unwrap_or_else(|_| panic!("never printed {text:?}"));
    }

    fn signal(&self, name: &str) {
        let status = Command::new("kill")
            .args(["-s", name, &self.child.id().to_string()])
            .status()
            .unwrap();
        assert!(status.success());
    }

    /// Wait for the exit, and return its code with the rest of the output.
    async fn exit(&mut self) -> (Option<i32>, String) {
        let mut output = String::new();
        let closed = async {
            while let Some(line) = self.lines.recv().await {
                output += &line;
                output.push('\n');
            }
        };
        timeout(DEADLINE, closed).await.expect("still running");
        (self.child.wait().unwrap().code(), output)
    }
}

impl Drop for Process {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

/// A relay in this process, which sends its sessions to another host once `retire` is sent. No client follows, as the
/// host is not the one it dialed, so their connections end for good. After a plain disconnect they would dial again.
struct Relay {
    url: String,
    origin: moq_net::origin::Producer,
    retire: Option<tokio::sync::oneshot::Sender<()>>,
}

impl Relay {
    async fn new() -> Self {
        let mut listen = moq_tokio::listen::Config::default();
        listen.tcp.bind = Some("127.0.0.1:0".parse().unwrap());
        let server = listen.init(Default::default()).unwrap();
        let mut server = server.listen().await.unwrap();
        let url = format!("tcp://{}", server.tcp_local_addr().unwrap());
        let (retire, mut retired) = tokio::sync::oneshot::channel();
        let mut config = moq_net::origin::Config::default();
        config.proxy = true;
        let origin = moq_tokio::origin::spawn_config(config);
        let shared = origin.clone();
        tokio::spawn(async move {
            let mut sessions = Vec::new();
            loop {
                tokio::select! {
                    request = server.accept() => {
                        let request = request
                            .unwrap()
                            .with_publisher(shared.consume().with_hidden(true))
                            .with_subscriber(shared.clone());
                        sessions.push(request.ok().await.unwrap());
                    }
                    Ok(()) = &mut retired => break,
                }
            }
            let goaway = moq_net::goaway::Goaway::redirect("tcp://relay.invalid:4443");
            for session in &sessions {
                session.goaway(goaway.clone()).unwrap();
            }
            std::future::pending::<()>().await;
        });
        Self {
            url,
            origin,
            retire: Some(retire),
        }
    }

    /// Wait until an operator holds the lease.
    async fn leased(&self) {
        let path = moq_ros_dds::ros_bridge::broadcast_path(b"");
        // The child's connection log can precede the relay receiving its announcement.
        let ros = self
            .origin
            .consume()
            .follow(path, None)
            .unwrap()
            .available()
            .await
            .unwrap()
            .unwrap();
        let track = ros.track("lease").unwrap();
        let mut leases =
            moq_json::snapshot::Consumer::<serde_json::Value>::new(track, Default::default());
        while leases.next().await.unwrap().unwrap().value["owner"] == 0 {}
    }
}

async fn up(relay: &Relay, domain: u32) -> Process {
    let mut up = Process::spawn(
        Command::new(BIN)
            .args(["up", &relay.url, "--rmw", "dds", "--msg-path", SCHEMAS])
            .env("ROS_DOMAIN_ID", domain.to_string())
            .env("ROS_LOCALHOST_ONLY", "1"),
    );
    up.until("up connected").await;
    up
}

/// Hold the lease and drive forward.
fn drive(relay: &Relay, rate: u32) -> Process {
    Process::spawn(
        Command::new(BIN)
            .args(["topic", "pub", &relay.url, "/cmd_vel"])
            .args(["geometry_msgs/msg/Twist", TWIST, "--lease"])
            .args(["--rate", &rate.to_string(), "--msg-path", SCHEMAS])
            .args(["--command-path", ".ros/cmd/rank-3/driver"]),
    )
}

/// Dropping the participant would silence the reader.
fn reader(domain: u32, reliable: bool) -> (Reader, rustdds::DomainParticipant) {
    let node = open_rtps_participant(&DdsConfig {
        domain_id: domain,
        localhost_only: true,
        ..Default::default()
    })
    .unwrap();
    let qos = rustdds::QosPolicyBuilder::new();
    let qos = if reliable {
        qos.reliable(Duration::from_millis(100).into())
    } else {
        qos.best_effort()
    };
    let qos = qos
        .history(rustdds::dds::qos::policy::History::KeepLast { depth: 256 })
        .build();
    let ty = moq_ros_dds::dds_type_name("geometry_msgs/msg/Twist").unwrap();
    let kind = rustdds::TopicKind::NoKey;
    let topic = node
        .create_topic("rt/cmd_vel".into(), ty, &qos, kind)
        .unwrap();
    let reader = node
        .create_subscriber(&qos)
        .unwrap()
        .create_datareader_no_key(&topic, Some(qos))
        .unwrap();
    (reader, node)
}

/// Stop a driven robot with `stop`, and require that one zero Twist ends its motion.
async fn stops(
    domain: u32,
    reliable: bool,
    stop: impl FnOnce(&Process, &mut Relay),
) -> (Option<i32>, String) {
    let mut relay = Relay::new().await;
    let (reader, _node) = reader(domain, reliable);
    let mut twists = reader.async_bare_sample_stream();
    let mut up = up(&relay, domain).await;
    let _operator = drive(&relay, 20);
    let moving = timeout(DEADLINE, twists.next()).await.unwrap();
    assert_ne!(moving.unwrap().unwrap(), zero_twist_payload());

    let asked = Instant::now();
    stop(&up, &mut relay);
    let stopped = async { while twists.next().await.unwrap().unwrap() != zero_twist_payload() {} };
    timeout(PROMPT, stopped).await.expect("kept moving");
    let exit = up.exit().await;
    assert!(asked.elapsed() < PROMPT, "{:?}", asked.elapsed());
    // The writer is gone, so nothing can follow what is already here.
    let more = timeout(Duration::from_millis(200), twists.next()).await;
    assert!(more.is_err(), "{more:?}");
    exit
}

#[tokio::test(flavor = "multi_thread")]
async fn sigint_stops_the_robot() {
    let (code, log) = stops(102, true, |up, _| up.signal("INT")).await;
    assert_eq!(code, Some(0), "{log}");
    assert_eq!(log, "");
}

#[tokio::test(flavor = "multi_thread")]
async fn sigterm_stops_the_robot_with_a_best_effort_reader() {
    let (code, log) = stops(103, false, |up, _| up.signal("TERM")).await;
    assert_eq!(code, Some(0), "{log}");
    assert_eq!(log, "");
}

#[tokio::test(flavor = "multi_thread")]
async fn a_lost_relay_stops_the_robot() {
    let (code, log) = stops(104, true, |_, relay| {
        relay.retire.take().unwrap().send(()).unwrap();
    })
    .await;
    assert_eq!(code, Some(2), "{log}");
    assert!(log.contains("up connection closed"), "{log}");
}

#[tokio::test(flavor = "multi_thread")]
async fn an_idle_robot_gets_no_twist() {
    let relay = Relay::new().await;
    let (reader, _node) = reader(105, true);
    let mut twists = reader.async_bare_sample_stream();
    let mut up = up(&relay, 105).await;
    // Give discovery time to match the reader, so a stray Twist would arrive.
    let early = timeout(Duration::from_secs(1), twists.next()).await;
    assert!(early.is_err(), "{early:?}");
    up.signal("TERM");
    let (code, log) = up.exit().await;
    assert_eq!((code, log.as_str()), (Some(0), ""));
    let late = timeout(Duration::from_millis(200), twists.next()).await;
    assert!(late.is_err(), "{late:?}");
}

#[tokio::test(flavor = "multi_thread")]
async fn a_missing_reader_does_not_hold_the_exit() {
    let relay = Relay::new().await;
    let mut up = up(&relay, 106).await;
    let _operator = drive(&relay, 20);
    timeout(DEADLINE, relay.leased()).await.unwrap();
    up.signal("TERM");
    let (code, log) = up.exit().await;
    // It warns when it waited for an acknowledgement in vain.
    assert_eq!((code, log.as_str()), (Some(0), ""));
}

/// The `/cmd_vel` reader that the tests below freeze. It runs in a process of its own, which they start.
#[test]
fn frozen_reader() {
    let Ok(domain) = std::env::var("FROZEN_READER_DOMAIN") else {
        return;
    };
    let (mut twists, _node) = reader(domain.parse().unwrap(), true);
    loop {
        if twists.take_next_sample().unwrap().is_some() {
            println!("moving");
        }
        std::thread::sleep(Duration::from_millis(10));
    }
}

/// Drive a robot whose reader stops acknowledging, as when its process hangs.
async fn frozen(domain: u32, rate: u32) -> (Process, Process, Process, Relay) {
    let relay = Relay::new().await;
    let mut node = Process::spawn(
        Command::new(std::env::current_exe().unwrap())
            .args(["--exact", "frozen_reader", "--nocapture"])
            .env("FROZEN_READER_DOMAIN", domain.to_string()),
    );
    let up = up(&relay, domain).await;
    let operator = drive(&relay, rate);
    node.until("moving").await;
    node.signal("STOP");
    (up, operator, node, relay)
}

#[tokio::test(flavor = "multi_thread")]
async fn a_frozen_reader_holds_the_exit_only_briefly() {
    let (mut up, mut operator, _node, _relay) = frozen(107, 5).await;
    // Some commands are now unacknowledged, but the writer still has room for the last one.
    tokio::time::sleep(Duration::from_millis(500)).await;
    let asked = Instant::now();
    up.signal("TERM");
    // The session is open for the whole wait, so the operator learns why it lost control.
    operator.until("e-stopped").await;
    let (code, log) = up.exit().await;
    assert!(asked.elapsed() < PROMPT, "{:?}", asked.elapsed());
    assert_eq!(code, Some(0), "{log}");
    assert!(log.contains("did not acknowledge"), "{log}");
    assert!(!log.contains("could not stop"), "{log}");
}

#[tokio::test(flavor = "multi_thread")]
async fn a_failed_stop_is_logged_and_still_exits_cleanly() {
    // Fill the 4096 samples that RustDDS keeps for the reader. From then on each write blocks for 100 ms and fails, so
    // commands arrive faster than the bridge can drop them.
    let (mut up, _operator, _node, _relay) = frozen(108, 2000).await;
    up.until("dropping cmd_vel").await;
    let asked = Instant::now();
    up.signal("TERM");
    let (code, log) = up.exit().await;
    assert!(asked.elapsed() < PROMPT, "{:?}", asked.elapsed());
    assert_eq!(code, Some(0), "{log}");
    assert!(log.contains("could not stop /cmd_vel"), "{log}");
}

/// Every viewer of a latched camera gets its one image, including one who comes back after `up` released the encoder.
#[tokio::test(flavor = "multi_thread")]
async fn a_returning_viewer_gets_the_latched_image() {
    use rustdds::dds::qos::policy::{Durability, History};
    const DOMAIN: u32 = 109;
    let relay = Relay::new().await;
    let _up = up(&relay, DOMAIN).await;

    let node = open_rtps_participant(&DdsConfig {
        domain_id: DOMAIN,
        localhost_only: true,
        ..Default::default()
    })
    .unwrap();
    let qos = rustdds::QosPolicyBuilder::new()
        .reliable(Duration::from_millis(100).into())
        .durability(Durability::TransientLocal)
        .history(History::KeepLast { depth: 1 })
        .build();
    let ty = moq_ros_dds::dds_type_name("sensor_msgs/msg/Image").unwrap();
    let kind = rustdds::TopicKind::NoKey;
    let topic = (node.create_topic("rt/front".into(), ty, &qos, kind)).unwrap();
    let writer = (node.create_publisher(&qos).unwrap())
        .create_datawriter_no_key::<Vec<u8>, RawCdrAdapter>(&topic, Some(qos))
        .unwrap();
    writer.write(image(320, 240), None).unwrap();

    let origin = moq_tokio::origin::spawn();
    let _connection = moq_tokio::connect::Config::default()
        .init(Default::default())
        .unwrap()
        .with_subscriber(origin.clone())
        .connect(relay.url.parse::<url::Url>().unwrap())
        .await
        .unwrap();
    let path = moq_ros_dds::ros_bridge::camera_path(b"", b"/front");
    let camera = async {
        origin
            .consume()
            .follow(path, None)
            .unwrap()
            .available()
            .await
    };
    let camera = timeout(DEADLINE, camera).await.unwrap().unwrap().unwrap();
    for released in ["video", "video.g2"] {
        let returns = async {
            // A relay can bridge a short absence, and then `up` has nothing to release. Whether it did or not, a viewer
            // who returns gets the image.
            while watch(&camera).await == released {
                tokio::time::sleep(Duration::from_millis(50)).await;
            }
        };
        timeout(DEADLINE, returns)
            .await
            .unwrap_or_else(|_| panic!("no image after {released}"));
    }
}

/// Visit the camera until a keyframe arrives, and return the name of its track.
async fn watch(camera: &moq_net::broadcast::Consumer) -> String {
    use moq_mux::{catalog::Stream as _, container::Read};
    let catalog = moq_mux::catalog::hang::Catalog::DEFAULT_NAME;
    let mut catalogs = moq_mux::catalog::Consumer::<()>::hang(camera.track(catalog).unwrap());
    loop {
        let video = catalogs.next().await.unwrap().unwrap().value.video;
        let Some((name, config)) = video.renditions.into_iter().next() else {
            continue;
        };
        let size = (config.coded_width, config.coded_height);
        assert_eq!(size, (Some(320), Some(240)));
        let wire = moq_mux::catalog::hang::Wire::try_from(&config).unwrap();
        let Ok(track) = camera.track(&name).unwrap().subscribe(None).await else {
            continue;
        };
        // A track that ended while this viewer arrived is replaced in the next catalog.
        let mut reader = moq_mux::container::Consumer::new(track, wire);
        while let Ok(Some(read)) = reader.read().await {
            if matches!(read, Read::Frame { frame, .. } if frame.keyframe && !frame.payload.is_empty())
            {
                return name;
            }
        }
    }
}

/// A little-endian `sensor_msgs/msg/Image`.
fn image(width: u32, height: u32) -> Vec<u8> {
    let words = [
        // The stamp, then the frame id "cam", whose size counts its NUL.
        1,
        2,
        4,
        u32::from_le_bytes(*b"cam\0"),
        height,
        width,
        // The encoding "rgb8" and its NUL, is_bigendian, and padding.
        5,
        u32::from_le_bytes(*b"rgb8"),
        0,
        width * 3,
        width * 3 * height,
    ];
    let mut cdr = vec![0, 1, 0, 0];
    cdr.extend(words.into_iter().flat_map(u32::to_le_bytes));
    cdr.resize(cdr.len() + (width * 3 * height) as usize, 90);
    cdr
}
