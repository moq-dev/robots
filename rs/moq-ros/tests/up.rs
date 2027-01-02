//! Stop a real `moq-ros up` while an operator drives it over a TCP MoQ origin, and watch `/cmd_vel` from DDS.
#![cfg(unix)]

use futures_util::StreamExt;
use moq_ros::rpc::{self, RpcTransport};
use moq_ros_dds::{DdsConfig, RawCdrAdapter, open_rtps_participant, zero_twist_payload};
use std::{
    io::{BufRead, BufReader, Read},
    process::{Child, Command, Stdio},
    sync::{
        Arc,
        atomic::{AtomicUsize, Ordering},
    },
    time::{Duration, Instant},
};
use tokio::{sync::mpsc, time::timeout};

#[path = "common/dds.rs"]
mod dds;
#[path = "common/process.rs"]
mod process;
#[path = "up/restart.rs"]
mod restart;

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
    async fn until(&mut self, text: &str) -> String {
        let found = async {
            while let Some(line) = self.lines.recv().await {
                if line.contains(text) {
                    return line;
                }
            }
            panic!("exited before {text:?}");
        };
        timeout(DEADLINE, found)
            .await
            .unwrap_or_else(|_| panic!("never printed {text:?}"))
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
    accepted: Arc<AtomicUsize>,
    retire: Option<tokio::sync::oneshot::Sender<()>>,
    task: tokio::task::JoinHandle<()>,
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
        let accepted = Arc::new(AtomicUsize::new(0));
        let count = accepted.clone();
        let task = tokio::spawn(async move {
            let mut sessions = Vec::new();
            loop {
                tokio::select! {
                    biased;
                    // Dropping the fixture stops the listener before runtime
                    // teardown can cancel its TCP accept task.
                    signal = &mut retired => match signal {
                        Ok(()) => break,
                        Err(_) => return,
                    },
                    request = server.accept() => {
                        count.fetch_add(1, Ordering::Relaxed);
                        let request = request
                            .unwrap()
                            .with_publisher(shared.consume().with_hidden(true))
                            .with_subscriber(shared.clone());
                        sessions.push(request.ok().await.unwrap());
                    }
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
            accepted,
            retire: Some(retire),
            task,
        }
    }

    async fn leases(&self) -> moq_json::snapshot::Consumer<rpc::LeaseSnapshot> {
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
        moq_json::snapshot::Consumer::new(track, Default::default())
    }

    /// Wait until an operator holds the lease.
    async fn leased(&self) {
        let mut leases = self.leases().await;
        while leases.next().await.unwrap().unwrap().value.owner == 0 {}
    }
}

async fn up(relay: &Relay, domain: u32) -> Process {
    start_up(&relay.url, domain, &[]).await.0
}

async fn start_up(url: &str, domain: u32, args: &[&str]) -> (Process, rustdds::GUID) {
    let mut up = Process::spawn(
        Command::new(BIN)
            .args(["up", url, "--rmw", "dds", "--msg-path", SCHEMAS])
            .args(args)
            .env("ROS_DOMAIN_ID", domain.to_string())
            .env("ROS_LOCALHOST_ONLY", "1"),
    );
    let ready = up.until("up connected").await;
    let (_, guid) = ready.rsplit_once(" cmd_vel_writer=").unwrap();
    let guid = u128::from_str_radix(guid, 16).unwrap().to_be_bytes();
    (up, rustdds::GUID::from_bytes(guid))
}

#[tokio::test(flavor = "multi_thread")]
async fn up_drops_a_raw_legacy_publish_on_the_lease_track() {
    let domain = dds::claim_dds_domain();
    let relay = Relay::new().await;
    let mut robot = up(&relay, domain.id()).await;
    let (_route, mut track) = command_path(&relay, ".ros/cmd/legacy");
    let payload = serde_json::json!({
        "kind":"publish","topic":"/command","type":"std_msgs/msg/String",
        "type_hash":STRING_HASH,"payload":COMMAND,
    });
    track
        .write_frame(moq_net::frame::Frame::new(
            moq_net::Timestamp::from_millis(1).unwrap(),
            payload.to_string().into_bytes(),
        ))
        .unwrap();
    robot.until("dropping malformed command").await;
    // The RPC acceptor reserves "robot". A command-only operator may still use it.
    let mut driver = Process::spawn(
        Command::new(BIN)
            .args([
                "topic",
                "pub",
                &relay.url,
                "/cmd_vel",
                "geometry_msgs/msg/Twist",
                TWIST,
            ])
            .args([
                "--once",
                "--lease",
                "--command-path",
                ".ros/cmd/robot",
                "--msg-path",
                SCHEMAS,
            ]),
    );
    let (code, output) = driver.exit().await;
    assert_eq!(code, Some(0), "{output}");
}

fn command_path(relay: &Relay, path: &str) -> (moq_net::origin::Route, moq_net::track::Producer) {
    let route = relay
        .origin
        .route(path, moq_net::origin::RouteOptions::hidden())
        .unwrap();
    let track = route
        .broadcast()
        .create_track(
            "lease",
            moq_net::track::Info::default()
                .with_timescale(moq_net::Timescale::MICRO)
                .with_max_age(None),
        )
        .unwrap();
    route.announce().unwrap();
    (route, track)
}

const STRING_HASH: &str = "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18";
const COMMAND: &[u8] = b"\0\x01\0\0\x04\0\0\0go!\0";

async fn publishing_robot(relay: &Relay, rmw: &str, domain: u32) -> Process {
    let config = tempfile::NamedTempFile::new().unwrap();
    std::fs::write(
        config.path(),
        r#"include_prefixes = ["/"]
           publish_topics = ["/", "/command", "/missing", "/no_match", "/robot/cmd_vel", "/steering"]"#,
    )
    .unwrap();
    let mut robot = Process::spawn(
        Command::new(BIN)
            .args([
                "up",
                &relay.url,
                "--rmw",
                rmw,
                "--msg-path",
                SCHEMAS,
                "--config",
            ])
            .arg(config.path())
            .env("ROS_DOMAIN_ID", domain.to_string())
            .env("ROS_LOCALHOST_ONLY", "1"),
    );
    robot.until("up connected").await;
    robot
}

async fn motion_refused(relay: &Relay) {
    let schemas = moq_ros_dds::SchemaCatalog::from_prefixes([SCHEMAS]).unwrap();
    let lease = relay.leases().await.next().await.unwrap().unwrap().value;
    let fence = rpc::CausalFence::new(lease.broadcast_identity, lease.lease_epoch).unwrap();
    let transport =
        rpc::MoqSocketTransport::new(relay.origin.clone(), relay.origin.consume(), "pilot")
            .unwrap();
    for (topic, ty, value) in [
        ("/robot/cmd_vel", "std_msgs/msg/String", r#"{"data":"go!"}"#),
        ("/steering", "geometry_msgs/msg/Twist", TWIST),
    ] {
        let before = relay.accepted.load(Ordering::Relaxed);
        let mut client = Process::spawn(
            Command::new(BIN).args(["topic", "pub", &relay.url, topic, ty, value, "--once"]),
        );
        let (code, log) = client.exit().await;
        assert_eq!(code, Some(2), "{log}");
        assert!(log.contains("TopicNotPublishable"), "{log}");
        assert_eq!(relay.accepted.load(Ordering::Relaxed), before);

        // Bypass the CLI guard. The robot must refuse a correctly fenced
        // write even with an exact allowlist entry and a matching subscriber.
        let path = rpc::publish_track_path("", topic).unwrap();
        let request = rpc::RpcFrame::new(
            rpc::RpcKind::TopicPublish,
            &schemas.get(ty).unwrap().type_hash,
            fence.clone(),
            schemas.compiled(ty).unwrap().encode(value).unwrap(),
        )
        .unwrap();
        let reply = transport
            .dial(&path, request)
            .unwrap()
            .single()
            .await
            .unwrap();
        assert_eq!(
            reply.status.unwrap().code,
            rpc::RpcStatusCode::TopicNotPublishable
        );
    }
}

async fn topic_pub(relay: &Relay, topic: &str, extra: &[&str], expected: i32) -> String {
    let before = relay.accepted.load(Ordering::Relaxed);
    let mut client = Process::spawn(
        Command::new(BIN)
            .args([
                "topic",
                "pub",
                &relay.url,
                topic,
                "std_msgs/msg/String",
                r#"{"data":"go!"}"#,
                "--once",
                "--json",
            ])
            .args(extra),
    );
    let (code, log) = client.exit().await;
    assert_eq!(code, Some(expected), "{log}");
    assert_eq!(relay.accepted.load(Ordering::Relaxed), before + 1);
    log
}

#[tokio::test(flavor = "multi_thread")]
async fn topic_pub_uses_one_fenced_session_and_waits_for_dds() {
    let domain = dds::claim_dds_domain();
    let relay = Relay::new().await;
    let node = open_rtps_participant(&domain.dds_config()).unwrap();
    let qos = rustdds::QosPolicyBuilder::new()
        .reliable(Duration::from_millis(100).into())
        .build();
    let subscriber = node.create_subscriber(&qos).unwrap();
    let reader = |name: &str, ty: &str| {
        let topic = node
            .create_topic(
                format!("rt/{name}"),
                moq_ros_dds::dds_type_name(ty).unwrap(),
                &qos,
                rustdds::TopicKind::NoKey,
            )
            .unwrap();
        subscriber
            .create_datareader_no_key::<Vec<u8>, RawCdrAdapter>(&topic, Some(qos.clone()))
            .unwrap()
            .async_bare_sample_stream()
    };
    let mut commands = reader("command", "std_msgs/msg/String");
    let _denied = reader("not_listed", "std_msgs/msg/String");
    let _velocity = reader("robot/cmd_vel", "std_msgs/msg/String");
    let _steering = reader("steering", "geometry_msgs/msg/Twist");
    let _robot = publishing_robot(&relay, "dds", domain.id()).await;
    timeout(DEADLINE, motion_refused(&relay)).await.unwrap();
    for args in [&[][..], &["--lease", "--command-path", ".ros/cmd/alice"]] {
        let log = topic_pub(&relay, "/command", args, 0).await;
        assert!(log.contains(r#""published":true"#), "{log}");
        assert_eq!(
            timeout(DEADLINE, commands.next())
                .await
                .unwrap()
                .unwrap()
                .unwrap(),
            COMMAND
        );
    }
    let denied = topic_pub(&relay, "/not_listed", &[], 2).await;
    assert!(denied.contains("TopicNotPublishable"), "{denied}");
}

// An actual up process uses rmw_zenoh's fixed router endpoint. Run this
// separately so concurrent auto-detection tests never see this test router.
#[tokio::test(flavor = "multi_thread")]
#[ignore = "requires exclusive use of the local rmw_zenoh router port (7447)"]
async fn zenoh_topic_pub_needs_both_ros_liveliness_and_a_transport_match() {
    let domain = dds::claim_dds_domain();
    let domain_id = domain.id();
    let router = zenoh::open(
        zenoh::Config::from_json5(
            r#"{mode:"router",listen:{endpoints:["tcp/127.0.0.1:7447"]},
        scouting:{multicast:{enabled:false},gossip:{enabled:false}}}"#,
        )
        .unwrap(),
    )
    .await
    .unwrap();
    let wire = "std_msgs::msg::dds_::String_";
    let schemas = moq_ros_dds::SchemaCatalog::from_prefixes([SCHEMAS]).unwrap();
    let twist = "geometry_msgs::msg::dds_::Twist_";
    let hash = schemas
        .get("geometry_msgs/msg/Twist")
        .unwrap()
        .type_hash
        .as_str();
    let key = |name: &str| format!("{domain_id}/{name}/{wire}/{STRING_HASH}");
    let mut tokens = Vec::new();
    for (id, name, kind, wire, hash) in [
        (1, "command", "MS", wire, STRING_HASH),
        (2, "missing", "MP", wire, STRING_HASH),
        (3, "no_match", "MS", wire, STRING_HASH),
        (4, "robot%cmd_vel", "MS", wire, STRING_HASH),
        (5, "steering", "MS", twist, hash),
    ] {
        let token = format!(
            "@ros2_lv/{domain_id}/{}/0/{id}/{kind}/%/%/native/%{name}/{wire}/{hash}/::,32:,:,:,,",
            router.zid()
        );
        tokens.push(router.liveliness().declare_token(token).await.unwrap());
    }
    let sub = router.declare_subscriber(key("command")).await.unwrap();
    let untracked = router.declare_subscriber(key("missing")).await.unwrap();
    let velocity = router
        .declare_subscriber(key("robot/cmd_vel"))
        .await
        .unwrap();
    let steering = router
        .declare_subscriber(format!("{domain_id}/steering/{twist}/{hash}"))
        .await
        .unwrap();
    let relay = Relay::new().await;
    let _robot = publishing_robot(&relay, "zenoh", domain_id).await;
    timeout(DEADLINE, motion_refused(&relay)).await.unwrap();
    assert!(velocity.try_recv().unwrap().is_none());
    assert!(steering.try_recv().unwrap().is_none());
    let log = topic_pub(&relay, "/command", &[], 0).await;
    assert!(log.contains("unacknowledged"), "{log}");
    let sample = timeout(DEADLINE, sub.recv_async()).await.unwrap().unwrap();
    assert_eq!(sample.payload().to_bytes().as_ref(), COMMAND);
    assert_eq!(
        sample.congestion_control(),
        zenoh::qos::CongestionControl::Drop
    );
    let denied = topic_pub(&relay, "/missing", &[], 2).await;
    assert!(denied.contains("TopicNotPublishable"), "{denied}");
    assert!(untracked.try_recv().unwrap().is_none());
    let unmatched = topic_pub(&relay, "/no_match", &[], 2).await;
    assert!(unmatched.contains("Timeout"), "{unmatched}");

    // Change only the epoch after the RPC passed initial admission, while
    // the robot is waiting for a matching subscriber. Even the new owner
    // must not be able to apply an input from the previous epoch.
    let writers = router
        .liveliness()
        .declare_subscriber(format!("@ros2_lv/{domain_id}/*/*/*/MP/**"))
        .await
        .unwrap();
    let change = async {
        loop {
            let event = writers.recv_async().await.unwrap();
            if event.kind() == zenoh::sample::SampleKind::Put
                && event.key_expr().as_str().contains("/%no_match/")
            {
                break;
            }
        }
        let (route, mut track) = command_path(&relay, ".ros/cmd/alice");
        track
            .write_frame(moq_net::frame::Frame::new(
                moq_net::Timestamp::from_millis(1).unwrap(),
                br#"{"kind":"claim","expected_lease_epoch":0,"grant_id":1}"#.to_vec(),
            ))
            .unwrap();
        relay.leased().await;
        let late = router.declare_subscriber(key("no_match")).await.unwrap();
        (route, track, late)
    };
    let (log, changed) = tokio::join!(
        topic_pub(
            &relay,
            "/no_match",
            &["--command-path", ".ros/cmd/alice"],
            2
        ),
        timeout(DEADLINE, change)
    );
    let (_route, _track, late) = changed.unwrap();
    assert!(log.contains("StaleFence"), "{log}");
    assert!(late.try_recv().unwrap().is_none());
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
    (twist_reader(&node, reliable), node)
}

fn twist_reader(node: &rustdds::DomainParticipant, reliable: bool) -> Reader {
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
    node.create_subscriber(&qos)
        .unwrap()
        .create_datareader_no_key(&topic, Some(qos))
        .unwrap()
}

fn twists(
    reader: Reader,
    writer: rustdds::GUID,
) -> impl futures_util::Stream<Item = (i64, Vec<u8>)> + Unpin {
    reader.async_sample_stream().filter_map(move |sample| {
        let sample = sample.unwrap();
        let id = sample.sample_info().sample_identity();
        let ours = id.writer_guid == writer;
        eprintln!(
            "cmd_vel {id:?} ours={ours} zero={}",
            *sample.value() == zero_twist_payload()
        );
        std::future::ready(ours.then(|| (id.sequence_number.into(), sample.into_value())))
    })
}

/// Stop a driven robot with `stop`, and require that one zero Twist ends its motion.
async fn stops(reliable: bool, stop: impl FnOnce(&Process, &mut Relay)) -> (Option<i32>, String) {
    let domain = dds::claim_dds_domain();
    let mut relay = Relay::new().await;
    let (reader, node) = reader(domain.id(), reliable);
    let (mut up, writer) = start_up(&relay.url, domain.id(), &[]).await;
    let mut live = twists(reader, writer);
    let _operator = drive(&relay, 20);
    let (moving, sample) = timeout(DEADLINE, live.next()).await.unwrap().unwrap();
    assert_ne!(sample, zero_twist_payload());

    let asked = Instant::now();
    stop(&up, &mut relay);
    let stopped = async {
        // Deliberately read after shutdown, as a descheduled observer would.
        let exit = up.exit().await;
        assert!(!exit.1.contains("did not acknowledge"), "{exit:?}");
        assert!(!exit.1.contains("could not stop"), "{exit:?}");
        // RustDDS 0.15.1 forgets the reliable sequence frontier on unmatch.
        // The sole reader during the run was reliable when requested. Open
        // a timestamp cursor on that participant's topic cache *after exit*
        // so it can only see what the reliable reader actually received.
        let mut twists = if reliable {
            let mut cached = twists(twist_reader(&node, false), writer);
            assert_eq!(cached.next().await.unwrap(), (moving, sample));
            cached
        } else {
            live
        };
        let mut last = moving;
        loop {
            let (sequence, payload) = twists.next().await.unwrap();
            assert!(sequence > last);
            if reliable {
                assert_eq!(sequence, last + 1);
            }
            last = sequence;
            if payload == zero_twist_payload() {
                break;
            }
        }
        (exit, twists)
    };
    let (exit, mut twists) = timeout(PROMPT, stopped).await.expect("kept moving");
    assert!(asked.elapsed() < PROMPT, "{:?}", asked.elapsed());
    // The writer is gone, so nothing can follow what is already here.
    let more = timeout(Duration::from_millis(200), twists.next()).await;
    assert!(more.is_err(), "{more:?}");
    exit
}

#[tokio::test(flavor = "multi_thread")]
async fn sigint_stops_the_robot() {
    let (code, log) = stops(true, |up, _| up.signal("INT")).await;
    assert_eq!(code, Some(0), "{log}");
    assert_eq!(log, "");
}

#[tokio::test(flavor = "multi_thread")]
async fn sigterm_stops_the_robot_with_a_best_effort_reader() {
    let (code, log) = stops(false, |up, _| up.signal("TERM")).await;
    assert_eq!(code, Some(0), "{log}");
    assert_eq!(log, "");
}

#[tokio::test(flavor = "multi_thread")]
async fn a_lost_relay_stops_the_robot() {
    let (code, log) = stops(true, |_, relay| {
        relay.retire.take().unwrap().send(()).unwrap();
    })
    .await;
    assert_eq!(code, Some(2), "{log}");
    assert!(log.contains("up connection closed"), "{log}");
}

#[tokio::test(flavor = "multi_thread")]
async fn an_idle_robot_gets_no_twist() {
    let domain = dds::claim_dds_domain();
    let relay = Relay::new().await;
    let (reader, _node) = reader(domain.id(), true);
    let mut twists = reader.async_bare_sample_stream();
    let mut up = up(&relay, domain.id()).await;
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
    let domain = dds::claim_dds_domain();
    let relay = Relay::new().await;
    let mut up = up(&relay, domain.id()).await;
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
    let domain = dds::claim_dds_domain();
    let (mut up, mut operator, _node, _relay) = frozen(domain.id(), 5).await;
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
    let domain = dds::claim_dds_domain();
    let (mut up, _operator, _node, _relay) = frozen(domain.id(), 2000).await;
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
    let domain = dds::claim_dds_domain();
    let relay = Relay::new().await;
    let _up = up(&relay, domain.id()).await;

    let node = open_rtps_participant(&domain.dds_config()).unwrap();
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
    drop(relay.retire);
    relay.task.await.unwrap();
}

/// Visit the camera until a keyframe arrives, and return the name of its track.
async fn watch(camera: &moq_net::broadcast::Consumer) -> String {
    use moq_mux::{catalog::Stream as _, container::Read};
    let catalog = moq_mux::catalog::hang::Catalog::DEFAULT_NAME;
    let mut catalogs = moq_mux::catalog::Consumer::<()>::hang(camera.track(catalog).unwrap());
    loop {
        let video = catalogs.next().await.unwrap().unwrap().value.video;
        eprintln!("camera catalog {:?}", video.renditions.keys());
        let Some((name, config)) = video.renditions.into_iter().next() else {
            continue;
        };
        let size = (config.coded_width, config.coded_height);
        assert_eq!(size, (Some(320), Some(240)));
        let wire = moq_mux::catalog::hang::Wire::try_from(&config).unwrap();
        let Ok(track) = camera.track(&name).unwrap().subscribe(None).await else {
            continue;
        };
        eprintln!("subscribed to {name}");
        // A track that ended while this viewer arrived is replaced in the next catalog.
        let mut reader = moq_mux::container::Consumer::new(track, wire);
        while let Ok(Some(read)) = reader.read().await {
            if matches!(read, Read::Frame { frame, .. } if frame.keyframe && !frame.payload.is_empty())
            {
                eprintln!("keyframe on {name}");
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

type Catalogs = moq_json::snapshot::Consumer<serde_json::Value>;
type StringWriter = rustdds::no_key::DataWriter<Vec<u8>, RawCdrAdapter>;

async fn catalogs(relay: &Relay) -> Catalogs {
    let path = moq_ros_dds::ros_bridge::broadcast_path(b"");
    let ros = relay
        .origin
        .consume()
        .follow(path, None)
        .unwrap()
        .available()
        .await
        .unwrap()
        .unwrap();
    Catalogs::new(ros.track("catalog").unwrap(), Default::default())
}

/// Read catalogs until one lists the topic, or until one does not.
async fn until_listed(catalogs: &mut Catalogs, name: &str, listed: bool) {
    timeout(DEADLINE, async {
        loop {
            let doc = catalogs.next().await.unwrap().unwrap().value;
            let topics = doc["topics"].as_array().unwrap();
            if topics.iter().any(|t| t["name"] == name) == listed {
                break;
            }
        }
    })
    .await
    .unwrap_or_else(|_| panic!("{name} never became listed={listed}"));
}

fn string_writer(node: &rustdds::DomainParticipant, name: &str) -> StringWriter {
    let qos = rustdds::QosPolicyBuilder::new()
        .reliable(Duration::from_millis(100).into())
        .build();
    let ty = moq_ros_dds::dds_type_name("std_msgs/msg/String").unwrap();
    let topic = node
        .create_topic(format!("rt{name}"), ty, &qos, rustdds::TopicKind::NoKey)
        .unwrap();
    node.create_publisher(&qos)
        .unwrap()
        .create_datawriter_no_key(&topic, Some(qos))
        .unwrap()
}

/// Wait until the bridge reads this writer.
async fn subscribed(writer: &StringWriter) {
    use futures_util::StreamExt;
    use rustdds::{StatusEvented, dds::statusevents::DataWriterStatus};
    let mut events = writer.as_async_status_stream();
    timeout(DEADLINE, async {
        loop {
            if let DataWriterStatus::PublicationMatched { current, .. } =
                events.next().await.unwrap()
                && current.count() > 0
            {
                break;
            }
        }
    })
    .await
    .expect("the bridge never subscribed");
}

/// A driver that restarts must not cost its viewers or a recording their
/// subscription.
#[tokio::test(flavor = "multi_thread")]
async fn a_returning_node_continues_its_track() {
    let domain = dds::claim_dds_domain();
    let relay = Relay::new().await;
    let _robot = up(&relay, domain.id()).await;
    let mut catalogs = catalogs(&relay).await;
    let node = open_rtps_participant(&domain.dds_config()).unwrap();
    let writer = string_writer(&node, "/driver");
    until_listed(&mut catalogs, "/driver", true).await;
    let ros = relay
        .origin
        .consume()
        .request(moq_ros_dds::ros_bridge::broadcast_path(b""), None)
        .await
        .unwrap();
    let mut samples = ros
        .track("t/%2Fdriver")
        .unwrap()
        .subscribe(None)
        .await
        .unwrap()
        .ordered();
    for (writer, text) in [(Some(writer), b"one\0"), (None, b"two\0")] {
        let writer = writer.unwrap_or_else(|| string_writer(&node, "/driver"));
        subscribed(&writer).await;
        let sample = [b"\x00\x01\0\0\x04\0\0\0", &text[..]].concat();
        writer.write(sample.clone(), None).unwrap();
        let mut group = timeout(DEADLINE, samples.next_group())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        assert_eq!(group.read_frame().await.unwrap().unwrap().payload, sample);
        drop(writer);
        // Discovery reports one node's changes in order, so once a later topic
        // is listed the bridge has also seen the writer leave.
        let later = format!("/after_{}", text[0]);
        let _writer = string_writer(&node, &later);
        until_listed(&mut catalogs, &later, true).await;
    }
}

fn dump(relay: &Relay, out: &std::path::Path) -> Process {
    Process::spawn(
        Command::new(BIN)
            .args(["dump", &relay.url, "--from", "-30s", "--out"])
            .arg(out),
    )
}

/// The flight recorder exists for incidents, so a node that crashes must not
/// take its last messages with it.
#[tokio::test(flavor = "multi_thread")]
async fn a_dump_keeps_the_last_messages_of_a_departed_node() {
    let domain = dds::claim_dds_domain();
    let relay = Relay::new().await;
    let (_robot, _) = start_up(&relay.url, domain.id(), &["--ring", "30s"]).await;
    let mut catalogs = catalogs(&relay).await;
    let node = open_rtps_participant(&domain.dds_config()).unwrap();

    let writer = string_writer(&node, "/crashing");
    subscribed(&writer).await;
    let last = b"\x00\x01\0\0\x05\0\0\0last\0\0\0\0".to_vec();
    writer.write(last.clone(), None).unwrap();
    assert!(writer.async_wait_for_acknowledgments().await.unwrap());
    drop(writer);
    // Discovery reports one node's changes in order, so once a later topic is
    // listed the bridge has also seen the first writer leave.
    for name in ["/later", "/latest"] {
        let _writer = string_writer(&node, name);
        until_listed(&mut catalogs, name, true).await;
    }

    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("incident.mcap");
    let (code, log) = timeout(DEADLINE, dump(&relay, &path).exit()).await.unwrap();
    assert_eq!(code, Some(0), "{log}");
    let bytes = std::fs::read(path).unwrap();
    let kept: Vec<_> = mcap::MessageStream::new(&bytes)
        .unwrap()
        .map(Result::unwrap)
        .filter(|m| m.channel.topic == "/crashing")
        .map(|m| m.data.into_owned())
        .collect();
    assert_eq!(kept, [last]);
}
