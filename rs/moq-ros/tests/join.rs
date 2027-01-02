//! Exercise publisher generations and process shutdown against real DDS and a TCP MoQ origin.
#![cfg(unix)]

use moq_ros::rpc;
use moq_ros_dds::{RawCdrAdapter, open_rtps_participant};
use serde_json::{Value, json};
use std::process::{Child, Command, ExitStatus};
use std::time::Duration;
use tokio::time::timeout;

#[path = "common/dds.rs"]
mod dds;
#[path = "common/process.rs"]
mod process;

// One ordinary ROS RPC deadline, well inside the 50 s participant lease.
const DEADLINE: Duration = Duration::from_secs(5);
const POLL: Duration = Duration::from_millis(20);
const MARKER: &str = "rt/__moq_ros_bridge_origin";
type Snapshot = moq_json::snapshot::Producer<Value>;
type Reader = rustdds::no_key::DataReader<Vec<u8>, RawCdrAdapter>;

async fn observe<T>(mut read: impl FnMut() -> Option<T>) -> T {
    timeout(DEADLINE, async {
        let mut tick = tokio::time::interval(POLL);
        loop {
            tick.tick().await;
            if let Some(value) = read() {
                return value;
            }
        }
    })
    .await
    .expect("DDS or process state did not change")
}

struct Join(Child);

impl Join {
    async fn exit(&mut self) -> ExitStatus {
        observe(|| self.0.try_wait().unwrap()).await
    }

    async fn terminate(&mut self) {
        assert!(
            Command::new("kill")
                .arg("-TERM")
                .arg(self.0.id().to_string())
                .status()
                .unwrap()
                .success()
        );
        let exit = self.exit().await;
        assert!(exit.success(), "{exit}");
    }
}

impl Drop for Join {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

fn track_info() -> moq_net::track::Info {
    moq_net::track::Info::default().with_timescale(moq_net::Timescale::MICRO)
}

fn snapshot(route: &moq_net::origin::Route, name: &str) -> Snapshot {
    let track = route
        .broadcast()
        .create_track(name, track_info().with_max_age(None))
        .unwrap();
    Snapshot::new(
        track,
        moq_json::snapshot::Config::default().with_deltas(false),
    )
}

fn lease(identity: &str, generation: u64) -> Value {
    json!({
        "broadcast_identity":identity, "lease_epoch":generation, "owner":0,
        "rank":0, "estop":false, "estop_rank":0, "changed_at":0, "ttl_ms":0
    })
}

struct Robot {
    route: moq_net::origin::Route,
    lease: Snapshot,
    catalog: Snapshot,
    track: moq_net::track::Producer,
    _schemas: Vec<moq_net::track::Finished>,
}

impl Robot {
    fn start(&mut self, generation: u64) {
        self.announce(self.route.identity().as_str(), generation);
    }

    fn announce(&mut self, identity: &str, generation: u64) {
        self.lease
            .update(
                &lease(identity, generation),
                moq_net::Timestamp::from_micros(1).unwrap(),
            )
            .unwrap();
        self.route.announce().unwrap();
    }
}

struct Rig {
    prefix: String,
    observer: rustdds::DomainParticipant,
    server: moq_tokio::Listener,
    origin: moq_net::origin::Producer,
    schemas: tempfile::TempDir,
    catalog: Value,
    type_docs: Vec<(String, Vec<u8>)>,
    domain: dds::ClaimedDomain,
}

impl Rig {
    async fn new() -> Self {
        Self::listen(moq_tokio::listen::Config::default()).await
    }

    async fn listen(mut listen: moq_tokio::listen::Config) -> Self {
        let domain = dds::claim_dds_domain();
        listen.tcp.bind = Some("127.0.0.1:0".parse().unwrap());
        let server = listen
            .init(Default::default())
            .unwrap()
            .listen()
            .await
            .unwrap();
        let observer = open_rtps_participant(&domain.dds_config()).unwrap();
        let schemas = tempfile::tempdir().unwrap();
        let package = schemas.path().join("share/std_msgs/msg");
        std::fs::create_dir_all(&package).unwrap();
        std::fs::write(
            package.join("String.msg"),
            include_str!(
                "../../../tests/fixtures/ros_schema/jazzy/official/std_msgs/msg/String.msg"
            ),
        )
        .unwrap();
        let hash = moq_ros_dds::SchemaCatalog::from_prefixes([schemas.path()])
            .unwrap()
            .get("std_msgs/msg/String")
            .unwrap()
            .type_hash
            .clone();
        let mut catalog: Value = serde_json::from_str(include_str!(
            "../../../tests/fixtures/ros_catalog/valid.json"
        ))
        .unwrap();
        // Give /move a concrete result with a valid RIHS01 hash so the action
        // proxy can verify and compile its codec via `schema/<RIHS01>`.
        let result = catalog["actions"][0]["result_type"]
            .as_str()
            .unwrap()
            .to_owned();
        let result_hash =
            moq_ros_dds::ros_schema::hash_msg_with_references_text(&result, "string data\n", "");
        let mut type_doc: Value =
            serde_json::from_str(include_str!("../../../tests/fixtures/ros_type/valid.json"))
                .unwrap();
        let string_doc_bytes = serde_json::to_vec(&type_doc).unwrap();
        type_doc["type_name"] = json!(result);
        type_doc["type_hash"] = json!(result_hash);
        type_doc["definition"]["type_description"]["type_name"] = json!(result);
        let result_doc_bytes = serde_json::to_vec(&type_doc).unwrap();
        let type_docs = vec![
            (format!("schema/{hash}"), string_doc_bytes),
            (format!("schema/{result_hash}"), result_doc_bytes),
        ];
        catalog["actions"][0]["result_hash"] = json!(result_hash);
        catalog["cameras"] = json!([]);
        catalog["audio"] = json!([]);
        let qos = "best_effort|volatile|64";
        catalog["qos_profiles"] = json!([qos]);
        catalog["topics"] = json!([{"name":"/cloud", "type_name":"std_msgs/msg/String", "type_hash":hash, "qos_profile":qos}]);
        Self {
            prefix: format!("/test_{}_{}", std::process::id(), domain.id()),
            observer,
            server,
            origin: moq_tokio::origin::spawn(),
            schemas,
            catalog,
            type_docs,
            domain,
        }
    }

    fn spawn(&self) -> Join {
        let url = format!("tcp://{}", self.server.tcp_local_addr().unwrap());
        self.join_at(&url)
    }

    fn join_at(&self, url: &str) -> Join {
        Join(self.command(url).spawn().unwrap())
    }

    fn command(&self, url: &str) -> Command {
        let mut command = Command::new(env!("CARGO_BIN_EXE_moq-ros"));
        command
            .args([
                "join",
                url,
                "--rmw",
                "dds",
                "--prefix",
                &self.prefix,
                "--msg-path",
            ])
            .arg(self.schemas.path())
            .env("ROS_DOMAIN_ID", self.domain.id().to_string())
            .env("ROS_LOCALHOST_ONLY", "1");
        command
    }

    async fn join(&mut self) -> (Join, moq_net::Session) {
        let child = self.spawn();
        (child, self.accept().await)
    }

    async fn accept(&mut self) -> moq_net::Session {
        timeout(DEADLINE, async {
            self.server
                .accept()
                .await
                .unwrap()
                .with_publisher(&self.origin)
                .with_subscriber(self.origin.clone())
                .ok()
                .await
                .unwrap()
        })
        .await
        .unwrap()
    }

    fn robot(&self) -> Robot {
        let route = self
            .origin
            .route(
                moq_ros_dds::ros_bridge::broadcast_path(b""),
                moq_net::origin::RouteOptions::hidden(),
            )
            .unwrap();
        let mut _schemas = Vec::new();
        for (index, (name, bytes)) in self.type_docs.iter().enumerate() {
            let schema = route
                .broadcast()
                .create_track(name.as_str(), track_info().with_max_age(None))
                .unwrap();
            let ts = moq_net::Timestamp::from_micros(index as u64 + 1).unwrap();
            let group = schema
                .append_group(moq_net::frame::Frame::new(ts, bytes.clone()))
                .unwrap();
            group.finish_at(ts.value()).unwrap();
            _schemas.push(schema.finish().unwrap());
        }
        let lease = snapshot(&route, "lease");
        let mut catalog = snapshot(&route, "catalog");
        catalog
            .update(&self.catalog, moq_net::Timestamp::from_micros(1).unwrap())
            .unwrap();
        let track = route
            .broadcast()
            .create_track("t/%2Fcloud", track_info().with_max_age(None))
            .unwrap();
        Robot {
            route,
            lease,
            catalog,
            track,
            _schemas,
        }
    }

    fn recorded_topic(&mut self) -> Robot {
        // The writer can match before the reader discovers it. Only reliable
        // DDS can recover the first sample in that order. Keep both samples.
        let profile = "reliable|volatile|2";
        self.catalog["qos_profiles"] = json!([profile]);
        self.catalog["topics"][0]["qos_profile"] = json!(profile);
        let mut robot = self.robot();
        robot.announce("recorded", 1);
        robot.track.write_frame(sample(1000, b'a')).unwrap();
        robot.track.write_frame(sample(1200, b'b')).unwrap();
        robot
    }

    async fn check_fence(&self, robot: &Robot, generation: u64) {
        use futures_util::StreamExt;
        use rustdds::dds::statusevents::{DataWriterStatus, StatusEvented};

        let id = robot.route.identity();
        let snapshot = serde_json::from_value(lease(id.as_str(), generation)).unwrap();
        let (sent, mut received) = tokio::sync::mpsc::channel(1);
        let mut server = rpc::RpcServer::new(
            self.origin.clone(),
            self.origin.consume(),
            rpc::FenceGate::new(snapshot),
            std::sync::Arc::new(move |request, reply, _| {
                let sent = sent.clone();
                Box::pin(async move {
                    sent.try_send(request.frame.fence.clone())
                        .map_err(|_| rpc::RpcError::Busy)?;
                    reply
                        .try_send(rpc::RpcFrame {
                            kind: rpc::RpcKind::ServiceResponse,
                            payload: vec![0, 1, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0],
                            ..request.frame
                        })
                        .map_err(|_| rpc::RpcError::Closed)
                })
            }),
        )
        .unwrap();
        server
            .update([rpc::service_track_path("", "/set").unwrap()].into())
            .unwrap();
        let qos = rustdds::QosPolicyBuilder::new()
            .reliable(DEADLINE.into())
            .build();
        let topic = self
            .observer
            .create_topic(
                format!("rq{}/setRequest", self.prefix),
                "std_srvs::srv::dds_::SetBool_Request_".to_owned(),
                &qos,
                rustdds::TopicKind::NoKey,
            )
            .unwrap();
        let writer = self
            .observer
            .create_publisher(&qos)
            .unwrap()
            .create_datawriter_no_key::<Vec<u8>, moq_ros_dds::rpc::RpcCdr>(&topic, Some(qos))
            .unwrap();
        timeout(DEADLINE, async {
            let mut status = writer.as_async_status_stream();
            while let Some(event) = status.next().await {
                if let DataWriterStatus::PublicationMatched { current, .. } = event
                    && current.count() > 0
                {
                    break;
                }
            }
            writer.write(vec![0, 1, 0, 0, 1], None).unwrap();
            let fence = received.recv().await.unwrap();
            assert_eq!(
                fence,
                rpc::CausalFence::new(id.as_str(), generation).unwrap()
            );
        })
        .await
        .expect("service request did not pass the robot's fence");
    }

    fn serve(
        &self,
        remote: moq_net::origin::Consumer,
        gate: rpc::FenceGate,
    ) -> (
        rpc::RpcServer,
        tokio::sync::mpsc::Receiver<rpc::CausalFence>,
    ) {
        let (sent, received) = tokio::sync::mpsc::channel(1);
        let mut server = rpc::RpcServer::new(
            self.origin.clone(),
            remote,
            gate,
            std::sync::Arc::new(move |request, reply, _| {
                let sent = sent.clone();
                Box::pin(async move {
                    sent.try_send(request.frame.fence.clone())
                        .map_err(|_| rpc::RpcError::Busy)?;
                    reply
                        .try_send(rpc::RpcFrame {
                            kind: rpc::RpcKind::ServiceResponse,
                            payload: vec![0, 1, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0],
                            ..request.frame
                        })
                        .map_err(|_| rpc::RpcError::Closed)
                })
            }),
        )
        .unwrap();
        server
            .update([rpc::service_track_path("", "/set").unwrap()].into())
            .unwrap();
        (server, received)
    }

    async fn check_remote_fence(
        &self,
        gate: &rpc::FenceGate,
        received: &mut tokio::sync::mpsc::Receiver<rpc::CausalFence>,
    ) {
        use futures_util::StreamExt;
        use rustdds::dds::statusevents::{DataWriterStatus, StatusEvented};

        let snapshot = gate.snapshot();
        let expected =
            rpc::CausalFence::new(&snapshot.broadcast_identity, snapshot.lease_epoch).unwrap();
        let qos = rustdds::QosPolicyBuilder::new()
            .reliable(DEADLINE.into())
            .build();
        let topic = self
            .observer
            .create_topic(
                format!("rq{}/setRequest", self.prefix),
                "std_srvs::srv::dds_::SetBool_Request_".to_owned(),
                &qos,
                rustdds::TopicKind::NoKey,
            )
            .unwrap();
        let writer = self
            .observer
            .create_publisher(&qos)
            .unwrap()
            .create_datawriter_no_key::<Vec<u8>, moq_ros_dds::rpc::RpcCdr>(&topic, Some(qos))
            .unwrap();
        timeout(DEADLINE, async {
            let mut status = writer.as_async_status_stream();
            while let Some(event) = status.next().await {
                if let DataWriterStatus::PublicationMatched { current, .. } = event
                    && current.count() > 0
                {
                    break;
                }
            }
            writer.write(vec![0, 1, 0, 0, 1], None).unwrap();
            assert_eq!(received.recv().await.unwrap(), expected);
        })
        .await
        .expect("service request did not pass the robot's fence");
    }

    fn reader(&self) -> Reader {
        self.subscribe("/cloud", "std_msgs::msg::dds_::String_")
    }

    fn subscribe(&self, name: &str, ty: &str) -> Reader {
        let qos = rustdds::QosPolicyBuilder::new().best_effort().build();
        self.reader_for(name, ty, qos)
    }

    fn reader_for(&self, name: &str, ty: &str, qos: rustdds::QosPolicies) -> Reader {
        let topic = self
            .observer
            .create_topic(
                format!("rt{}{name}", self.prefix),
                ty.to_owned(),
                &qos,
                rustdds::TopicKind::NoKey,
            )
            .unwrap();
        self.observer
            .create_subscriber(&qos)
            .unwrap()
            .create_datareader_no_key::<Vec<u8>, RawCdrAdapter>(&topic, Some(qos))
            .unwrap()
    }

    fn writers(&self, name: &str) -> Vec<rustdds::GUID> {
        self.observer
            .discovered_writers()
            .into_iter()
            .map(|w| w.publication_topic_data)
            .filter(|t| t.topic_name == name)
            .map(|t| t.key)
            .collect()
    }

    fn replies(&self) -> [Vec<rustdds::GUID>; 2] {
        ["/setReply", "/move/_action/send_goalReply"]
            .map(|suffix| self.writers(&format!("rr{}{suffix}", self.prefix)))
    }

    async fn elected(&self) -> [rustdds::GUID; 2] {
        observe(|| {
            let [service, action] = self.replies();
            match (&service[..], &action[..]) {
                ([s], [a]) => Some([*s, *a]),
                _ => None,
            }
        })
        .await
    }

    async fn withdrawn(&self) {
        observe(|| {
            (self.replies().iter().all(Vec::is_empty)
                && self.writers(&format!("rt{}/cloud", self.prefix)).is_empty())
            .then_some(())
        })
        .await;
    }
}

fn sample(ms: u64, phase: u8) -> moq_net::frame::Frame {
    moq_net::frame::Frame::new(
        moq_net::Timestamp::from_millis(ms).unwrap(),
        bytes::Bytes::from(vec![0, 1, 0, 0, 2, 0, 0, 0, phase, 0, 0, 0]),
    )
}

// A best-effort writer drops whatever it sends before it matches the reader.
async fn deliver(
    reader: &mut Reader,
    track: &mut moq_net::track::Producer,
    mut ms: u64,
    phase: u8,
) -> u64 {
    observe(|| {
        track.write_frame(sample(ms, phase)).unwrap();
        ms += 20;
        while let Some(received) = reader.take_next_sample().unwrap() {
            let value = received.into_value()[8];
            assert_ne!(value, b'!', "sample from a withdrawn publisher");
            if value == phase {
                return Some(ms);
            }
        }
        None
    })
    .await
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn sigterm_disposes_reply_writer_and_standby_promotes() {
    let mut rig = Rig::new().await;
    let mut robot = rig.robot();
    robot.start(1);
    let (mut owner, _first) = rig.join().await;
    let original = rig.elected().await;
    let (_standby, _second) = rig.join().await;
    observe(|| {
        rig.writers(MARKER)
            .iter()
            .any(|w| w.prefix != original[0].prefix)
            .then_some(())
    })
    .await;
    // Observe for two marker confirmation windows.
    let end = tokio::time::Instant::now() + Duration::from_millis(400);
    let mut tick = tokio::time::interval(POLL);
    while tokio::time::Instant::now() < end {
        tick.tick().await;
        assert_eq!(rig.replies(), original.map(|id| vec![id]));
    }
    owner.terminate().await;
    observe(|| {
        rig.replies()
            .iter()
            .all(|writers| matches!(&writers[..],[w] if w.prefix != original[0].prefix))
            .then_some(())
    })
    .await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_joined_topic_survives_an_expired_group_and_a_recreated_track() {
    let mut rig = Rig::new().await;
    let mut reader = rig.reader();
    let mut robot = rig.robot();
    robot.start(1);
    drop(robot.track);
    let publish = || {
        let info = track_info().with_max_age(Duration::from_secs(1));
        robot
            .route
            .broadcast()
            .create_track("t/%2Fcloud", info)
            .unwrap()
    };
    let mut track = publish();
    let (_join, _session) = rig.join().await;
    let ms = deliver(&mut reader, &mut track, 60_000, b'a').await;
    let _stalled = track.append_group(sample(ms, b's')).unwrap();
    // Long enough for join to be reading the stalled group when newer ones expire it.
    tokio::time::sleep(Duration::from_millis(200)).await;
    let ms = deliver(&mut reader, &mut track, ms + 2_000, b'b').await;

    // One broadcast identity names one key space, so its keys keep moving forward.
    drop(track);
    deliver(&mut reader, &mut publish(), ms, b'c').await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn startup_and_restarts_gate_topics_and_proxies_on_each_new_lease() {
    let mut rig = Rig::new().await;
    let mut reader = rig.reader();
    let (_join, _session) = rig.join().await;
    let marker = observe(|| rig.writers(MARKER).first().copied()).await;
    let mut old = rig.robot();
    old.start(9);
    let original = rig.elected().await;
    let ms = deliver(&mut reader, &mut old.track, 60_000, b'a').await;

    rig.check_fence(&old, 9).await;
    old.route.withdraw();
    rig.withdrawn().await;
    let incomplete = rig.robot();
    incomplete.route.set_cost(1_u64).unwrap();
    incomplete.route.announce().unwrap();
    observe(|| incomplete.lease.demand().wanted().then_some(())).await;
    assert!(!incomplete.catalog.demand().wanted());
    assert!(rig.replies().iter().all(Vec::is_empty));
    // A lower-cost announcement takes over without an intervening withdrawal.
    let mut next = rig.robot();
    next.start(1);
    let replacement = rig.elected().await;
    assert!(!incomplete.lease.demand().wanted());
    for (before, after) in original.into_iter().zip(replacement) {
        assert_ne!(before, after);
        assert_eq!(after.prefix, marker.prefix);
    }
    assert!(!old.track.demand().wanted());
    old.track.write_frame(sample(ms, b'!')).unwrap();
    deliver(&mut reader, &mut next.track, 1, b'b').await;
    rig.check_fence(&next, 1).await;
    assert_eq!(rig.writers(MARKER), [marker]);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn repeated_restarts_elect_one_service_and_action_writer() {
    let mut rig = Rig::new().await;
    let (_first, _a) = rig.join().await;
    let (_second, _b) = rig.join().await;
    for generation in 1..=3 {
        let mut robot = rig.robot();
        robot.start(generation);
        // Concurrent candidates discover each other through SEDP. Require a
        // stable election over two marker confirmation windows.
        let mut stable = None;
        observe(|| {
            let replies = rig.replies();
            if replies.iter().any(|writers| writers.len() != 1) {
                stable = None;
                return None;
            }
            let (writers, since) =
                stable.get_or_insert_with(|| (replies.clone(), tokio::time::Instant::now()));
            if *writers != replies {
                stable = None;
                return None;
            }
            (since.elapsed() >= Duration::from_millis(400)).then_some(())
        })
        .await;
        robot.route.withdraw();
        rig.withdrawn().await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn sigterm_while_waiting_for_robot() {
    let mut rig = Rig::new().await;
    let (mut join, _session) = rig.join().await;
    observe(|| rig.writers(MARKER).first().copied()).await;
    join.terminate().await;

    // The marker can also be visible before the relay finishes the handshake.
    // Hold the next connection at that boundary until the child exits.
    let mut connecting = rig.spawn();
    let _pending = timeout(DEADLINE, rig.server.accept())
        .await
        .unwrap()
        .unwrap();
    connecting.terminate().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn finite_recording_replays_from_start_then_yields_to_live_robot() {
    let mut rig = Rig::new().await;
    let robot = rig.recorded_topic();
    let _track = robot.track.finish().unwrap();
    let _lease = robot.lease.finish().unwrap();
    let _catalog = robot.catalog.finish().unwrap();
    let (_join, _session) = rig.join().await;
    rig.elected().await;
    let mut reader = rig.reader_for("/cloud", "std_msgs::msg::dds_::String_", reliable_pair());
    // The first group predates the live edge and is only sent on replay.
    for expected in b"ab" {
        let received = observe(|| reader.take_next_sample().unwrap()).await;
        assert_eq!(received.into_value()[8], *expected);
    }
    robot.route.withdraw();
    rig.withdrawn().await;
    let mut live = rig.robot();
    live.start(2);
    deliver(&mut reader, &mut live.track, 1, b'c').await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn relay_disconnect_interrupts_initial_lease() {
    let mut rig = Rig::new().await;
    let mut robot = rig.robot();
    robot.route.announce().unwrap();
    let (mut join, session) = rig.join().await;
    observe(|| robot.lease.demand().wanted().then_some(())).await;
    drop(session);
    let _next = rig.accept().await;
    robot.start(1);
    rig.elected().await;
    join.terminate().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn terminal_relay_error_fails_join() {
    let mut rig = Rig::new().await;
    let url = format!("tcp://{}", rig.server.tcp_local_addr().unwrap());
    let mut join = Join(
        rig.command(&url)
            .stderr(std::process::Stdio::piped())
            .spawn()
            .unwrap(),
    );
    let session = rig.accept().await;
    let mut robot = rig.robot();
    robot.start(1);
    rig.elected().await;
    session
        .goaway(moq_net::goaway::Goaway::redirect(
            "tcp://relay.invalid:4443",
        ))
        .unwrap();
    let status = join.exit().await;
    let log = std::io::read_to_string(join.0.stderr.take().unwrap()).unwrap();
    assert_eq!(status.code(), Some(2), "{log}");
    assert!(
        log.lines().any(|line| line
            == "moq-ros: GOAWAY redirect refused: the GOAWAY redirect leaves the current host"),
        "{log}"
    );
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn relay_restart_replaces_topic_and_rpc_writers() {
    let rig = Rig::new().await;
    let (relay, addr) = process::relay().await;
    let url = format!("tcp://{addr}");
    let inbound = moq_tokio::origin::spawn();
    let _connection = moq_tokio::connect::Config::default()
        .init(Default::default())
        .unwrap()
        .with_publisher(rig.origin.consume().with_hidden(true))
        .with_subscriber(inbound.clone())
        .connect(url.parse::<url::Url>().unwrap())
        .await
        .unwrap();
    let mut robot = rig.robot();
    robot.start(1);
    let gate = rpc::FenceGate::new(
        serde_json::from_value(lease(robot.route.identity().as_str(), 1)).unwrap(),
    );
    let (_server, mut received) = rig.serve(inbound.consume(), gate.clone());
    let mut reader = rig.reader();
    let mut join = rig.join_at(&url);
    let before = rig.elected().await;
    let ms = deliver(&mut reader, &mut robot.track, 1, b'a').await;
    rig.check_remote_fence(&gate, &mut received).await;

    drop(relay);
    rig.withdrawn().await;
    let updated = lease(robot.route.identity().as_str(), 2);
    gate.update(serde_json::from_value(updated.clone()).unwrap());
    robot
        .lease
        .update(&updated, moq_net::Timestamp::from_micros(2).unwrap())
        .unwrap();
    let (_relay, _) = process::relay_at(&addr).await;
    let after = rig.elected().await;
    for (old, new) in before.into_iter().zip(after) {
        assert_ne!(old, new);
        assert_eq!(old.prefix, new.prefix);
    }
    deliver(&mut reader, &mut robot.track, ms, b'b').await;
    rig.check_remote_fence(&gate, &mut received).await;
    join.terminate().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn malformed_control_frames_fail_closed() {
    let mut rig = Rig::new().await;
    for bad in ["lease", "catalog"] {
        let route = rig
            .origin
            .route(
                moq_ros_dds::ros_bridge::broadcast_path(b""),
                moq_net::origin::RouteOptions::hidden(),
            )
            .unwrap();
        let mut lease_track = (bad != "lease").then(|| snapshot(&route, "lease"));
        if let Some(track) = &mut lease_track {
            track
                .update(
                    &lease(route.identity().as_str(), 1),
                    moq_net::Timestamp::from_micros(1).unwrap(),
                )
                .unwrap();
        }
        let mut broken = route.broadcast().create_track(bad, track_info()).unwrap();
        broken
            .write_frame(moq_net::frame::Frame::new(
                moq_net::Timestamp::from_micros(1).unwrap(),
                bytes::Bytes::from_static(b"{"),
            ))
            .unwrap();
        route.announce().unwrap();
        let (mut join, _session) = rig.join().await;
        assert_eq!(join.exit().await.code(), Some(2), "{bad}");
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn lost_lease_track_retires_proxies_before_the_route_changes() {
    let mut rig = Rig::new().await;
    let mut robot = rig.robot();
    robot.start(1);
    let (_join, _session) = rig.join().await;
    rig.elected().await;
    drop(robot.lease);
    rig.withdrawn().await;
    robot.route.withdraw();
    let mut replacement = rig.robot();
    replacement.start(2);
    rig.elected().await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn relay_handover_keeps_join_online() {
    let mut rig = Rig::new().await;
    let mut robot = rig.robot();
    robot.start(1);
    let mut reader = rig.reader();
    let (_join, first) = rig.join().await;
    let ms = deliver(&mut reader, &mut robot.track, 1, b'a').await;
    first.goaway(moq_net::goaway::Goaway::new()).unwrap();
    let _next = rig.accept().await;
    timeout(DEADLINE, first.closed()).await.unwrap();
    deliver(&mut reader, &mut robot.track, ms, b'b').await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn old_camera_cannot_supply_a_new_robot() {
    let mut rig = Rig::new().await;
    let path = "cam/front.hang";
    rig.catalog["cameras"] =
        json!([{"name":"front","track":path,"source_kind":"device","source":"/dev/video0"}]);
    let _reader = rig.subscribe("/cam/front", "foxglove_msgs::msg::dds_::CompressedVideo_");
    let camera = |robot: &Robot| {
        let route = rig
            .origin
            .route(
                path,
                moq_net::origin::RouteOptions::default().with_identity(robot.route.identity(), 0),
            )
            .unwrap();
        let catalog = route
            .broadcast()
            .create_track(moq_mux::catalog::hang::Catalog::DEFAULT_NAME, track_info())
            .unwrap();
        (route, catalog)
    };
    let mut old = rig.robot();
    let (old_route, old_catalog) = camera(&old);
    old.start(1);
    let mut next = rig.robot();
    let (new_route, new_catalog) = camera(&next);
    new_route.set_cost(1_u64).unwrap();
    let (_join, _session) = rig.join().await;
    observe(|| old_catalog.demand().wanted().then_some(())).await;
    old.route.withdraw();
    next.start(2);
    // Only the cheaper camera is announced to the client. The replacement
    // robot can serve calls, but must not pull that old camera.
    observe(|| next.catalog.demand().wanted().then_some(())).await;
    rig.check_fence(&next, 2).await;
    assert!(!old_catalog.demand().wanted());
    old_route.withdraw();
    observe(|| new_catalog.demand().wanted().then_some(())).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn live_media_on_lite06_has_independent_route_identities() {
    let mut listen = moq_tokio::listen::Config::default();
    listen.version = vec!["moq-lite-06".parse().unwrap()];
    let mut rig = Rig::listen(listen).await;
    let path = "cam/mic.hang";
    rig.catalog["audio"] =
        json!([{"name":"mic","track":path,"source_kind":"device","source":"mic"}]);
    let mut reader = rig.reader_for(
        "/audio/mic",
        "foxglove_msgs::msg::dds_::CompressedAudio_",
        reliable_pair(),
    );
    let mut robot = rig.robot();
    let audio = rig
        .origin
        .route(
            path,
            moq_net::origin::RouteOptions::default().with_identity(robot.route.identity(), 0),
        )
        .unwrap();
    let mut media = audio.broadcast().clone();
    let catalog = moq_mux::catalog::Producer::<()>::new(&mut media, Default::default()).unwrap();
    // Legacy frames carry their own time even when the transport cannot.
    let mut config = hang::catalog::AudioConfig::new(hang::catalog::AudioCodec::Opus, 48_000, 1);
    config.container = hang::catalog::Container::Legacy;
    let wire = moq_mux::catalog::hang::Wire::try_from(&config).unwrap();
    let track = media
        .create_track("audio", catalog.track_info(100))
        .unwrap();
    let mut track = catalog.audio(track, wire, config).unwrap();
    robot.start(1);
    let (_join, _session) = rig.join().await;
    observe(|| track.demand().wanted().then_some(())).await;
    matched(&reader).await;
    let opus = [0xf8, 0xff, 0xfe];
    track
        .write(
            moq_mux::container::Frame::new(
                moq_net::Timestamp::from_millis(1000).unwrap(),
                opus.to_vec(),
            )
            .with_keyframe(true),
        )
        .unwrap();
    let received = observe(|| reader.take_next_sample().unwrap()).await;
    let schema = moq_ros_rattle::CompiledSchema::new(
        "foxglove_msgs/msg/CompressedAudio",
        "builtin_interfaces/Time timestamp\nuint8[] data\nstring format",
        "builtin_interfaces/msg/Time\nint32 sec\nuint32 nanosec",
    )
    .unwrap();
    let decoded: Value = serde_json::from_str(&schema.decode(received.value()).unwrap()).unwrap();
    assert_eq!(decoded["format"], "opus");
    assert_eq!(decoded["data"], json!(opus));
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn untimed_replay_on_lite06_explains_how_to_get_timestamps() {
    use std::io::{BufRead, BufReader};
    let mut listen = moq_tokio::listen::Config::default();
    listen.version = vec!["moq-lite-06".parse().unwrap()];
    let mut rig = Rig::listen(listen).await;
    let robot = rig.recorded_topic();
    let _track = robot.track.finish().unwrap();
    let _catalog = robot.catalog.finish().unwrap();
    let _lease = robot.lease.finish().unwrap();
    let url = format!("tcp://{}", rig.server.tcp_local_addr().unwrap());
    let mut join = Join(
        rig.command(&url)
            .stderr(std::process::Stdio::piped())
            .spawn()
            .unwrap(),
    );
    let _session = rig.accept().await;
    // Attach after EOF so legacy live forwarding never gets a head start.
    rig.elected().await;
    let mut reader = rig.reader();
    let stderr = join.0.stderr.take().unwrap();
    let message = tokio::task::spawn_blocking(move || {
        BufReader::new(stderr)
            .lines()
            .map(Result::unwrap)
            .find(|line| line.contains("joined topic /cloud stopped"))
    });
    let message = timeout(DEADLINE, message).await.unwrap().unwrap().unwrap();
    assert!(
        message.contains("Timed replay requires a relay supporting moq-lite-07"),
        "{message}"
    );
    assert!(reader.take_next_sample().unwrap().is_none());
}

fn reliable_pair() -> rustdds::QosPolicies {
    rustdds::QosPolicyBuilder::new()
        .reliable(DEADLINE.into())
        .history(rustdds::dds::qos::policy::History::KeepLast { depth: 2 })
        .build()
}

async fn matched(reader: &Reader) -> rustdds::GUID {
    use rustdds::dds::statusevents::{DataReaderStatus, StatusEvented};
    observe(|| match reader.try_recv_status()? {
        DataReaderStatus::SubscriptionMatched {
            current, writer, ..
        } if current.count() > 0 => Some(writer),
        _ => None,
    })
    .await
}

// Keep the lease open until the reader has matched the writer and the
// independent RPC proxies have come online. A live subscription would
// already deliver b, then a second writer would replay a and b after EOF.
async fn recorded_pair(
    rig: &Rig,
    mut reader: Reader,
    lease: Snapshot,
    payload: impl Fn(&[u8]) -> u8,
) {
    let writer = matched(&reader).await;
    rig.elected().await;
    assert!(
        reader.take_next_sample().unwrap().is_none(),
        "forwarded before lease EOF"
    );
    let _lease = lease.finish().unwrap();
    for (index, expected) in b"ab".iter().enumerate() {
        let received = observe(|| reader.take_next_sample().unwrap()).await;
        let id = received.sample_info().sample_identity();
        assert_eq!(payload(&received.into_value()), *expected, "{id:?}");
        assert_eq!(id.writer_guid, writer);
        assert_eq!(id.sequence_number, (index + 1).into());
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn recorded_topic_waits_for_lease_eof() {
    let mut rig = Rig::new().await;
    let reader = rig.reader_for("/cloud", "std_msgs::msg::dds_::String_", reliable_pair());
    // A recorded catalog can name a mic whose path now belongs to a live robot.
    let path = "cam/mic.hang";
    rig.catalog["audio"] =
        json!([{"name":"mic","track":path,"source_kind":"device","source":"mic"}]);
    let _audio = rig.subscribe("/audio/mic", "foxglove_msgs::msg::dds_::CompressedAudio_");
    let mic = rig.origin.route(path, Default::default()).unwrap();
    let mic_catalog = mic
        .broadcast()
        .create_track(moq_mux::catalog::hang::Catalog::DEFAULT_NAME, track_info())
        .unwrap();
    let robot = rig.recorded_topic();
    let _track = robot.track.finish().unwrap();
    let _catalog = robot.catalog.finish().unwrap();
    let (_join, _session) = rig.join().await;
    recorded_pair(&rig, reader, robot.lease, |cdr| cdr[8]).await;
    assert!(!mic_catalog.demand().wanted());
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn recorded_camera_waits_for_lease_eof() {
    use hang::catalog::{Container, VideoCodec, VideoConfig};
    let mut rig = Rig::new().await;
    let path = "cam/front.hang";
    rig.catalog["topics"] = json!([]);
    rig.catalog["cameras"] =
        json!([{"name":"front","track":path,"source_kind":"device","source":"/dev/video0"}]);
    let reader = rig.reader_for(
        "/cam/front",
        "foxglove_msgs::msg::dds_::CompressedVideo_",
        reliable_pair(),
    );
    let mut robot = rig.robot();
    // Make the live route lookup succeed too, so pinning cannot hide an early read.
    let route = rig
        .origin
        .route(
            path,
            moq_net::origin::RouteOptions::default().with_identity(robot.route.identity(), 0),
        )
        .unwrap();
    let mut media = route.broadcast().clone();
    let mut catalog =
        moq_mux::catalog::Producer::<()>::new(&mut media, Default::default()).unwrap();
    let mut config = VideoConfig::new(VideoCodec::VP8);
    config.container = Container::Raw;
    for name in ["video", "replacement"] {
        let mut list = catalog.modify(None).unwrap();
        list.video.renditions.clear();
        list.video.renditions.insert(name.into(), config.clone());
        list.commit().unwrap();
    }
    catalog.finish().unwrap();
    let mut video = media
        .create_track("video", track_info().with_max_age(None))
        .unwrap();
    // At the capture restart the replacement supersedes the old track.
    for (ms, byte) in [(1000, b'a'), (1200, b'!')] {
        video
            .write_frame(moq_net::frame::Frame::new(
                moq_net::Timestamp::from_millis(ms).unwrap(),
                vec![byte],
            ))
            .unwrap();
    }
    let _video = video.finish().unwrap();
    let mut replacement = media
        .create_track("replacement", track_info().with_max_age(None))
        .unwrap();
    replacement
        .write_frame(moq_net::frame::Frame::new(
            moq_net::Timestamp::from_millis(1200).unwrap(),
            vec![b'b'],
        ))
        .unwrap();
    let _replacement = replacement.finish().unwrap();
    robot.announce("recorded", 1);
    let _catalog = robot.catalog.finish().unwrap();
    let (_join, _session) = rig.join().await;
    let schema = moq_ros_rattle::CompiledSchema::new(
        "foxglove_msgs/msg/CompressedVideo",
        "builtin_interfaces/Time timestamp\nstring frame_id\nuint8[] data\nstring format",
        "builtin_interfaces/msg/Time\nint32 sec\nuint32 nanosec",
    )
    .unwrap();
    recorded_pair(&rig, reader, robot.lease, |cdr| {
        let decoded: Value = serde_json::from_str(&schema.decode(cdr).unwrap()).unwrap();
        serde_json::from_value(decoded["data"][0].clone()).unwrap()
    })
    .await;
}
