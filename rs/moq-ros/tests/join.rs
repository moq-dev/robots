//! Exercise process shutdown against real DDS discovery and a TCP MoQ origin.
//! tests/ros_rpc_interop.sh also drives calls through the promoted process.
#![cfg(unix)]

use moq_ros_dds::{DdsConfig, open_rtps_participant};
use std::process::{Child, Command};
use std::time::Duration;
use tokio::time::timeout;

struct Join(Child);

impl Drop for Join {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

/// Publish one JSON snapshot track.
fn snapshot(
    route: &moq_net::origin::Route,
    name: &str,
    value: serde_json::Value,
) -> moq_json::snapshot::Producer<serde_json::Value> {
    let track = route
        .broadcast()
        .create_track(name, track_info().with_max_age(None))
        .unwrap();
    let mut producer = moq_json::snapshot::Producer::new(
        track,
        moq_json::snapshot::Config::default().with_deltas(false),
    );
    producer
        .update(&value, moq_net::Timestamp::from_micros(1).unwrap())
        .unwrap();
    producer
}

fn track_info() -> moq_net::track::Info {
    moq_net::track::Info::default().with_timescale(moq_net::Timescale::MICRO)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn sigterm_disposes_reply_writer_and_standby_promotes() {
    let mut listen = moq_tokio::listen::Config::default();
    listen.tcp.bind = Some("127.0.0.1:0".parse().unwrap());
    let mut server = listen
        .init(Default::default())
        .unwrap()
        .listen()
        .await
        .unwrap();
    let url = format!("tcp://{}", server.tcp_local_addr().unwrap());
    let origin = moq_tokio::origin::spawn();
    let route = origin
        .route(
            moq_ros_dds::ros_bridge::broadcast_path(b""),
            moq_net::origin::RouteOptions::hidden(),
        )
        .unwrap();
    let _lease = snapshot(
        &route,
        "lease",
        serde_json::json!({
            "broadcast_identity":"test", "lease_epoch":1, "owner":0, "rank":0, "estop":false,
            "estop_rank":0, "changed_at":0, "ttl_ms":0
        }),
    );
    let fixture: serde_json::Value = serde_json::from_str(include_str!(
        "../../../tests/fixtures/ros_catalog/valid.json"
    ))
    .unwrap();
    let _catalog = snapshot(
        &route,
        "catalog",
        serde_json::json!({
            "version":1, "types":[], "topics":[], "services":fixture["services"], "actions":[], "cameras":[], "qos_profiles":[]
        }),
    );
    route.announce().unwrap();
    let prefix = format!("/test_{}", std::process::id());
    let observer = open_rtps_participant(&DdsConfig {
        domain_id: 95,
        localhost_only: true,
        ..Default::default()
    })
    .unwrap();
    let writers = |name: &str| {
        observer
            .discovered_writers()
            .into_iter()
            .map(|w| w.publication_topic_data)
            .filter(|t| t.topic_name == name)
            .map(|t| t.key)
            .collect::<Vec<_>>()
    };
    let topic = format!("rr{prefix}/setReply");
    let spawn = || {
        Join(
            Command::new(env!("CARGO_BIN_EXE_moq-ros"))
                .args(["join", &url, "--prefix", &prefix])
                .env("ROS_DOMAIN_ID", "95")
                .env("ROS_LOCALHOST_ONLY", "1")
                .spawn()
                .unwrap(),
        )
    };

    // RustDDS advertises a 50 s participant lease. Require disposal and
    // promotion inside one ordinary 5 s ROS RPC deadline.
    let deadline = Duration::from_secs(5);
    let mut owner = spawn();
    let mut tick = tokio::time::interval(Duration::from_millis(20));
    let accept = |request: moq_tokio::server::Request| {
        request
            .with_publisher(&origin)
            .with_subscriber(origin.clone())
            .ok()
    };
    let _first = timeout(deadline, async {
        accept(server.accept().await.unwrap()).await.unwrap()
    })
    .await
    .unwrap();
    let original = timeout(deadline, async {
        loop {
            tick.tick().await;
            if let [writer] = writers(&topic).as_slice() {
                break *writer;
            }
        }
    })
    .await
    .unwrap();
    let _standby = spawn();
    let _second = timeout(deadline, async {
        accept(server.accept().await.unwrap()).await.unwrap()
    })
    .await
    .unwrap();
    timeout(deadline, async {
        while writers("rt/__moq_ros_bridge_origin")
            .iter()
            .all(|w| w.prefix == original.prefix)
        {
            tick.tick().await;
        }
        // Observe through the initial discovery interval, verifying that
        // starting the second process never replaces the original writer.
        let end = tokio::time::Instant::now() + Duration::from_millis(400);
        while tokio::time::Instant::now() < end {
            tick.tick().await;
            assert_eq!(writers(&topic), [original]);
        }
    })
    .await
    .unwrap();
    assert!(
        Command::new("kill")
            .arg("-TERM")
            .arg(owner.0.id().to_string())
            .status()
            .unwrap()
            .success()
    );
    timeout(deadline, async {
        loop {
            tick.tick().await;
            if let Some(exit) = owner.0.try_wait().unwrap() {
                assert!(exit.success(), "{exit}");
                if let [writer] = writers(&topic).as_slice()
                    && writer.prefix != original.prefix
                {
                    break;
                }
            }
        }
    })
    .await
    .unwrap();
}

/// A schema directory holding only `std_msgs/msg/String`, removed on drop.
struct Schemas(std::path::PathBuf);

impl Schemas {
    fn new() -> Self {
        let root = std::env::temp_dir().join(format!("moq-ros-join-{}", std::process::id()));
        let package = root.join("share/std_msgs/msg");
        std::fs::create_dir_all(&package).unwrap();
        let definition = include_str!(
            "../../../tests/fixtures/ros_schema/jazzy/official/std_msgs/msg/String.msg"
        );
        std::fs::write(package.join("String.msg"), definition).unwrap();
        Self(root)
    }
}

impl Drop for Schemas {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn a_joined_topic_survives_an_expired_group_and_a_recreated_track() {
    let mut listen = moq_tokio::listen::Config::default();
    listen.tcp.bind = Some("127.0.0.1:0".parse().unwrap());
    let mut server = listen
        .init(Default::default())
        .unwrap()
        .listen()
        .await
        .unwrap();
    let url = format!("tcp://{}", server.tcp_local_addr().unwrap());
    let origin = moq_tokio::origin::spawn();
    let route = origin
        .route(
            moq_ros_dds::ros_bridge::broadcast_path(b""),
            moq_net::origin::RouteOptions::hidden(),
        )
        .unwrap();
    let schemas = Schemas::new();
    let hash = moq_ros_dds::SchemaCatalog::from_prefixes([&schemas.0])
        .unwrap()
        .get("std_msgs/msg/String")
        .unwrap()
        .type_hash
        .clone();
    let _lease = snapshot(
        &route,
        "lease",
        serde_json::json!({
            "broadcast_identity":"test", "lease_epoch":1, "owner":0, "rank":0, "estop":false,
            "estop_rank":0, "changed_at":0, "ttl_ms":0
        }),
    );
    let qos = "best_effort|volatile|64";
    let _catalog = snapshot(
        &route,
        "catalog",
        serde_json::json!({
            "version":1, "types":[], "services":[], "actions":[], "cameras":[], "qos_profiles":[qos],
            "topics":[{"name":"/cloud", "type_name":"std_msgs/msg/String", "type_hash":hash, "qos_profile":qos}]
        }),
    );
    let publish = || {
        let info = track_info().with_max_age(Duration::from_secs(1));
        route.broadcast().create_track("t/%2Fcloud", info).unwrap()
    };
    let mut track = publish();
    route.announce().unwrap();

    let prefix = format!("/cloud_{}", std::process::id());
    let observer = open_rtps_participant(&DdsConfig {
        domain_id: 96,
        localhost_only: true,
        ..Default::default()
    })
    .unwrap();
    let dds_qos = rustdds::QosPolicyBuilder::new().best_effort().build();
    let topic = observer
        .create_topic(
            format!("rt{prefix}/cloud"),
            "std_msgs::msg::dds_::String_".to_owned(),
            &dds_qos,
            rustdds::TopicKind::NoKey,
        )
        .unwrap();
    let mut reader = observer
        .create_subscriber(&dds_qos)
        .unwrap()
        .create_datareader_no_key::<Vec<u8>, moq_ros_dds::RawCdrAdapter>(&topic, Some(dds_qos))
        .unwrap();
    let _join = Join(
        Command::new(env!("CARGO_BIN_EXE_moq-ros"))
            .args(["join", &url, "--prefix", &prefix, "--msg-path"])
            .arg(&schemas.0)
            .env("ROS_DOMAIN_ID", "96")
            .env("ROS_LOCALHOST_ONLY", "1")
            .spawn()
            .unwrap(),
    );
    let deadline = Duration::from_secs(10);
    let _session = timeout(deadline, async {
        let request = server.accept().await.unwrap();
        request
            .with_publisher(&origin)
            .with_subscriber(origin.clone())
            .ok()
            .await
            .unwrap()
    })
    .await
    .unwrap();

    let sample = |ms: u64, phase: u8| {
        moq_net::frame::Frame::new(
            moq_net::Timestamp::from_millis(ms).unwrap(),
            bytes::Bytes::from(vec![0, 1, 0, 0, 2, 0, 0, 0, phase, 0, 0, 0]),
        )
    };
    // Each phase publishes until one of its samples comes out of DDS, since a
    // best-effort writer drops whatever it sends before it matches the reader.
    let mut tick = tokio::time::interval(Duration::from_millis(20));
    let mut deliver = async |track: &mut moq_net::track::Producer, mut ms: u64, phase: u8| {
        timeout(deadline, async {
            loop {
                tick.tick().await;
                track.write_frame(sample(ms, phase)).unwrap();
                ms += 20;
                while let Some(received) = reader.take_next_sample().unwrap() {
                    if received.into_value()[8] == phase {
                        return ms;
                    }
                }
            }
        })
        .await
        .unwrap_or_else(|_| panic!("phase {phase} never arrived"))
    };
    let ms = deliver(&mut track, 60_000, b'a').await;
    let _stalled = track.append_group(sample(ms, b's')).unwrap();
    // Long enough for join to be reading the stalled group when newer ones expire it.
    tokio::time::sleep(Duration::from_millis(200)).await;
    let ms = deliver(&mut track, ms + 2_000, b'b').await;

    // One broadcast identity names one key space, so its keys keep moving forward.
    drop(track);
    deliver(&mut publish(), ms, b'c').await;
}
