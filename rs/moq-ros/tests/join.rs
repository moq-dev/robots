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
    let snapshot = |name: &str, value: serde_json::Value| {
        let track = route
            .broadcast()
            .create_track(
                name,
                moq_net::track::Info::default()
                    .with_timescale(moq_net::Timescale::MICRO)
                    .with_max_age(None),
            )
            .unwrap();
        let mut producer = moq_json::snapshot::Producer::new(
            track,
            moq_json::snapshot::Config::default().with_deltas(false),
        );
        producer
            .update(&value, moq_net::Timestamp::from_micros(1).unwrap())
            .unwrap();
        producer
    };
    let _lease = snapshot(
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
