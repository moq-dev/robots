use super::*;
use tokio_tungstenite::tungstenite::http::HeaderMap;

#[test]
fn local_read_only_defaults_and_explicit_operator() {
    let parse = |args: &[&str]| {
        cli::parse(
            ["foxglove", "tcp://localhost"]
                .into_iter()
                .chain(args.iter().copied()),
        )
    };
    let cli::Command::Foxglove(options) = parse(&[]).unwrap() else {
        panic!()
    };
    assert_eq!(options.listen, SocketAddr::from(([127, 0, 0, 1], 8765)));
    assert!(!options.write && !options.teleop);
    assert!(parse(&["--allow-teleop"]).is_err());
    assert!(parse(&["--allow-teleop", "--command-path", ".ros/cmd/../admin"]).is_err());
    let cli::Command::Foxglove(options) = parse(&[
        "--allow-teleop",
        "--command-path",
        ".ros/cmd/driver",
        "--allow-origin",
        "https://example.org",
        "--allow-origin",
        "https://example.com",
    ])
    .unwrap() else {
        panic!()
    };
    assert!(options.teleop && options.write);
    assert_eq!(
        options.origins,
        ["https://example.org", "https://example.com"]
    );
}

#[test]
fn browser_origins_are_exact_and_unambiguous() {
    let mut headers = HeaderMap::new();
    assert!(allowed(&headers, true, &[]));
    assert!(!allowed(&headers, false, &[]));
    headers.insert("sec-fetch-mode", HeaderValue::from_static("websocket"));
    assert!(!allowed(&headers, true, &[]));
    for invalid in [
        "null",
        "file://",
        "https://app.foxglove.dev.invalid",
        "https://app.foxglove.dev:8080",
        "https://unlisted.invalid",
    ] {
        headers.insert(header::ORIGIN, HeaderValue::from_static(invalid));
        assert!(!allowed(&headers, true, &[]));
    }
    headers.insert(
        header::ORIGIN,
        HeaderValue::from_static("https://app.foxglove.dev"),
    );
    assert!(allowed(&headers, true, &[]));
    headers.append(
        header::ORIGIN,
        HeaderValue::from_static("https://app.foxglove.dev"),
    );
    assert!(!allowed(&headers, true, &[]));
}

#[test]
fn changing_catalog_retires_ids_and_preserves_unaffected_panels() {
    let mut doc = crate::initial_catalog(None, Vec::new());
    let mut schemas = moq_ros_dds::SchemaCatalog::new();
    schemas
        .insert_msg("std_msgs/msg/String", "string data")
        .unwrap();
    doc.types = schemas.catalog_types_for(["std_msgs/msg/String"]).unwrap();
    let mut graph = Graph::default();
    let topic = moq_ros_dds::CatalogTopic {
        name: "/one".into(),
        type_name: doc.types[0].type_name.clone(),
        type_hash: doc.types[0].type_hash.clone(),
        qos_profile: "volatile".into(),
        publishable: false,
    };
    doc.topics.push(topic.clone());
    graph.update(doc.clone(), false).unwrap();
    let id = *graph.channels.keys().next().unwrap();
    doc.topics.push(moq_ros_dds::CatalogTopic {
        name: "/two".into(),
        ..topic.clone()
    });
    assert_eq!(graph.update(doc.clone(), false).unwrap().len(), 1);
    assert_eq!(graph.channels.get(&id), Some(&Source::Topic(topic)));
    assert!(graph.update(doc.clone(), false).unwrap().is_empty());
    let old = doc.topics.remove(0);
    let removed = graph.update(doc.clone(), false).unwrap();
    assert_eq!(
        removed,
        [text(json!({"op":"unadvertise","channelIds":[id]}))]
    );
    doc.topics.push(old);
    graph.update(doc.clone(), false).unwrap();
    assert!(!graph.channels.contains_key(&id));
    // A topic this bridge can't describe is withdrawn and reported once, and
    // the other one stays.
    let kept = doc.topics[1].clone();
    doc.topics[0].type_hash = "RIHS01_invalid".into();
    let messages: Vec<Value> = graph
        .update(doc.clone(), false)
        .unwrap()
        .iter()
        .map(|m| serde_json::from_str(m.to_text().unwrap()).unwrap())
        .collect();
    assert_eq!(messages.len(), 2);
    assert_eq!(messages[0]["op"], "unadvertise");
    assert_eq!(messages[1]["op"], "status");
    assert_eq!(
        graph.channels.values().collect::<Vec<_>>(),
        [&Source::Topic(kept)]
    );
    assert!(graph.update(doc, false).unwrap().is_empty());
}

#[test]
fn described_video_becomes_annex_b_with_parameter_sets_on_keyframes() {
    // SPS 67 42 00 1e, PPS 68 ce, two-byte NAL lengths.
    let avcc = [
        1, 0x42, 0, 0x1e, 0xfd, 0xe1, 0, 4, 0x67, 0x42, 0, 0x1e, 1, 0, 2, 0x68, 0xce,
    ];
    let mut config = hang::catalog::VideoConfig::new(hang::catalog::H264 {
        profile: 0x42,
        constraints: 0,
        level: 0x1e,
        in_band: false,
    });
    assert!(AnnexB::new(&config).unwrap().is_none());
    config.description = Some(Bytes::copy_from_slice(&avcc));
    let annexb = AnnexB::new(&config).unwrap().unwrap();
    assert_eq!(
        &annexb.convert(&[0, 2, 0x65, 9], true).unwrap()[..],
        [
            0, 0, 0, 1, 0x67, 0x42, 0, 0x1e, 0, 0, 0, 1, 0x68, 0xce, 0, 0, 0, 1, 0x65, 9
        ]
    );
    assert_eq!(
        &annexb.convert(&[0, 2, 0x41, 9], false).unwrap()[..],
        [0, 0, 0, 1, 0x41, 9]
    );
    assert!(annexb.convert(&[0, 9, 0x65], true).is_err());
}

#[tokio::test]
async fn a_blocked_send_gives_up_motion_before_it_finishes() {
    let now = tokio::time::Instant::now();
    let (tx, rx) = tokio::sync::oneshot::channel();
    // The send finishes only once motion was released.
    let work = async { rx.await.map_err(session_error) };
    assert!(
        before(Some(now), work, || tx.send(()).unwrap())
            .await
            .unwrap()
    );
    let idle = || panic!("released without need");
    assert!(!before(Some(now), async { Ok(()) }, idle).await.unwrap());
    assert!(!before(None, async { Ok(()) }, idle).await.unwrap());
}

#[test]
fn raw_samples_preserve_encapsulation_and_reject_time_overflow() {
    let clock = Some(CatalogClock {
        unix_origin_us: 1_800_000_000_000_000,
    });
    let nanos = unix_nanos(clock, moq_net::Timestamp::from_micros(123).unwrap()).unwrap();
    assert_eq!(nanos, 1_800_000_000_000_123_000);
    assert!(
        unix_nanos(
            clock,
            moq_net::Timestamp::from_micros(u64::MAX / 1000).unwrap()
        )
        .is_err()
    );
    for representation in [0, 1, 6, 7] {
        let data = [0, representation, 0, 0, 1, 2, 3];
        let frame = sample(u32::MAX, nanos, &data).unwrap().into_data();
        assert_eq!(&frame[1..5], &u32::MAX.to_le_bytes());
        assert_eq!(&frame[5..13], &nanos.to_le_bytes());
        assert_eq!(&frame[13..], &data);
    }
}

#[test]
fn native_names_take_priority_over_synthetic_video() {
    let mut doc = crate::initial_catalog(None, Vec::new());
    let mut schemas = moq_ros_dds::SchemaCatalog::new();
    schemas
        .insert_msg("std_msgs/msg/String", "string data")
        .unwrap();
    doc.types = schemas.catalog_types_for(["std_msgs/msg/String"]).unwrap();
    doc.topics.push(moq_ros_dds::CatalogTopic {
        name: "/image/compressed_video".into(),
        type_name: doc.types[0].type_name.clone(),
        type_hash: doc.types[0].type_hash.clone(),
        qos_profile: "volatile".into(),
        publishable: false,
    });
    doc.cameras.push(moq_ros_dds::CatalogCamera {
        name: "front".into(),
        track: "cam/front.hang".into(),
        source_kind: Some("topic".into()),
        source: Some("/image".into()),
    });
    let mut graph = Graph::default();
    graph.update(doc.clone(), false).unwrap();
    assert_eq!(graph.channels.len(), 2);
    assert!(graph.channels.values().any(|source| matches!(source,Source::Video(_,name) if name == "/image/compressed_video/moq_video_1")));
    assert!(graph.update(doc, false).unwrap().is_empty());
}

#[test]
fn command_fences_reject_a_retained_group_from_another_robot() {
    let schema: serde_json::Value = serde_json::from_str(include_str!(
        "../../../../schemas/ros-command.v1.schema.json"
    ))
    .unwrap();
    let validator = jsonschema::draft202012::new(&schema).unwrap();
    for kind in ["publish", "claim", "heartbeat", "release"] {
        let mut wire = serde_json::json!({
            "kind":kind, "expected_broadcast_identity":"test",
            "expected_lease_epoch":0,
        });
        if kind == "publish" {
            wire["topic"] = "/status".into();
            wire["type"] = "std_msgs/msg/String".into();
            wire["type_hash"] = format!("RIHS01_{}", "a".repeat(64)).into();
            wire["payload_base64"] = "AQI=".into();
        }
        let decode = |wire: &serde_json::Value| {
            crate::decode_command(wire.to_string().as_bytes(), ".ros/cmd/operator", "test")
        };
        assert!(validator.is_valid(&wire));
        assert!(decode(&wire).is_ok());
        wire["expected_broadcast_identity"] = "another-robot".into();
        assert!(decode(&wire).is_err());
    }
}

/// A robot's lease kernel behind a bridge, which sees commands and echoes the
/// lease only when a test says so.
struct Robot {
    kernel: moq_ros_dds::LiveCommandBridge,
    commands: moq_net::track::Ordered,
    echo: moq_json::snapshot::Producer<Value>,
    clock: crate::MonotonicTimestamp,
    _ros: broadcast::Producer,
    _velocity: moq_net::datagram::Consumer,
}

impl Robot {
    async fn new(ttl: u64) -> (Self, Bridge) {
        let origin = moq_tokio::origin::spawn();
        let remote = origin.consume();
        let ros = moq_net::broadcast::Info::new().produce();
        let info = moq_net::track::Info::default().with_timescale(moq_net::Timescale::MICRO);
        let echo = crate::snapshot_producer(ros.create_track("lease", info).unwrap());
        let command = Access::command(Some(".ros/cmd/driver".into())).unwrap();
        let access = Access::new(origin, remote.clone(), &command, true).unwrap();
        let broadcast = remote.request(".ros/cmd/driver", None).await.unwrap();
        let commands = broadcast.track("lease").unwrap();
        // A live start would skip the commands sent before the first read.
        let every_command = moq_net::track::Subscription::default()
            .with_ranges([moq_net::track::Range::from(moq_net::track::Start::Oldest)]);
        let commands = commands.subscribe(every_command).await.unwrap().ordered();
        let consumer = ros.consume();
        let mut robot = Self {
            kernel: moq_ros_dds::LiveCommandBridge::new(moq_ros_dds::BridgeConfig {
                lease_ttl_ms: ttl,
                ..Default::default()
            }),
            commands,
            echo,
            clock: Default::default(),
            _ros: ros,
            _velocity: broadcast.datagrams("cmd_vel").unwrap(),
        };
        robot.echo();
        let bridge = Bridge {
            remote,
            ros: consumer,
            access: Some(access),
            panels: Arc::new(Semaphore::new(1)),
        };
        (robot, bridge)
    }

    fn echo(&mut self) {
        let lease = self.kernel.lease();
        crate::publish_lease_snapshot(&mut self.echo, &mut self.clock, lease, "test").unwrap();
    }

    async fn read(&mut self) -> Vec<u8> {
        let mut group = self.commands.next_group().await.unwrap().unwrap();
        group.read_frame().await.unwrap().unwrap().payload.to_vec()
    }

    /// Apply the next command, returning its kind, epoch and whether it was accepted.
    async fn apply(&mut self) -> (String, Option<u64>, bool) {
        let frame = self.read().await;
        let wire: Value = serde_json::from_slice(&frame).unwrap();
        let command = crate::decode_command(&frame, ".ros/cmd/driver", "test").unwrap();
        assert!(command.grant_id.is_some_and(|grant| grant > 0));
        (
            wire["kind"].as_str().unwrap().into(),
            wire["expected_lease_epoch"].as_u64(),
            self.kernel.apply(&command, 0).unwrap().accepted,
        )
    }
}

fn open_teleop(writer: &mut Writer<'_>) {
    let channels = serde_json::from_value(json!([{
        "id":9, "topic":"/cmd_vel", "encoding":"cdr", "schemaName":"geometry_msgs/msg/Twist"
    }]))
    .unwrap();
    writer.advertise(&Graph::default(), channels).unwrap();
}

#[tokio::test]
async fn a_teleop_panel_reopened_before_its_first_grant_echo_claims_again() {
    // Echo the grant alone, or only the release that follows it.
    for echo_grant in [true, false] {
        let (mut robot, bridge) = Robot::new(60_000).await;
        let mut writer = Writer::new(&bridge).await.unwrap();
        open_teleop(&mut writer);
        // Closing a panel whose claim is still held must not forget the release.
        for _ in 0..2 {
            writer.unadvertise(vec![9]).unwrap();
            open_teleop(&mut writer);
        }
        assert_eq!(robot.apply().await, ("claim".into(), Some(0), true));
        if echo_grant {
            robot.echo();
        }
        assert_eq!(robot.apply().await, ("release".into(), None, true));
        if !echo_grant {
            robot.echo();
        }
        assert!(writer.event().await.unwrap().is_none());
        assert_eq!(robot.apply().await, ("claim".into(), Some(2), true));
        robot.echo();
        // The grant is live, so the next thing due is its heartbeat.
        assert!(writer.event().await.unwrap().is_none());
        writer.unadvertise(vec![9]).unwrap();
        assert_eq!(robot.apply().await, ("release".into(), Some(3), true));
    }
}

#[tokio::test]
async fn a_claim_that_is_never_echoed_holds_the_next_one_only_for_a_lease() {
    let (mut robot, bridge) = Robot::new(500).await;
    let mut writer = Writer::new(&bridge).await.unwrap();
    open_teleop(&mut writer);
    writer.unadvertise(vec![9]).unwrap();
    open_teleop(&mut writer);
    // The robot never applies the first claim, so its epoch stays.
    for kind in ["claim", "release"] {
        let wire: Value = serde_json::from_slice(&robot.read().await).unwrap();
        assert_eq!(wire["kind"], kind);
    }
    assert!(writer.event().await.unwrap().is_none());
    assert_eq!(robot.apply().await, ("claim".into(), Some(0), true));
}

#[tokio::test]
async fn cross_rank_winner_survives_panel_close_before_or_after_echo() {
    for close_first in [false, true] {
        let (mut robot, bridge) = Robot::new(60_000).await;
        let mut writer = Writer::new(&bridge).await.unwrap();
        open_teleop(&mut writer);
        let pending =
            crate::decode_command(&robot.read().await, ".ros/cmd/driver", "test").unwrap();
        assert_eq!(pending.expected_lease_epoch, Some(0));
        let other = moq_ros_dds::CommandMessage::from_relay_path(
            ".ros/cmd/rank-5/driver",
            moq_ros_dds::CommandKind::Claim,
            [],
        )
        .unwrap()
        .with_expected_epoch(0)
        .with_grant_id(if pending.grant_id == Some(1) { 2 } else { 1 });
        let winner = robot.kernel.apply(&other, 0).unwrap();
        assert!(winner.accepted);
        assert!(!robot.kernel.apply(&pending, 0).unwrap().accepted);
        if close_first {
            writer.unadvertise(vec![9]).unwrap();
            assert_eq!(robot.apply().await, ("release".into(), None, false));
        } else {
            robot.echo();
            let status = writer.event().await.unwrap().unwrap();
            let status: Value = serde_json::from_str(status.to_text().unwrap()).unwrap();
            assert_eq!(status["level"], 2);
            assert_eq!(
                status["message"],
                crate::session_error("motion lease lost").to_string()
            );
        }
        assert_eq!(robot.kernel.lease(), winner.state);
    }
}
