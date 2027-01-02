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
    assert!(parse(&["--max-delay", "1s"]).is_err());
    for invalid in ["0", "0ms", "1h", "18446744073709551615m"] {
        assert!(parse(&["--allow-write", "--max-delay", invalid]).is_err());
    }
    for value in ["250ms", "2", "3s", "4m"] {
        let cli::Command::Foxglove(options) =
            parse(&["--max-delay", value, "--allow-write"]).unwrap()
        else {
            panic!()
        };
        assert_eq!(options.max_delay, Some(cli::parse_duration(value).unwrap()));
    }
    let lan = ["--listen", "0.0.0.0:8765"];
    assert!(parse(&lan).is_ok());
    for options in [
        &["--allow-write"][..],
        &["--allow-teleop", "--command-path", ".ros/cmd/driver"],
    ] {
        let mut args = lan.to_vec();
        args.extend(options);
        assert!(
            parse(&args)
                .unwrap_err()
                .to_string()
                .contains("--allow-remote-write")
        );
        args.push("--allow-remote-write");
        assert!(parse(&args).is_ok());
    }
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
fn host_requires_a_single_local_authority() {
    let local = "127.0.0.1:8765".parse().unwrap();
    let remote = "192.0.2.10:8765".parse().unwrap();
    let mut headers = HeaderMap::new();
    assert!(!valid_host(&headers, local));
    for host in ["127.0.0.1:8765", "localhost:8765"] {
        headers.insert(header::HOST, HeaderValue::from_static(host));
        assert!(valid_host(&headers, local));
        assert!(valid_host(
            &headers,
            "[::ffff:127.0.0.1]:8765".parse().unwrap()
        ));
        assert!(!valid_host(&headers, remote));
    }
    for host in [
        "localhost",
        "localhost:8764",
        "rebinding.invalid:8765",
        "127.0.0.2:8765",
    ] {
        headers.insert(header::HOST, HeaderValue::from_static(host));
        assert!(!valid_host(&headers, local));
    }
    let mapped = "[::ffff:192.0.2.10]:8765".parse().unwrap();
    for host in ["[::ffff:192.0.2.10]:8765", "[::ffff:c000:20a]:8765"] {
        headers.insert(header::HOST, HeaderValue::from_static(host));
        assert!(valid_host(&headers, mapped));
        assert!(!valid_host(&headers, local));
    }
    headers.insert(header::HOST, HeaderValue::from_static("192.0.2.10:8765"));
    assert!(valid_host(&headers, remote));
    assert!(valid_host(&headers, mapped));
    headers.append(header::HOST, HeaderValue::from_static("192.0.2.10:8765"));
    assert!(!valid_host(&headers, remote));
}

#[test]
fn write_budget_is_per_client_and_recovers_one_frame_at_a_time() {
    let mut rate = write::WriteRate::default();
    let now = tokio::time::Instant::now();
    for _ in 0..rpc::MAX_RPC_CONCURRENCY {
        rate.admit(now).unwrap();
    }
    assert!(rate.admit(now).is_err());
    write::WriteRate::default().admit(now).unwrap();
    let later = now + Duration::from_secs(1) / rpc::MAX_RPC_CONCURRENCY as u32;
    rate.admit(later).unwrap();
    assert!(rate.admit(later).is_err());
}

#[tokio::test]
async fn one_client_cannot_take_all_panel_permits() {
    let (_robot, mut bridge) = Robot::new(500).await;
    bridge.panels = Arc::new(Semaphore::new(rpc::MAX_RPC_CONCURRENCY));
    let bridge = Arc::new(bridge);
    let mut graph = Graph::default();
    graph.channels.insert(
        1,
        Source::Topic(moq_ros_dds::CatalogTopic {
            name: "/status".into(),
            type_name: "std_msgs/msg/String".into(),
            type_hash: String::new(),
            qos_profile: "volatile".into(),
            publishable: false,
        }),
    );
    let mut panels = Panels::default();
    let subscribe = |id| Subscription { id, channel_id: 1 };
    let half = rpc::MAX_RPC_CONCURRENCY / 2;
    panels
        .subscribe(&bridge, &graph, (0..half as u32).map(subscribe).collect())
        .unwrap();
    assert!(
        panels
            .subscribe(&bridge, &graph, vec![subscribe(100)])
            .is_err()
    );
    assert_eq!(bridge.panels.available_permits(), half);
    Panels::default()
        .subscribe(&bridge, &graph, vec![subscribe(100)])
        .unwrap();
    drop(panels);
    assert_eq!(bridge.panels.available_permits(), rpc::MAX_RPC_CONCURRENCY);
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
    for kind in ["claim", "heartbeat", "release"] {
        let mut wire = serde_json::json!({
            "kind":kind, "expected_broadcast_identity":"test",
            "expected_lease_epoch":0,
        });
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
    origin: origin::Producer,
    kernel: moq_ros_dds::LiveCommandBridge,
    commands: moq_net::track::Ordered,
    echo: moq_json::snapshot::Producer<Value>,
    clock: crate::MonotonicTimestamp,
    _ros: broadcast::Producer,
    _velocity: moq_net::datagram::Consumer,
}

impl Robot {
    async fn new(ttl: u64) -> (Self, Bridge) {
        Self::open(ttl, None).await
    }

    async fn open(ttl: u64, max_delay: Option<Duration>) -> (Self, Bridge) {
        let origin = moq_tokio::origin::spawn();
        let remote = origin.consume();
        let mut info = moq_net::broadcast::Info::new();
        info.identity = Some("test".parse().unwrap());
        let ros = info.produce();
        let info = moq_net::track::Info::default().with_timescale(moq_net::Timescale::MICRO);
        let echo = crate::snapshot_producer(ros.create_track("lease", info).unwrap());
        let command = cli::operator(Some(".ros/cmd/driver".into())).unwrap();
        let access =
            Access::new(origin.clone(), remote.clone(), &command, true, max_delay).unwrap();
        let broadcast = remote.request(".ros/cmd/driver", None).await.unwrap();
        let commands = broadcast.track("lease").unwrap();
        // A live start would skip the commands sent before the first read.
        let every_command = moq_net::track::Subscription::default()
            .with_ranges([moq_net::track::Range::from(moq_net::track::Start::Oldest)]);
        let commands = commands.subscribe(every_command).await.unwrap().ordered();
        let consumer = ros.consume();
        let mut robot = Self {
            origin,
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

#[tokio::test(start_paused = true)]
async fn stalled_topic_expires_each_unsent_write_and_recovers_in_order() {
    stalled_topic(None, Duration::from_secs(5)).await;
    let delay = Duration::from_millis(250);
    stalled_topic(Some(delay), delay).await;
}

async fn stalled_topic(max_delay: Option<Duration>, expected: Duration) {
    use futures_util::FutureExt;
    use tokio::time::{Instant, advance};

    let (robot, bridge) = Robot::open(60_000, max_delay).await;
    let mut writer = Writer::new(&bridge).await.unwrap();
    let mut doc = crate::initial_catalog(None, Vec::new());
    let ty = "std_msgs/msg/UInt8";
    let mut schemas = moq_ros_dds::SchemaCatalog::new();
    schemas.insert_msg(ty, "uint8 data").unwrap();
    doc.types = schemas.catalog_types_for([ty]).unwrap();
    doc.topics.push(moq_ros_dds::CatalogTopic {
        name: "/lamp".into(),
        type_name: ty.into(),
        type_hash: doc.types[0].type_hash.clone(),
        qos_profile: "volatile".into(),
        publishable: true,
    });
    let mut graph = Graph::default();
    graph.update(doc, true).unwrap();
    for id in [1, 2] {
        let ads = json!([{"id":id, "topic":"/lamp", "encoding":"cdr", "schemaName":ty}]);
        writer
            .advertise(&graph, serde_json::from_value(ads).unwrap())
            .unwrap();
    }
    let (tx, mut seen) = tokio::sync::mpsc::unbounded_channel();
    let resume = Arc::new(tokio::sync::Notify::new());
    let reader = resume.clone();
    let mut server = rpc::RpcServer::new(
        robot.origin.clone(),
        bridge.remote.clone(),
        rpc::FenceGate::new(crate::rpc_lease_snapshot(robot.kernel.lease(), "test")),
        Arc::new(move |request, reply, _| {
            let frame = request.frame;
            let value = frame.payload[4];
            tx.send(value).unwrap();
            let reader = reader.clone();
            Box::pin(async move {
                if value == 1 {
                    reader.notified().await;
                }
                reply
                    .send(rpc::RpcFrame::status_with_hash(
                        rpc::RpcKind::Status,
                        frame.type_hash,
                        frame.fence,
                        rpc::RpcStatus::ok(),
                    ))
                    .await
                    .map_err(|_| rpc::RpcError::Closed)
            })
        }),
    )
    .unwrap();
    server
        .update([rpc::publish_track_path("", "/lamp").unwrap()].into())
        .unwrap();
    let frame = |id, value| Bytes::from(vec![1, id, 0, 0, 0, 0, 1, 0, 0, value]);
    let expired = |message: Message| {
        let status: Value = serde_json::from_slice(&message.into_data()).unwrap();
        assert_eq!(status["op"], "status");
        assert_eq!(status["level"], 2);
        assert!(
            status["message"]
                .as_str()
                .unwrap()
                .contains("/lamp expired")
        );
    };

    writer.binary(&graph, frame(1, 1)).unwrap();
    assert!(writer.event().now_or_never().is_none());
    assert_eq!(seen.recv().await, Some(1));
    let arrival = Instant::now();
    for _ in 1..rpc::MAX_RPC_CONCURRENCY {
        writer.binary(&graph, frame(2, 2)).unwrap();
    }
    // Recover one rate token without freeing any pending RPC slots.
    advance(Duration::from_secs(1) / rpc::MAX_RPC_CONCURRENCY as u32).await;
    let error = writer.binary(&graph, frame(1, 3)).unwrap_err();
    assert!(error.to_string().contains("too many pending RPCs"));
    for _ in 1..rpc::MAX_RPC_CONCURRENCY {
        expired(writer.event().await.unwrap().unwrap());
    }
    assert_eq!(arrival.elapsed(), expected);
    for (id, value) in [(2, 4), (1, 5), (2, 6)] {
        writer.binary(&graph, frame(id, value)).unwrap();
    }
    resume.notify_one();
    // Complete the stalled write, then the first two fresh ones.
    for _ in 0..3 {
        assert!(writer.event().await.unwrap().is_none());
    }
    // The last one has been promoted but has not been polled yet.
    advance(expected).await;
    expired(writer.event().await.unwrap().unwrap());
    assert_eq!(seen.try_recv().unwrap(), 4);
    assert_eq!(seen.try_recv().unwrap(), 5);
    assert!(seen.try_recv().is_err());
}

fn open_teleop(writer: &mut Writer<'_>) {
    let channels = serde_json::from_value(json!([{
        "id":9, "topic":"/cmd_vel", "encoding":"cdr", "schemaName":"geometry_msgs/msg/Twist"
    }]))
    .unwrap();
    writer.advertise(&Graph::default(), channels).unwrap();
}

#[tokio::test(start_paused = true)]
async fn excess_writes_release_pending_and_active_motion_and_identify_failed_calls() {
    for granted in [false, true] {
        let (mut robot, bridge) = Robot::new(60_000).await;
        let mut writer = Writer::new(&bridge).await.unwrap();
        open_teleop(&mut writer);
        assert_eq!(robot.apply().await, ("claim".into(), Some(0), true));
        if granted {
            robot.echo();
            assert!(writer.event().await.unwrap().is_none());
        }
        let graph = Graph::default();
        let twist = |speed: f64| {
            let mut cdr = moq_ros_dds::zero_twist_payload();
            cdr[4..12].copy_from_slice(&speed.to_le_bytes());
            Bytes::from([&[1, 9, 0, 0, 0][..], &cdr].concat())
        };
        for _ in 0..rpc::MAX_RPC_CONCURRENCY {
            writer.binary(&graph, twist(0.25)).unwrap();
        }
        assert!(writer.binary(&graph, twist(0.0)).is_err());
        assert_eq!(
            robot.apply().await,
            ("release".into(), granted.then_some(1), true)
        );
        assert_eq!(robot.kernel.lease().owner, 0);
        assert!(writer.limit().is_none());
        let service =
            Bytes::from_static(&[2, 3, 0, 0, 0, 7, 0, 0, 0, 3, 0, 0, 0, b'c', b'd', b'r']);
        let failure = writer.binary(&graph, service).unwrap().unwrap();
        let reply: Value = serde_json::from_str(failure.to_text().unwrap()).unwrap();
        assert_eq!(reply["op"], "serviceCallFailure");
        assert_eq!(reply["serviceId"], 3);
        assert_eq!(reply["callId"], 7);
        assert!(reply["message"].as_str().unwrap().contains("rate exceeded"));
    }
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

#[test]
fn foxglove_advertises_idl_char_ros2msg_and_skips_tampered_hash() {
    let idl = "module demo { struct CharTag { char code; char label[3]; }; };";
    let canonical =
        moq_ros_dds::ros_schema::idl_canonical_json_text("demo/msg/CharTag", idl, "").unwrap();
    let hash = moq_ros_dds::ros_schema::hash_idl_text("demo/msg/CharTag", idl, "").unwrap();
    let mut doc = crate::initial_catalog(None, Vec::new());
    let entry = moq_ros_dds::CatalogType {
        type_name: "demo/msg/CharTag".into(),
        type_hash: hash.clone(),
        definition: serde_json::from_str(&canonical).unwrap(),
    };
    doc.types.push(entry);
    doc.topics.push(moq_ros_dds::CatalogTopic {
        name: "/tag".into(),
        type_name: "demo/msg/CharTag".into(),
        type_hash: hash.clone(),
        qos_profile: "volatile".into(),
        publishable: false,
    });
    let mut graph = Graph::default();
    let messages: Vec<Value> = graph
        .update(doc.clone(), false)
        .unwrap()
        .iter()
        .map(|m| serde_json::from_str(m.to_text().unwrap()).unwrap())
        .collect();
    assert_eq!(messages.len(), 1);
    assert_eq!(messages[0]["op"], "advertise");
    let channel = &messages[0]["channels"][0];
    assert_eq!(channel["schemaEncoding"], "ros2msg");
    assert_eq!(channel["schemaName"], "demo/msg/CharTag");
    assert_eq!(channel["schema"], "char code\nchar[3] label\n");

    // Tampering the type_hash (even to a structurally valid RIHS01 hash) skips the topic.
    let bad_hash = format!("RIHS01_{}", "f".repeat(64));
    doc.types[0].type_hash = bad_hash.clone();
    doc.topics[0].type_hash = bad_hash;
    let mut graph2 = Graph::default();
    let messages2: Vec<Value> = graph2
        .update(doc, false)
        .unwrap()
        .iter()
        .map(|m| serde_json::from_str(m.to_text().unwrap()).unwrap())
        .collect();
    assert_eq!(messages2[0]["channels"], json!([]));
    assert_eq!(messages2[1]["op"], "status");
}

#[tokio::test]
async fn live_camera_panel_pins_follow_to_robot_identity() {
    let origin = moq_tokio::origin::spawn();
    let remote = origin.consume();
    let robot_id: moq_net::Identity = "robot-alpha".parse().unwrap();
    let impostor_id: moq_net::Identity = "impostor-beta".parse().unwrap();

    let ros_route = origin
        .route(
            "ros",
            moq_net::origin::RouteOptions::hidden().with_identity(robot_id.clone(), 0),
        )
        .unwrap();
    ros_route.announce().unwrap();
    let ros = remote.request("ros", Some(robot_id.clone())).await.unwrap();

    let publish_camera = |identity: moq_net::Identity, frame_id: &str| {
        let route = origin
            .route(
                "cam/front.hang",
                moq_net::origin::RouteOptions::default().with_identity(identity, 0),
            )
            .unwrap();
        let mut broadcast = route.broadcast().clone();
        let mut video = hang::catalog::VideoConfig::new(hang::catalog::H264 {
            profile: 0x42,
            constraints: 0,
            level: 0x1e,
            in_band: true,
        });
        video.container = hang::catalog::Container::Raw;
        let mut producer = moq_mux::catalog::Producer::<crate::RosCatalogExt>::new(
            &mut broadcast,
            moq_mux::catalog::Config::default()
                .with_catalog(hang::catalog::Catalog::<crate::RosCatalogExt>::default()),
        )
        .unwrap();
        let mut track = broadcast
            .create_track("video", producer.track_info(60))
            .unwrap();
        {
            let mut guard = producer.modify(None).unwrap();
            guard.video.renditions.insert("video".into(), video);
            guard.ext.ros = Some(crate::RosMediaMetadata {
                frame_id: frame_id.into(),
            });
        }
        route.announce().unwrap();
        track
            .write_frame(moq_net::frame::Frame::new(
                producer.clock().now(),
                Bytes::from_static(&[0, 0, 0, 1, 0x65, 0x88]),
            ))
            .unwrap();
        (route, producer, track)
    };

    // Publish an impostor camera route first; a pinned panel must never consume it.
    let _impostor = publish_camera(impostor_id, "impostor-frame");
    let bridge = Arc::new(Bridge {
        remote,
        ros,
        access: None,
        panels: Arc::new(Semaphore::new(4)),
    });
    let camera = moq_ros_dds::CatalogCamera {
        name: "front".into(),
        track: "cam/front.hang".into(),
        source_kind: Some("device".into()),
        source: Some("/dev/video0".into()),
    };
    let mut stream = panel(
        bridge,
        Source::Video(camera, "/cam/front/compressed_video".into()),
        None,
        1,
        None,
    );
    assert!(
        tokio::time::timeout(Duration::from_millis(150), stream.next())
            .await
            .is_err(),
        "panel must ignore a camera broadcast with a different identity"
    );

    // Once the robot's own identity publishes the camera route, frames flow from it.
    let _real = publish_camera(robot_id, "robot-frame");
    let message = tokio::time::timeout(Duration::from_secs(2), stream.next())
        .await
        .expect("pinned camera frame should arrive")
        .unwrap()
        .unwrap();
    let payload = message.into_data();
    let schema = CompiledSchema::new(VIDEO_TYPE, VIDEO_MSG, VIDEO_REFS).unwrap();
    let decoded: Value = serde_json::from_str(&schema.decode(&payload[13..]).unwrap()).unwrap();
    assert_eq!(decoded["frame_id"], "robot-frame");
}

#[tokio::test]
async fn live_camera_panel_allows_minted_identity_on_legacy_transport() {
    // Negotiate moq-lite-06 over loopback TCP so moq-net mints a distinct identity per path,
    // exercising the real pre-moq-lite-07 transport path.
    let pub_origin = moq_tokio::origin::spawn();
    let mut listen = moq_tokio::listen::Config::default();
    listen.tcp.bind = Some("127.0.0.1:0".parse().unwrap());
    let server = listen.init(Default::default()).unwrap();
    let mut server = server.listen().await.unwrap();
    let port = server.tcp_local_addr().unwrap().port();
    let pub_consumer = pub_origin.consume().with_hidden(true);
    let server_task = tokio::spawn(async move {
        if let Ok(req) = server.accept().await
            && let Ok(session) = req.with_publisher(pub_consumer).ok().await
        {
            let _ = session.closed().await;
        }
    });

    let ros_route = pub_origin
        .route("ros", moq_net::origin::RouteOptions::hidden())
        .unwrap();
    ros_route.announce().unwrap();

    let cam_route = pub_origin
        .route("cam/front.hang", moq_net::origin::RouteOptions::default())
        .unwrap();
    let mut broadcast = cam_route.broadcast().clone();
    let mut video = hang::catalog::VideoConfig::new(hang::catalog::H264 {
        profile: 0x42,
        constraints: 0,
        level: 0x1e,
        in_band: true,
    });
    video.container = hang::catalog::Container::Legacy;
    let mut producer = moq_mux::catalog::Producer::<crate::RosCatalogExt>::new(
        &mut broadcast,
        moq_mux::catalog::Config::default()
            .with_catalog(hang::catalog::Catalog::<crate::RosCatalogExt>::default()),
    )
    .unwrap();
    let mut track = broadcast
        .create_track("video", producer.track_info(60))
        .unwrap();
    {
        let mut guard = producer.modify(None).unwrap();
        guard.video.renditions.insert("video".into(), video);
        guard.ext.ros = Some(crate::RosMediaMetadata {
            frame_id: "legacy-frame".into(),
        });
    }
    cam_route.announce().unwrap();
    // Hang Legacy container prefixes each frame payload with a varint timestamp (0x00 = 0 us).
    track
        .write_frame(moq_net::frame::Frame::new(
            moq_net::Timestamp::ZERO,
            Bytes::from_static(&[0x00, 0, 0, 0, 1, 0x65, 0x88]),
        ))
        .unwrap();

    let sub_origin = moq_tokio::origin::spawn();
    let remote = sub_origin.consume();
    let mut connect_cfg = crate::token::client_config();
    connect_cfg.version = vec!["moq-lite-06".parse().unwrap()];
    let client = connect_cfg.init(Default::default()).unwrap();
    let client_close = client.clone();
    let connection = client
        .with_subscriber(sub_origin)
        .connect(url::Url::parse(&format!("tcp://127.0.0.1:{port}")).unwrap())
        .await
        .unwrap();

    let ros = tokio::time::timeout(Duration::from_secs(2), remote.request("ros", None))
        .await
        .unwrap()
        .unwrap();
    assert!(
        ros.info()
            .identity
            .as_ref()
            .is_some_and(moq_net::Identity::is_minted),
        "expected minted identity on moq-lite-06 session"
    );

    let bridge = Arc::new(Bridge {
        remote,
        ros,
        access: None,
        panels: Arc::new(Semaphore::new(4)),
    });
    let camera = moq_ros_dds::CatalogCamera {
        name: "front".into(),
        track: "cam/front.hang".into(),
        source_kind: Some("device".into()),
        source: Some("/dev/video0".into()),
    };
    let mut stream = panel(
        bridge,
        Source::Video(camera, "/cam/front/compressed_video".into()),
        None,
        1,
        None,
    );
    let message = tokio::time::timeout(Duration::from_secs(2), stream.next())
        .await
        .expect("legacy minted-identity camera frame should arrive")
        .unwrap()
        .unwrap();
    let payload = message.into_data();
    let schema = CompiledSchema::new(VIDEO_TYPE, VIDEO_MSG, VIDEO_REFS).unwrap();
    let decoded: Value = serde_json::from_str(&schema.decode(&payload[13..]).unwrap()).unwrap();
    assert_eq!(decoded["frame_id"], "legacy-frame");

    drop(stream);
    let _ = connection.close().await;
    client_close.close().await;
    server_task.abort();
}
