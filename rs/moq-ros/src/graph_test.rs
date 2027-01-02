use super::*;

#[test]
fn root_discovery_does_not_grant_topic_writes_or_allow_motion() {
    let config = BridgeConfigFile::parse(
        r#"
        include_prefixes = ["/"]
        publish_topics = ["/", "/command", "/cmd_vel", "/fleet/robot/cmd_vel", "/steering"]
        "#,
    )
    .unwrap();
    let string = "std_msgs/msg/String";
    assert!(config.allows_publish("/command", string));
    for (name, ty) in [
        ("/command/child", string),
        ("/cmd_vel", string),
        ("/fleet/robot/cmd_vel", string),
        ("/steering", "geometry_msgs/msg/Twist"),
        ("/steering", "geometry_msgs/msg/TwistStamped"),
    ] {
        assert!(config.allows_topic(name));
        assert!(!config.allows_publish(name, ty), "{name} {ty}");
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn auto_requires_a_zenoh_router_not_just_a_tcp_listener() {
    let schemas = SchemaCatalog::new();
    let listener = tokio::net::TcpListener::bind(("127.0.0.1", 0))
        .await
        .unwrap();
    let port = listener.local_addr().unwrap().port();
    assert!(select(Rmw::Dds, 0, &schemas, port).await.unwrap().is_none());
    let (result, ()) = tokio::join!(select(Rmw::Auto, 0, &schemas, port), async {
        let (socket, _) = listener.accept().await.unwrap();
        drop(socket);
    });
    assert!(result.unwrap().is_none());
    drop(listener);
    assert!(
        select(Rmw::Auto, 0, &schemas, port)
            .await
            .unwrap()
            .is_none()
    );
    assert!(select(Rmw::Zenoh, 0, &schemas, port).await.is_err());
}

#[test]
fn middleware_is_an_up_and_join_option() {
    for cmd in ["up", "join"] {
        let url = "tcp://127.0.0.1:4443";
        for (args, expected) in [
            (vec![], Rmw::Auto),
            (vec!["--rmw", "auto"], Rmw::Auto),
            (vec!["--rmw", "zenoh"], Rmw::Zenoh),
            (vec!["--rmw", "dds"], Rmw::Dds),
        ] {
            let command = parse_args([cmd, url].into_iter().chain(args)).unwrap();
            let (Command::Up { rmw, .. } | Command::Join { rmw, .. }) = command else {
                panic!()
            };
            assert_eq!(rmw, expected);
        }
        assert!(parse_args([cmd, url, "--rmw", "other"]).is_err());
        assert!(parse_args([cmd, url, "--rmw"]).is_err());
    }
}

/// A writer's locators as RTPS sends them, since RustDDS does not name its type.
fn writer(vendor: [u8; 2], unicast: &[i32], multicast: &[i32]) -> rustdds::discovery::WriterProxy {
    use speedy::{Endianness, Readable};
    let mut guid = [7; 16];
    guid[..2].copy_from_slice(&vendor);
    let wire = |kinds: &[i32]| {
        let mut wire = (kinds.len() as u32).to_le_bytes().to_vec();
        for kind in kinds {
            wire.extend(kind.to_le_bytes());
            wire.extend(7400u32.to_le_bytes());
            wire.extend([0; 12].into_iter().chain([192, 0, 2, 1]));
        }
        wire
    };
    let read = |kinds| Vec::read_from_buffer_with_ctx(Endianness::LittleEndian, &wire(kinds));
    rustdds::discovery::WriterProxy::new(
        rustdds::GUID::from_bytes(guid),
        read(multicast).unwrap(),
        read(unicast).unwrap(),
    )
}

#[test]
fn only_fastdds_shared_memory_without_udp_is_reported() {
    const FASTDDS: [u8; 2] = [0x01, 0x0f];
    const CYCLONE: [u8; 2] = [0x01, 0x10];
    // FastDDS 2 and 3.
    for shm in [16, 19] {
        for (unicast, multicast) in [(&[shm][..], &[][..]), (&[], &[shm]), (&[4, shm], &[])] {
            let observation = shared_memory_only(&writer(FASTDDS, unicast, multicast)).unwrap();
            let kinds = observation.locators.iter().map(|locator| locator.kind);
            assert!(kinds.clone().any(|kind| kind == LocatorKind::SharedMemory));
            let mut monitor = DiscoveryMonitor::default();
            assert!(monitor.observe(&observation).is_some());
            assert!(monitor.warned());
        }
        // UDP in either list reaches us, whatever else is offered.
        for udp in [1, 2] {
            assert!(shared_memory_only(&writer(FASTDDS, &[shm, udp], &[])).is_none());
            assert!(shared_memory_only(&writer(FASTDDS, &[shm], &[udp])).is_none());
        }
        // CycloneDDS numbers iceoryx 16 too.
        assert!(shared_memory_only(&writer(CYCLONE, &[shm], &[])).is_none());
    }
    // Invalid, reserved, TCP, raw Ethernet, and nothing are not shared memory.
    for kind in [-1, 0, 4, 8, 0x8000, 0x0200_0000] {
        assert!(shared_memory_only(&writer(FASTDDS, &[kind], &[])).is_none());
        assert_eq!(locator_kind(true, kind), LocatorKind::Unknown);
    }
    assert!(shared_memory_only(&writer(FASTDDS, &[], &[])).is_none());
}

#[tokio::test]
async fn demand_and_data_flow_without_discovery_ticks() {
    use futures_util::{FutureExt, StreamExt, stream::FuturesUnordered};
    let domain = crate::test_dds::claim_dds_domain();
    let config = domain.dds_config();
    let schemas = SchemaCatalog::new();
    let (graph, mut discovery) = open(Rmw::Dds, &config, &schemas, true).await.unwrap();
    let (peer, _markers) = open(Rmw::Dds, &config, &schemas, false).await.unwrap();
    let broadcast = moq_net::broadcast::Info::new().produce();
    let track = broadcast
        .create_track(
            "t",
            moq_net::track::Info::default().with_timescale(moq_net::Timescale::MICRO),
        )
        .unwrap();
    let consumer = track.consume();
    let qos = remote_topic_qos(Some("volatile"), Some("reliable"), Some(32));
    let ty = "geometry_msgs/msg/Twist";
    let name = "/input";
    let topic = LiveTopic {
        demand: track.demand(),
        raw_wanted: false,
        media_wanted: false,
        refresh: Default::default(),
        retired: Default::default(),
        ringed: false,
        topic: Topic {
            name: name.into(),
            ty: ty.into(),
            qos: qos.clone(),
            retained_limit: 1,
            input_only: false,
            departed: false,
        },
        track,
        reader: None,
        timestamp: Default::default(),
        retained: retained::Retained::new(),
        last_emit_micros: None,
        max_rate_hz: 0,
        media: None,
        media_active: false,
    };
    let mut topics = FuturesUnordered::new();
    topics.push(topic.ready());
    let mut retained_bytes = 0;
    let mut catalog = [CatalogTopic {
        name: name.into(),
        type_name: ty.into(),
        type_hash: String::new(),
        qos_profile: qos_profile(&qos, 0),
        publishable: false,
    }];
    let mut forward = |live: &mut LiveTopic, sample| {
        live.forward(
            &graph,
            &mut discovery,
            sample,
            None,
            &mut retained_bytes,
            Some(&mut catalog[0]),
        )
        .unwrap();
    };
    let (mut live, event) = topics.next().await.unwrap().unwrap();
    forward(&mut live, event);
    assert!(live.reader.is_none());
    topics.push(live.ready());
    assert!(topics.next().now_or_never().is_none());

    let payload = moq_ros_dds::zero_twist_payload();
    let publisher = peer.publisher(name, ty, &qos).unwrap();
    let sub = consumer.subscribe(None).await.unwrap();
    // The demand wake alone must open the reader, even if no data has arrived.
    let (mut live, event) = topics.next().now_or_never().unwrap().unwrap().unwrap();
    forward(&mut live, event);
    assert!(live.reader.is_some());
    topics.push(live.ready());
    assert!(topics.next().now_or_never().is_none());

    // Only DDS discovery itself runs. The bridge has no discovery ticks here.
    publisher.matched().await;
    publisher.write(payload.clone()).unwrap();
    let (mut live, sample) = topics.next().await.unwrap().unwrap();
    assert!(sample.is_some());
    forward(&mut live, sample);
    let mut ordered = sub.ordered();
    let mut group = ordered.next_group().await.unwrap().unwrap();
    assert_eq!(group.read_frame().await.unwrap().unwrap().payload, payload);
    drop(group);
    // Lose the last viewer between ready and forward, then regain one
    // before polling the watch again. No demand edge will be delivered.
    publisher.write(payload.clone()).unwrap();
    let (mut live, sample) = live.ready().await.unwrap();
    assert!(sample.is_some());
    drop(ordered);
    assert!(!live.demand.wanted());
    forward(&mut live, sample);
    let replacement = consumer.subscribe(None).await.unwrap();
    assert!(live.reader.is_some());
    topics.push(live.ready());
    assert!(topics.next().now_or_never().is_none());
    drop(replacement);
    let (mut live, event) = topics.next().await.unwrap().unwrap();
    forward(&mut live, event);
    assert!(live.reader.is_none());

    // A latched topic opens even with no demand, before its first publication.
    live.topic.name = "/latched".into();
    live.topic.qos = remote_topic_qos(Some("transient_local"), Some("reliable"), Some(32));
    forward(&mut live, None);
    assert!(live.reader.is_some());
    let writer = peer
        .publisher(&live.topic.name, ty, &live.topic.qos)
        .unwrap();
    writer.matched().await;
    let mut latched = payload;
    latched[4..12].copy_from_slice(&2.0f64.to_le_bytes());
    writer.write(latched.clone()).unwrap();
    let (mut live, sample) = live.ready().await.unwrap();
    // A previous writer disappeared before the replacement's sample woke
    // the reader. Prune it before publishing this group, without a refresh.
    let stale = Bytes::from(moq_ros_dds::zero_twist_payload());
    assert!(
        live.retained
            .insert(
                &mut retained_bytes,
                [0; 16],
                live.topic.retained_limit,
                1,
                stale,
                |_| Ok(()),
            )
            .unwrap()
    );
    live.forward(
        &graph,
        &mut discovery,
        sample,
        None,
        &mut retained_bytes,
        Some(&mut catalog[0]),
    )
    .unwrap();
    assert_eq!(retained_bytes, latched.len() as u64);
    let mut late = consumer.subscribe(None).await.unwrap().ordered();
    let mut group = late.next_group().await.unwrap().unwrap();
    assert_eq!(group.read_frame().await.unwrap().unwrap().payload, latched);
}

#[tokio::test(flavor = "multi_thread")]
async fn zenoh_match_and_inbox_wake_without_discovery_ticks() {
    use futures_util::FutureExt;
    let config = zenoh::Config::from_json5(
        r#"{mode:"router",listen:{endpoints:["tcp/127.0.0.1:0"]},
            scouting:{multicast:{enabled:false},gossip:{enabled:false}}}"#,
    )
    .unwrap();
    let router = zenoh::open(config).await.unwrap();
    let locator = router.info().locators().await[0].to_string();
    let port = locator.rsplit(':').next().unwrap().parse().unwrap();
    let mut schemas = SchemaCatalog::new();
    let ty = "std_msgs/msg/Int32";
    let wire = "std_msgs::msg::dds_::Int32_";
    let hash = schemas
        .insert_msg(ty, "int32 data\n")
        .unwrap()
        .type_hash
        .clone();
    let graph = z::Graph::open(0, &schemas, port, false)
        .await
        .unwrap()
        .unwrap();
    let qos = remote_topic_qos(Some("volatile"), Some("reliable"), Some(32));
    let payload = vec![0, 1, 0, 0, 42, 0, 0, 0];
    let writer = graph.publisher("/input", ty, Default::default()).unwrap();
    let matched = writer.wait_matched();
    tokio::pin!(matched);
    assert!(matched.as_mut().now_or_never().is_none());
    let sub = router
        .declare_subscriber(format!("0/input/{wire}/{hash}"))
        .await
        .unwrap();
    matched.await.unwrap();
    writer.write(payload.clone()).unwrap();
    assert_eq!(
        sub.recv_async()
            .await
            .unwrap()
            .payload()
            .to_bytes()
            .as_ref(),
        payload
    );

    // Publish as a native rmw_zenoh endpoint. Bridge endpoints are filtered.
    let token = format!(
        "@ros2_lv/0/{}/0/1/MP/%/%/native/%output/{wire}/{hash}/::,32:,:,:,,",
        router.zid()
    );
    let gid = xxhash_rust::xxh3::xxh3_128(token.as_bytes()).to_le_bytes();
    let _token = router.liveliness().declare_token(token).await.unwrap();
    let publisher = router
        .declare_publisher(format!("0/output/{wire}/{hash}"))
        .await
        .unwrap();
    let matches = publisher.matching_listener().await.unwrap();
    let mut reader = LocalGraph::subscribe(
        &graph,
        &Topic {
            name: "/output".into(),
            ty: ty.into(),
            qos,
            retained_limit: 1,
            input_only: false,
            departed: false,
        },
    )
    .unwrap();
    while !publisher.matching_status().await.unwrap().matching() {
        matches.recv_async().await.unwrap();
    }
    while !graph.writers("/output", ty).contains(&gid) {
        tokio::task::yield_now().await;
    }
    let mut header = 1i64.to_le_bytes().to_vec();
    header.extend(0i64.to_le_bytes());
    header.push(16);
    header.extend(gid);
    let sample = reader.next_sample();
    tokio::pin!(sample);
    assert!(sample.as_mut().now_or_never().is_none());
    publisher
        .put(payload.clone())
        .attachment(header)
        .await
        .unwrap();
    assert_eq!(sample.await.unwrap(), (gid, 1, payload));
}

#[tokio::test(flavor = "multi_thread")]
async fn live_topic_rate_limit_uses_monotonic_bridge_clock() {
    use kio::clock::sim;
    use std::time::Duration;

    let domain = crate::test_dds::claim_dds_domain();
    let config = domain.dds_config();
    let schemas = SchemaCatalog::new();
    let (graph, mut discovery) = open(Rmw::Dds, &config, &schemas, true).await.unwrap();
    let qos = remote_topic_qos(Some("volatile"), Some("reliable"), Some(32));
    let payload = moq_ros_dds::zero_twist_payload();
    // Under simulated monotonic time (`kio::clock::sim`), wall-clock `SystemTime` does not
    // advance by 100 ms in a few microseconds of real execution. Only a monotonic clock limiter
    // admits the sample after `sim::advance(100 ms)` and drops the sample at `t = 50 ms`.
    let received = sim::run(async {
        let broadcast = moq_net::broadcast::Info::new().produce();
        let track = broadcast
            .create_track(
                "rate_limited",
                moq_net::track::Info::default()
                    .with_timescale(moq_net::Timescale::MICRO)
                    .with_max_age(None),
            )
            .unwrap();
        let consumer = track.consume();
        let sub = consumer
            .subscribe(moq_net::track::Subscription::from(
                moq_net::track::Start::Oldest,
            ))
            .await
            .unwrap();
        let mut ordered = sub.ordered();
        let mut live = LiveTopic {
            demand: track.demand(),
            raw_wanted: true,
            media_wanted: false,
            refresh: Default::default(),
            retired: Default::default(),
            ringed: false,
            topic: Topic {
                name: "/rate".into(),
                ty: "geometry_msgs/msg/Twist".into(),
                qos,
                retained_limit: 1,
                input_only: false,
                departed: false,
            },
            track,
            reader: None,
            timestamp: MonotonicTimestamp::with_clock(moq_mux::Clock::new()),
            retained: retained::Retained::new(),
            last_emit_micros: None,
            max_rate_hz: 10, // 100 ms minimum interval
            media: None,
            media_active: false,
        };
        let mut retained_bytes = 0;
        let writer = [1u8; 16];
        let mut received = Vec::new();
        // t = 0 ms -> emitted
        live.forward(
            &graph,
            &mut discovery,
            Some((writer, 1, payload.clone())),
            None,
            &mut retained_bytes,
            None,
        )
        .unwrap();
        let mut first = ordered.next_group().await.unwrap().expect("t=0 sample");
        while let Some(frame) = first.read_frame().await.unwrap() {
            received.push(frame.payload.to_vec());
        }
        // t = 50 ms -> rate-limited (dropped)
        sim::advance(Duration::from_millis(50)).await;
        live.forward(
            &graph,
            &mut discovery,
            Some((writer, 2, vec![0, 1, 0, 0, 2])),
            None,
            &mut retained_bytes,
            None,
        )
        .unwrap();
        // t = 100 ms -> emitted
        sim::advance(Duration::from_millis(50)).await;
        live.forward(
            &graph,
            &mut discovery,
            Some((writer, 3, vec![0, 1, 0, 0, 3])),
            None,
            &mut retained_bytes,
            None,
        )
        .unwrap();
        let _finished = live.track.finish().unwrap();
        while let Some(mut group) = ordered.next_group().await.unwrap() {
            while let Some(frame) = group.read_frame().await.unwrap() {
                received.push(frame.payload.to_vec());
            }
        }
        received
    });

    assert_eq!(received, vec![payload, vec![0, 1, 0, 0, 3]]);
}

#[tokio::test(flavor = "multi_thread")]
async fn a_dds_topic_departs_with_its_last_other_user() {
    let domain = crate::test_dds::claim_dds_domain();
    let config = domain.dds_config();
    let schemas = SchemaCatalog::new();
    let (graph, discovery) = open(Rmw::Dds, &config, &schemas, true).await.unwrap();
    let (peer, _) = open(Rmw::Dds, &config, &schemas, false).await.unwrap();
    let qos = remote_topic_qos(Some("volatile"), Some("reliable"), Some(8));
    let discovered = async |departed| {
        let wait = async {
            loop {
                let topics = graph
                    .discover(&discovery, &mut Vec::new(), &mut Vec::new())
                    .unwrap();
                if let Some(topic) = topics.into_iter().find(|t| t.departed == departed) {
                    return topic;
                }
                tokio::time::sleep(std::time::Duration::from_millis(20)).await;
            }
        };
        tokio::time::timeout(std::time::Duration::from_secs(5), wait)
            .await
            .unwrap_or_else(|_| panic!("no topic with departed={departed}"))
    };

    let writer = peer
        .publisher("/ephemeral", "geometry_msgs/msg/Twist", &qos)
        .unwrap();
    let topic = discovered(false).await;
    // The bridge reading a topic does not keep it in use. Another node does.
    let _bridge = graph.subscribe(&topic).unwrap();
    let reader = peer.subscribe(&topic).unwrap();
    drop(writer);
    discovered(false).await;
    drop(reader);
    assert_eq!(discovered(true).await.name, "/ephemeral");

    // Topics in use come first, so they win the last free slots.
    let _active = peer
        .publisher("/unfinished", "geometry_msgs/msg/Twist", &qos)
        .unwrap();
    discovered(false).await;
    let topics = graph
        .discover(&discovery, &mut Vec::new(), &mut Vec::new())
        .unwrap();
    let mut names: Vec<_> = topics.iter().map(|t| t.name.as_str()).collect();
    names.dedup(); // one entry for each node that describes it
    assert_eq!(names, ["/unfinished", "/ephemeral"]);
}
