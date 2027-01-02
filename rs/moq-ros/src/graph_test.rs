use super::*;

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
async fn demand_and_the_first_queued_write_flow_without_discovery() {
    use futures_util::{FutureExt, StreamExt, stream::FuturesUnordered};
    let config = DdsConfig {
        domain_id: 115,
        localhost_only: true,
        ..Default::default()
    };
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
        ringed: false,
        topic: Topic {
            name: name.into(),
            ty: ty.into(),
            qos: qos.clone(),
            retained_limit: 1,
            input_only: false,
        },
        track,
        reader: None,
        timestamp: Default::default(),
        catalog_index: 0,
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
            &mut catalog,
        )
        .unwrap();
    };
    let (mut live, event) = topics.next().await.unwrap().unwrap();
    forward(&mut live, event);
    assert!(live.reader.is_none());
    topics.push(live.ready());
    assert!(topics.next().now_or_never().is_none());

    let payload = moq_ros_dds::zero_twist_payload();
    let deadline =
        tokio::time::Instant::now() + std::time::Duration::from_millis(MAX_PENDING_PUBLISH_AGE_MS);
    let mut writers = BTreeMap::from([(
        name.into(),
        PublishWriter {
            type_name: ty.into(),
            type_hash: String::new(),
            writer: peer.publisher(name, ty, &qos).unwrap(),
            matched_readers: 0,
            pending: VecDeque::from([(deadline, payload.clone())]),
        },
    )]);
    assert!(
        PublishWriter::flush_one(&mut writers)
            .now_or_never()
            .is_none()
    );
    let sub = consumer.subscribe(None).await.unwrap();
    // The demand wake alone must open the reader, even if no data has arrived.
    let (mut live, event) = topics.next().now_or_never().unwrap().unwrap().unwrap();
    forward(&mut live, event);
    assert!(live.reader.is_some());
    topics.push(live.ready());
    assert!(topics.next().now_or_never().is_none());

    // Only DDS discovery itself runs. The bridge has no discovery ticks here.
    PublishWriter::flush_one(&mut writers).await;
    let (mut live, sample) = topics.next().await.unwrap().unwrap();
    assert!(sample.is_some());
    forward(&mut live, sample);
    let mut ordered = sub.ordered();
    let mut group = ordered.next_group().await.unwrap().unwrap();
    assert_eq!(group.read_frame().await.unwrap().unwrap().payload, payload);
    drop(group);
    // Lose the last viewer between ready and forward, then regain one
    // before polling the watch again. No demand edge will be delivered.
    writers[name].writer.write(payload.clone()).unwrap();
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
        &mut catalog,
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
    let deadline =
        tokio::time::Instant::now() + std::time::Duration::from_millis(MAX_PENDING_PUBLISH_AGE_MS);
    let mut writers = BTreeMap::from([(
        "/input".into(),
        PublishWriter {
            type_name: ty.into(),
            type_hash: hash.clone(),
            writer: LocalGraph::publisher(&graph, "/input", ty, &qos).unwrap(),
            matched_readers: 0,
            pending: VecDeque::from([(deadline, payload.clone())]),
        },
    )]);
    let flush = PublishWriter::flush_one(&mut writers);
    tokio::pin!(flush);
    assert!(flush.as_mut().now_or_never().is_none());
    let sub = router
        .declare_subscriber(format!("0/input/{wire}/{hash}"))
        .await
        .unwrap();
    flush.await;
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
