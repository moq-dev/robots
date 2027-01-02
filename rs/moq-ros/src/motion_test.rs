use super::*;
use std::{sync::atomic::Ordering, time::Duration};

const TWIST: &str = "geometry_msgs/msg/Twist";
type Reader = rustdds::no_key::DataReader<Vec<u8>, RawCdrAdapter>;

/// The motion control of a bridge in its own DDS domain, without a relay.
async fn motion(domain_id: u32) -> (Motion, graph::Graph, moq_net::origin::Route) {
    let config = DdsConfig {
        domain_id,
        localhost_only: true,
        ..Default::default()
    };
    let (graph, _) = graph::open(Rmw::Dds, &config, &SchemaCatalog::new(), false)
        .await
        .unwrap();
    let qos = remote_topic_qos(Some("volatile"), Some("reliable"), Some(32));
    let writer = graph.publisher("/cmd_vel", TWIST, &qos).unwrap();
    let route = moq_tokio::origin::spawn()
        .route(
            moq_ros_dds::ros_bridge::broadcast_path(b""),
            moq_net::origin::RouteOptions::hidden(),
        )
        .unwrap();
    let info = moq_net::track::Info::default().with_timescale(moq_net::Timescale::MICRO);
    let track = route.broadcast().create_track("lease", info).unwrap();
    let bridge = LiveCommandBridge::new(BridgeConfig::default());
    let robot = moq_net::Identity::random();
    let motion = Motion {
        gate: rpc::FenceGate::new(rpc_lease_snapshot(bridge.lease(), robot.as_str())),
        bridge,
        clock: moq_mux::Clock::new(),
        robot,
        leases: Some(snapshot_producer(track)),
        finished_leases: None,
        lease_clock: Default::default(),
        writer: Some(writer),
        unsent_stop: false,
    };
    (motion, graph, route)
}

/// A node that listens to `/cmd_vel`, matched with the writer. Dropping the participant would silence the reader.
async fn reader(domain_id: u32, motion: &Motion) -> (Reader, rustdds::DomainParticipant) {
    let node = moq_ros_dds::open_rtps_participant(&DdsConfig {
        domain_id,
        localhost_only: true,
        ..Default::default()
    })
    .unwrap();
    let qos = remote_topic_qos(None, Some("reliable"), Some(32));
    let ty = dds_type_name(TWIST).unwrap();
    let kind = rustdds::TopicKind::NoKey;
    let topic = node
        .create_topic("rt/cmd_vel".into(), ty, &qos, kind)
        .unwrap();
    let subscriber = node.create_subscriber(&qos).unwrap();
    let reader = subscriber
        .create_datareader_no_key(&topic, Some(qos))
        .unwrap();
    let publisher = motion.writer.as_ref().unwrap();
    publisher.matched().await;
    // DDS discovery is bidirectional. The publisher can see this reader
    // before the reader recognizes the writer's first volatile sample.
    {
        use futures_util::StreamExt;
        use rustdds::dds::statusevents::DataReaderStatus;
        let mut subscriptions = reader.as_async_status_stream();
        loop {
            if let DataReaderStatus::SubscriptionMatched {
                current, writer, ..
            } = subscriptions.next().await.unwrap()
                && current.count() > 0
                && Some(writer) == publisher.guid()
            {
                break;
            }
        }
    }
    (reader, node)
}

fn claim(motion: &mut Motion) {
    let path = ".ros/cmd/rank-3/driver";
    let claim = CommandMessage::from_relay_path(path, CommandKind::Claim, []).unwrap();
    assert!(motion.apply(&claim).unwrap().accepted);
}

/// Every sample that has arrived. `shutdown` waited for the acknowledgement, so none is still on its way.
fn received(reader: &mut Reader) -> Vec<Vec<u8>> {
    std::iter::from_fn(|| reader.take_next_sample().unwrap())
        .map(|sample| sample.into_value())
        .collect()
}

#[tokio::test(flavor = "multi_thread")]
async fn shutdown_stops_the_robot_and_cancels_its_actions() {
    let domain = crate::test_dds::claim_dds_domain();
    let (mut motion, _graph, route) = motion(domain.id()).await;
    let (mut reader, _node) = reader(domain.id(), &motion).await;
    claim(&mut motion);
    let lease = motion.gate.snapshot();
    let fence = rpc::CausalFence {
        expected_broadcast_identity: lease.broadcast_identity.clone(),
        expected_lease_epoch: lease.lease_epoch,
    };
    let (_, cancelled) = motion
        .gate
        .check_and_register_action("driver", Some(&fence))
        .unwrap();
    assert!(!cancelled.load(Ordering::Acquire));

    motion.shutdown().await;
    assert!(cancelled.load(Ordering::Acquire));
    assert!(motion.gate.check("driver", Some(&fence)).is_err());
    assert_eq!(received(&mut reader), [moq_ros_dds::zero_twist_payload()]);
    let mut leases = moq_json::snapshot::Consumer::<rpc::LeaseSnapshot>::new(
        route.broadcast().consume().track("lease").unwrap(),
        Default::default(),
    );
    let published = leases.next().await.unwrap().unwrap().value;
    assert_eq!(published, motion.gate.snapshot());
    assert!(published.estop && published.owner == 0);

    // Nothing is left to stop.
    motion.shutdown().await;
    assert!(received(&mut reader).is_empty());
}

#[tokio::test(flavor = "multi_thread")]
async fn an_unfenced_retained_clear_cannot_release_disconnect_estop() {
    let domain = crate::test_dds::claim_dds_domain();
    let (mut motion, _graph, _route) = motion(domain.id()).await;
    let (_reader, _node) = reader(domain.id(), &motion).await;
    claim(&mut motion);
    motion.shutdown().await;
    let mut clear =
        CommandMessage::from_relay_path(".ros/cmd/rank-3/driver", CommandKind::ClearEstop, [])
            .unwrap();
    motion.command(Ok(clear.clone())).unwrap();
    assert!(motion.bridge.lease().estop);
    clear.expected_lease_epoch = Some(motion.bridge.lease().lease_epoch);
    motion.command(Ok(clear)).unwrap();
    assert!(!motion.bridge.lease().estop);
}

#[tokio::test(flavor = "multi_thread")]
async fn shutdown_without_a_lease_writes_only_a_stop_that_failed() {
    let domain = crate::test_dds::claim_dds_domain();
    let (mut motion, _graph, _route) = motion(domain.id()).await;
    let (mut reader, _node) = reader(domain.id(), &motion).await;
    motion.shutdown().await;
    assert!(received(&mut reader).is_empty());

    // The lease was released, but the write of its zero Twist failed and ended the bridge.
    motion.unsent_stop = true;
    motion.shutdown().await;
    assert_eq!(received(&mut reader), [moq_ros_dds::zero_twist_payload()]);
    assert!(!motion.unsent_stop);
}

#[tokio::test(flavor = "multi_thread")]
async fn shutdown_does_not_wait_without_a_reader() {
    let domain = crate::test_dds::claim_dds_domain();
    let (mut motion, _graph, _route) = motion(domain.id()).await;
    claim(&mut motion);
    let writer = motion.writer.as_ref().unwrap();
    writer.write(moq_ros_dds::zero_twist_payload()).unwrap();
    // Without a reader, the acknowledgement is ready on the first poll.
    assert!(writer.wait_for_ack(Duration::ZERO).await);
    motion.shutdown().await;
    assert!(motion.bridge.lease().estop);
    // A robot without a Twist schema has no writer.
    motion.writer = None;
    claim_again(&mut motion);
    motion.shutdown().await;
    assert!(motion.bridge.lease().estop);
}

fn claim_again(motion: &mut Motion) {
    let mut clear =
        CommandMessage::from_relay_path(".ros/cmd/rank-3/driver", CommandKind::ClearEstop, [])
            .unwrap();
    clear.expected_lease_epoch = Some(motion.bridge.lease().lease_epoch);
    assert!(motion.apply(&clear).unwrap().accepted);
    claim(motion);
}

#[tokio::test]
async fn coalesced_reconnect_stops_before_a_queued_release() {
    use moq_tokio::connection::Phase;
    let clock = kio::clock::Manual::new().install(&tokio::runtime::Handle::current());
    let domain = crate::test_dds::claim_dds_domain();
    let (mut motion, _graph, _route) = motion(domain.id()).await;
    let (mut reader, _node) = reader(domain.id(), &motion).await;
    let mut listen = moq_tokio::listen::Config::default();
    listen.tcp.bind = Some("127.0.0.1:0".parse().unwrap());
    let mut server = listen
        .init(Default::default())
        .unwrap()
        .listen()
        .await
        .unwrap();
    let url: url::Url = format!("tcp://{}", server.tcp_local_addr().unwrap())
        .parse()
        .unwrap();
    let mut config = moq_tokio::connect::Config::default();
    config.backoff.initial = Some(Duration::ZERO.into());
    let connecting = config.init(Default::default()).unwrap().connect(url);
    let (connection, first) = tokio::join!(connecting, async {
        server.accept().await.unwrap().ok().await.unwrap()
    });
    let connection = connection.unwrap();
    let mut relay = relay::Relay::new(connection.monitor());
    claim(&mut motion);
    let before = motion.gate.snapshot();
    let fence = rpc::CausalFence::new(&before.broadcast_identity, before.lease_epoch).unwrap();
    let (_, cancelled) = motion
        .gate
        .check_and_register_action("driver", Some(&fence))
        .unwrap();
    let (tx, mut rx) = tokio::sync::mpsc::channel(1);
    let (_slots, mut vel_rx) = velocity_slots();
    let release =
        CommandMessage::from_relay_path(".ros/cmd/rank-3/driver", CommandKind::Release, [])
            .unwrap();
    tx.try_send(Ok(release)).unwrap();

    // A second observer waits for the real redial. Motion's cursor still
    // points at the first live session and no lease time has passed.
    let observer = connection.monitor();
    drop(first);
    let _second = server.accept().await.unwrap().ok().await.unwrap();
    let mut current = observer.state();
    while current.connects < 2 {
        current = observer.state_changed(current.revision).await.unwrap();
    }
    let Input::Lost = input(&mut relay, &motion, &mut rx, &mut vel_rx)
        .await
        .unwrap()
    else {
        panic!("release won the race with disconnect");
    };
    assert!(matches!(current.phase, Phase::Connected { .. }));
    assert_eq!(current.disconnects, 1);
    motion.relay_lost().await.unwrap();
    assert_eq!(clock.now(), kio::clock::Instant::ZERO);
    assert!(cancelled.load(Ordering::Acquire));
    let stopped = motion.gate.snapshot();
    assert!(stopped.estop && stopped.owner == 0);
    assert_eq!(stopped.estop_rank, 3);
    assert_eq!(stopped.lease_epoch, before.lease_epoch + 1);
    assert_eq!(stopped.broadcast_identity, before.broadcast_identity);
    motion.command(rx.try_recv().unwrap()).unwrap();
    assert_eq!(motion.gate.snapshot(), stopped);
    motion.shutdown().await;
    assert_eq!(received(&mut reader), [moq_ros_dds::zero_twist_payload()]);
}

#[tokio::test]
async fn late_datagrams_and_estop_write_without_a_timer_tick() {
    use futures_util::FutureExt;
    let domain = crate::test_dds::claim_dds_domain();
    let (mut motion, _graph, _route) = motion(domain.id()).await;
    let (mut reader, _node) = reader(domain.id(), &motion).await;
    claim(&mut motion);
    let path = ".ros/cmd/rank-3/driver";
    let broadcast = moq_net::broadcast::Info::new().produce();
    let (tx, mut rx) = tokio::sync::mpsc::channel(1);
    let (slots, vel_rx) = velocity_slots();
    let slot = slots.slot();
    let consumer = moq_tokio::origin::spawn().consume();
    let robot = motion.robot.clone();
    let lease = async {
        let ordered = subscribe_commands(&broadcast.consume()).await.unwrap();
        consume_command_track(ordered, &tx, path, &robot).await;
    };
    tokio::pin!(lease);
    assert!(lease.as_mut().now_or_never().is_none());
    let consume = consume_cmd_vel_track(&consumer, broadcast.consume(), &slot, path);
    tokio::pin!(consume);

    let zero = moq_ros_dds::zero_twist_payload();
    let mut moving = zero.clone();
    moving[4..12].copy_from_slice(&1.0f64.to_le_bytes());
    let frame = CmdVelFrame::new(motion.bridge.lease().lease_epoch, moving.clone())
        .unwrap()
        .encode()
        .unwrap();
    tokio::time::pause();
    let now = tokio::time::Instant::now();
    // First poll finds no track. A late track and its replacement both wake the
    // subscription, and a stale packet on the replacement must not move the robot.
    assert!(consume.as_mut().now_or_never().is_none());
    for timestamp in [2, 1] {
        let mut velocity = broadcast
            .create_datagrams(
                "cmd_vel",
                moq_net::datagram::Info::default().with_timescale(moq_net::Timescale::MICRO),
            )
            .unwrap();
        assert!(consume.as_mut().now_or_never().is_none());
        assert!(velocity.priority().is_some());
        velocity
            .write(moq_net::datagram::Datagram::new(
                moq_net::Timestamp::from_micros(timestamp).unwrap(),
                frame.clone(),
            ))
            .unwrap();
        assert!(consume.as_mut().now_or_never().is_none());
        if timestamp == 2 {
            motion.apply_twist(vel_rx.try_recv().unwrap()).unwrap();
        } else {
            assert!(vel_rx.is_empty());
        }
        velocity.finish();
        assert!(consume.as_mut().now_or_never().is_none());
    }
    let mut commands = broadcast
        .create_track(
            "lease",
            moq_net::track::Info::default().with_timescale(moq_net::Timescale::MICRO),
        )
        .unwrap();
    assert!(lease.as_mut().now_or_never().is_none());
    assert!(commands.demand().wanted());
    commands
        .write_frame(moq_net::frame::Frame::new(
            moq_net::Timestamp::from_micros(3).unwrap(),
            Bytes::from_static(br#"{"kind":"estop"}"#),
        ))
        .unwrap();
    assert!(lease.as_mut().now_or_never().is_none());
    motion.command(rx.try_recv().unwrap()).unwrap();
    assert!(motion.bridge.lease().estop);
    assert_eq!(tokio::time::Instant::now(), now);
    tokio::time::resume();
    assert!(
        motion
            .writer
            .as_ref()
            .unwrap()
            .wait_for_ack(ACK_TIMEOUT)
            .await
    );
    assert_eq!(received(&mut reader), [moving, zero]);
}

#[tokio::test]
async fn heartbeat_moves_the_exact_stop_deadline() {
    use futures_util::FutureExt;
    use kio::clock::sim;
    let domain = crate::test_dds::claim_dds_domain();
    let (mut motion, _graph, _route) = motion(domain.id()).await;
    let (mut reader, _node) = reader(domain.id(), &motion).await;
    sim::run(async {
        motion.clock = moq_mux::Clock::new();
        assert_eq!(motion.bridge.expires_at_ms(), None);
        assert!(motion.expired().now_or_never().is_none());
        claim(&mut motion);
        let ttl = motion.bridge.lease().ttl_ms;
        sim::advance(Duration::from_millis(ttl)).await;
        assert!(motion.expired().now_or_never().is_none());
        let beat =
            CommandMessage::from_relay_path(".ros/cmd/rank-3/driver", CommandKind::Heartbeat, [])
                .unwrap();
        assert!(motion.apply(&beat).unwrap().accepted);
        let renewed = kio::clock::now();
        motion.expired().await;
        assert_eq!(renewed.elapsed(), Duration::from_millis(ttl + 1));
        motion.expire().unwrap();
        assert!(motion.bridge.lease().estop);
        assert_eq!(motion.bridge.expires_at_ms(), None);
        assert!(motion.expired().now_or_never().is_none());
    });
    assert!(
        motion
            .writer
            .as_ref()
            .unwrap()
            .wait_for_ack(ACK_TIMEOUT)
            .await
    );
    assert_eq!(received(&mut reader), [moq_ros_dds::zero_twist_payload()]);
}

#[tokio::test(start_paused = true)]
async fn velocity_rejoins_unchanged_listings_across_source_handovers() {
    let origin = moq_tokio::origin::spawn();
    let path = ".ros/cmd/rank-3/driver";
    let identity = moq_net::Identity::random();
    let source = |epoch| {
        let route = origin
            .route(
                path,
                moq_net::origin::RouteOptions::hidden().with_identity(identity.clone(), epoch),
            )
            .unwrap();
        let velocity = route
            .broadcast()
            .create_datagrams(
                "cmd_vel",
                moq_net::datagram::Info::default().with_timescale(moq_net::Timescale::MICRO),
            )
            .unwrap();
        route.announce().unwrap();
        (route, velocity)
    };
    let (mut route, mut velocity) = source(0);
    let (tx, _rx) = tokio::sync::mpsc::channel(1);
    let (slots, mut vel_rx) = velocity_slots();
    let (_hold, withdrawn) = tokio::sync::oneshot::channel();
    let task = tokio::spawn(consume_command_path(
        origin.consume(),
        path.into(),
        tx,
        slots.slot(),
        moq_net::Identity::random(),
        withdrawn,
    ));
    for epoch in 0..3 {
        if epoch > 0 {
            let next = source(epoch);
            route.withdraw();
            velocity.finish();
            (route, velocity) = next;
        }
        while velocity.priority().is_none() {
            velocity.priority_changed().await;
        }
        let payload = CmdVelFrame::new(1, moq_ros_dds::zero_twist_payload())
            .unwrap()
            .encode()
            .unwrap();
        velocity
            .write(moq_net::datagram::Datagram::new(
                moq_net::Timestamp::from_micros(epoch + 1).unwrap(),
                payload,
            ))
            .unwrap();
        assert_eq!(
            vel_rx.recv().await.unwrap().unwrap().kind,
            CommandKind::Twist
        );
    }
    task.abort();
}

#[tokio::test(start_paused = true)]
async fn final_estop_drains_after_withdrawal() {
    let origin = moq_tokio::origin::spawn();
    let path = ".ros/cmd/rank-3/driver";
    let route = origin.route(path, Default::default()).unwrap();
    let mut lease = route
        .broadcast()
        .create_track(
            "lease",
            moq_net::track::Info::default().with_timescale(moq_net::Timescale::MICRO),
        )
        .unwrap();
    let mut velocity = route
        .broadcast()
        .create_datagrams(
            "cmd_vel",
            moq_net::datagram::Info::default().with_timescale(moq_net::Timescale::MICRO),
        )
        .unwrap();
    let (tx, mut rx) = tokio::sync::mpsc::channel(1);
    let (slots, _vel_rx) = velocity_slots();
    let (hold, withdrawn) = tokio::sync::oneshot::channel();
    let task = tokio::spawn(consume_command_path(
        origin.consume(),
        path.into(),
        tx,
        slots.slot(),
        moq_net::Identity::random(),
        withdrawn,
    ));
    let mut demand = lease.demand();
    while !demand.wanted_changed().await.unwrap() {}
    lease
        .write_frame(moq_net::frame::Frame::new(
            moq_net::Timestamp::from_micros(0).unwrap(),
            Bytes::from_static(br#"{"kind":"claim","grant_id":1}"#),
        ))
        .unwrap();
    assert_eq!(rx.recv().await.unwrap().unwrap().kind, CommandKind::Claim);
    while velocity.priority_changed().await.is_none() {}
    route.withdraw();
    drop(hold);
    // The route task has handled withdrawal once it drops velocity.
    assert_eq!(velocity.priority_changed().await, None);
    lease
        .write_frame(moq_net::frame::Frame::new(
            moq_net::Timestamp::from_micros(1).unwrap(),
            Bytes::from_static(br#"{"kind":"estop"}"#),
        ))
        .unwrap();
    let _finished = lease.finish().unwrap();
    assert_eq!(rx.recv().await.unwrap().unwrap().kind, CommandKind::Estop);
    task.await.unwrap();
}

#[tokio::test(start_paused = true)]
async fn relay_route_update_wakes_unlisted_velocity_after_unroutable() {
    use futures_util::FutureExt;
    let origin = moq_tokio::origin::spawn();
    let path = ".ros/cmd/rank-3/driver";
    let route = origin
        .route(path, moq_net::origin::RouteOptions::default().with_cost(1))
        .unwrap();
    let mut requests = route.broadcast().requests().datagrams();
    let consumer = origin.consume();
    let broadcast = consumer.request(path, None).await.unwrap();
    let (slots, vel_rx) = velocity_slots();
    let slot = slots.slot();
    let read = consume_cmd_vel_track(&consumer, broadcast, &slot, path);
    tokio::pin!(read);
    // Reject both the original request and the current route's answer.
    // No listing change follows. The next lookup needs a new route event.
    for _ in 0..2 {
        let request = tokio::select! {
            _ = &mut read => panic!("velocity reader ended"),
            request = requests.requested() => request.unwrap(),
        };
        request.reject(moq_net::Error::Stream(moq_net::StreamError::Unroutable));
    }
    assert!(read.as_mut().now_or_never().is_none());
    assert!(requests.requested().now_or_never().is_none());
    route.set_cost(2).unwrap();
    let request = tokio::select! {
        _ = &mut read => panic!("velocity reader ended"),
        request = requests.requested() => request.unwrap(),
    };
    let mut velocity = request
        .accept(moq_net::datagram::Info::default().with_timescale(moq_net::Timescale::MICRO));
    let frame = CmdVelFrame::new(1, moq_ros_dds::zero_twist_payload())
        .unwrap()
        .encode()
        .unwrap();
    velocity
        .write(moq_net::datagram::Datagram::new(
            moq_net::Timestamp::from_micros(1).unwrap(),
            frame,
        ))
        .unwrap();
    assert!(read.as_mut().now_or_never().is_none());
    assert_eq!(vel_rx.try_recv().unwrap().unwrap().kind, CommandKind::Twist);
}

fn twist_schemas() -> SchemaCatalog {
    let mut schemas = SchemaCatalog::new();
    schemas
        .insert_msg(
            TWIST,
            "float64 lx\nfloat64 ly\nfloat64 lz\nfloat64 ax\nfloat64 ay\nfloat64 az\n",
        )
        .unwrap();
    schemas
        .insert_msg("std_msgs/msg/String", "string data\n")
        .unwrap();
    schemas
}

#[tokio::test(flavor = "multi_thread")]
async fn zenoh_shutdown_delivers_zero_twist_and_flushes_session() {
    let router = zenoh::open(
        zenoh::Config::from_json5(
            r#"{mode:"router",listen:{endpoints:["tcp/127.0.0.1:0"]},
            scouting:{multicast:{enabled:false},gossip:{enabled:false}}}"#,
        )
        .unwrap(),
    )
    .await
    .unwrap();
    let locator = router.info().locators().await[0].to_string();
    let port = locator.rsplit(':').next().unwrap().parse().unwrap();
    let schemas = twist_schemas();
    let hash = schemas.get(TWIST).unwrap().type_hash.clone();
    let graph: graph::Graph = Arc::new(
        moq_ros_zenoh::Graph::open(0, &schemas, port, false)
            .await
            .unwrap()
            .unwrap(),
    );
    let qos = remote_topic_qos(Some("volatile"), Some("reliable"), Some(32));
    let writer = graph.motion_publisher("/cmd_vel", TWIST, &qos).unwrap();
    let sub = router
        .declare_subscriber(format!("0/cmd_vel/geometry_msgs::msg::dds_::Twist_/{hash}"))
        .await
        .unwrap();
    writer.matched().await;

    let route = moq_tokio::origin::spawn()
        .route(
            moq_ros_dds::ros_bridge::broadcast_path(b""),
            moq_net::origin::RouteOptions::hidden(),
        )
        .unwrap();
    let info = moq_net::track::Info::default().with_timescale(moq_net::Timescale::MICRO);
    let track = route.broadcast().create_track("lease", info).unwrap();
    let bridge = LiveCommandBridge::new(BridgeConfig::default());
    let robot = moq_net::Identity::random();
    let mut motion = Motion {
        gate: rpc::FenceGate::new(rpc_lease_snapshot(bridge.lease(), robot.as_str())),
        bridge,
        clock: moq_mux::Clock::new(),
        robot,
        leases: Some(snapshot_producer(track)),
        finished_leases: None,
        lease_clock: Default::default(),
        writer: Some(writer),
        unsent_stop: false,
    };
    claim(&mut motion);
    let zero = moq_ros_dds::zero_twist_payload();
    let mut moving = zero.clone();
    moving[4..12].copy_from_slice(&1.5f64.to_le_bytes());
    let mut cmd =
        CommandMessage::from_relay_path(".ros/cmd/rank-3/driver", CommandKind::Twist, moving)
            .unwrap();
    cmd.expected_lease_epoch = Some(motion.bridge.lease().lease_epoch);
    motion.apply_twist(Ok(cmd)).unwrap();

    motion.shutdown().await;
    graph.close().await;

    let mut saw_zero = false;
    for _ in 0..2 {
        let sample = tokio::time::timeout(Duration::from_secs(2), sub.recv_async())
            .await
            .unwrap()
            .unwrap();
        if sample.payload().to_bytes().as_ref() == zero.as_slice() {
            saw_zero = true;
            break;
        }
    }
    assert!(
        saw_zero,
        "Zenoh /cmd_vel subscriber never received shutdown zero Twist"
    );

    let mut leases = moq_json::snapshot::Consumer::<rpc::LeaseSnapshot>::new(
        route.broadcast().consume().track("lease").unwrap(),
        Default::default(),
    );
    let published = leases.next().await.unwrap().unwrap().value;
    assert!(published.estop && published.owner == 0);
    // Track was finished cleanly on shutdown.
    assert!(leases.next().await.unwrap().is_none());
}

#[tokio::test(flavor = "multi_thread")]
async fn stalled_zenoh_link_does_not_block_estop_lease_or_rpc_fence_and_delivers_zero_twist() {
    use tokio::net::{TcpSocket, TcpStream};

    let router = zenoh::open(
        zenoh::Config::from_json5(
            r#"{mode:"router",listen:{endpoints:["tcp/127.0.0.1:0"]},
            scouting:{multicast:{enabled:false},gossip:{enabled:false}}}"#,
        )
        .unwrap(),
    )
    .await
    .unwrap();
    let locator = router.info().locators().await[0].to_string();
    let schemas = twist_schemas();
    let twist_hash = schemas.get(TWIST).unwrap().type_hash.clone();
    let str_hash = schemas
        .get("std_msgs/msg/String")
        .unwrap()
        .type_hash
        .clone();
    let cmd_sub = router
        .declare_subscriber(format!(
            "0/cmd_vel/geometry_msgs::msg::dds_::Twist_/{twist_hash}"
        ))
        .await
        .unwrap();
    let _bulk_sub = router
        .declare_subscriber(format!("0/bulk/std_msgs::msg::dds_::String_/{str_hash}"))
        .await
        .unwrap();

    // Local TCP proxy that pauses reads to deterministically stall the Zenoh link without
    // losing any in-flight TCP bytes, then resumes so the queued stop flushes to `/cmd_vel`.
    let socket = TcpSocket::new_v4().unwrap();
    socket.set_recv_buffer_size(u16::MAX.into()).unwrap();
    socket.bind(([127, 0, 0, 1], 0).into()).unwrap();
    let proxy = socket.listen(1).unwrap();
    let port = proxy.local_addr().unwrap().port();
    let (pause_tx, pause_rx) = tokio::sync::watch::channel(false);
    let forward = tokio::spawn(async move {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        let (client, _) = proxy.accept().await.unwrap();
        let peer = TcpStream::connect(locator.strip_prefix("tcp/").unwrap())
            .await
            .unwrap();
        let (mut cr, mut cw) = client.into_split();
        let (mut pr, mut pw) = peer.into_split();
        let mut p1 = pause_rx.clone();
        let c2p = async move {
            let mut buf = [0u8; 8192];
            loop {
                let _ = p1.wait_for(|&paused| !paused).await;
                let n = tokio::select! {
                    biased;
                    _ = p1.wait_for(|&paused| paused) => continue,
                    res = cr.read(&mut buf) => match res {
                        Ok(0) | Err(_) => break,
                        Ok(n) => n,
                    },
                };
                if pw.write_all(&buf[..n]).await.is_err() {
                    break;
                }
            }
        };
        let mut p2 = pause_rx;
        let p2c = async move {
            let mut buf = [0u8; 8192];
            loop {
                let _ = p2.wait_for(|&paused| !paused).await;
                let n = tokio::select! {
                    biased;
                    _ = p2.wait_for(|&paused| paused) => continue,
                    res = pr.read(&mut buf) => match res {
                        Ok(0) | Err(_) => break,
                        Ok(n) => n,
                    },
                };
                if cw.write_all(&buf[..n]).await.is_err() {
                    break;
                }
            }
        };
        tokio::join!(c2p, p2c);
    });

    let zgraph = tokio::time::timeout(
        Duration::from_secs(5),
        moq_ros_zenoh::Graph::open(0, &schemas, port, false),
    )
    .await
    .unwrap()
    .unwrap()
    .unwrap();
    let bulk = zgraph
        .publisher("/bulk", "std_msgs/msg/String", Default::default())
        .unwrap();
    bulk.wait_matched().await.unwrap();
    let graph: graph::Graph = Arc::new(zgraph);
    let qos = remote_topic_qos(Some("volatile"), Some("reliable"), Some(32));
    let writer = graph.motion_publisher("/cmd_vel", TWIST, &qos).unwrap();
    writer.matched().await;

    let route = moq_tokio::origin::spawn()
        .route(
            moq_ros_dds::ros_bridge::broadcast_path(b""),
            moq_net::origin::RouteOptions::hidden(),
        )
        .unwrap();
    let info = moq_net::track::Info::default().with_timescale(moq_net::Timescale::MICRO);
    let track = route.broadcast().create_track("lease", info).unwrap();
    let bridge = LiveCommandBridge::new(BridgeConfig::default());
    let robot = moq_net::Identity::random();
    let mut motion = Motion {
        gate: rpc::FenceGate::new(rpc_lease_snapshot(bridge.lease(), robot.as_str())),
        bridge,
        clock: moq_mux::Clock::new(),
        robot,
        leases: Some(snapshot_producer(track)),
        finished_leases: None,
        lease_clock: Default::default(),
        writer: Some(writer),
        unsent_stop: false,
    };
    claim(&mut motion);
    let before = motion.gate.snapshot();
    let fence = rpc::CausalFence::new(&before.broadcast_identity, before.lease_epoch).unwrap();

    // Stall the TCP link and fill the socket + transport buffers with bulk traffic and moving Twists.
    pause_tx.send(true).unwrap();
    bulk.write(vec![0; moq_ros_dds::dds::MAX_RAW_CDR_BYTES])
        .unwrap();
    let zero = moq_ros_dds::zero_twist_payload();
    let mut moving = zero.clone();
    moving[4..12].copy_from_slice(&3.0f64.to_le_bytes());
    for _ in 0..8 {
        let mut cmd = CommandMessage::from_relay_path(
            ".ros/cmd/rank-3/driver",
            CommandKind::Twist,
            moving.clone(),
        )
        .unwrap();
        cmd.expected_lease_epoch = Some(before.lease_epoch);
        motion.apply_twist(Ok(cmd)).unwrap();
    }

    // Trigger E-stop while the Zenoh link is stalled: bridge event loop must NOT block.
    let estop =
        CommandMessage::from_relay_path(".ros/cmd/rank-3/driver", CommandKind::Estop, []).unwrap();
    let started = std::time::Instant::now();
    motion.command(Ok(estop)).unwrap();
    assert!(
        started.elapsed() < Duration::from_millis(200),
        "E-stop blocked bridge event loop for {:?}",
        started.elapsed()
    );
    // RPC fence and MoQ lease snapshot must reflect E-stop immediately despite the stalled link.
    assert_eq!(
        motion.gate.check("driver", Some(&fence)).unwrap_err().code,
        rpc::RpcStatusCode::EstopActive
    );
    let mut leases = moq_json::snapshot::Consumer::<rpc::LeaseSnapshot>::new(
        route.broadcast().consume().track("lease").unwrap(),
        Default::default(),
    );
    let snap = tokio::time::timeout(Duration::from_secs(1), leases.next())
        .await
        .unwrap()
        .unwrap()
        .unwrap()
        .value;
    assert!(snap.estop);

    // Unstall the link: the dedicated motion-writer thread must deliver the zero Twist.
    pause_tx.send(false).unwrap();
    assert!(
        motion
            .writer
            .as_ref()
            .unwrap()
            .wait_for_ack(Duration::from_secs(5))
            .await
    );
    let mut saw_zero = false;
    let deadline = tokio::time::Instant::now() + Duration::from_secs(5);
    while tokio::time::Instant::now() < deadline {
        let sample = tokio::time::timeout_at(deadline, cmd_sub.recv_async())
            .await
            .unwrap()
            .unwrap();
        if sample.payload().to_bytes().as_ref() == zero.as_slice() {
            saw_zero = true;
            break;
        }
    }
    assert!(
        saw_zero,
        "local /cmd_vel subscriber never received zero Twist after link unstalled"
    );
    graph.close().await;
    forward.abort();
}

#[tokio::test(flavor = "multi_thread")]
async fn two_operator_flood_isolates_lease_holder_twists_and_never_delays_estop() {
    let domain = crate::test_dds::claim_dds_domain();
    let (mut motion, _graph, _route) = motion(domain.id()).await;
    let (mut reader, _node) = reader(domain.id(), &motion).await;
    claim(&mut motion);
    let epoch = motion.bridge.lease().lease_epoch;

    let (control_tx, mut control_rx) = tokio::sync::mpsc::channel(64);
    let (slots, mut vel_rx) = velocity_slots();
    let driver_slot = slots.slot();
    let flooder_slot = slots.slot();

    let mut driver_twist = moq_ros_dds::zero_twist_payload();
    driver_twist[4..12].copy_from_slice(&0.75f64.to_le_bytes());
    let mut flooder_twist = moq_ros_dds::zero_twist_payload();
    flooder_twist[4..12].copy_from_slice(&9.0f64.to_le_bytes());

    // Unleased flooder spams 200 Twists around the lease holder's Twist.
    for _ in 0..100 {
        let mut bad = CommandMessage::from_relay_path(
            ".ros/cmd/rank-1/flooder",
            CommandKind::Twist,
            flooder_twist.clone(),
        )
        .unwrap();
        bad.expected_lease_epoch = Some(epoch);
        assert!(flooder_slot.send(Ok(bad)));
    }
    let mut good = CommandMessage::from_relay_path(
        ".ros/cmd/rank-3/driver",
        CommandKind::Twist,
        driver_twist.clone(),
    )
    .unwrap();
    good.expected_lease_epoch = Some(epoch);
    assert!(driver_slot.send(Ok(good)));
    for _ in 0..100 {
        let mut bad = CommandMessage::from_relay_path(
            ".ros/cmd/rank-1/flooder",
            CommandKind::Twist,
            flooder_twist.clone(),
        )
        .unwrap();
        bad.expected_lease_epoch = Some(epoch);
        assert!(flooder_slot.send(Ok(bad)));
    }

    // Drain both per-path slots: flooder must never overwrite driver's Twist.
    while let Some(cmd) = vel_rx.try_recv() {
        motion.apply_twist(cmd).unwrap();
    }
    assert!(
        motion
            .writer
            .as_ref()
            .unwrap()
            .wait_for_ack(ACK_TIMEOUT)
            .await
    );
    assert_eq!(received(&mut reader), [driver_twist]);

    // Now flood velocity again AND enqueue an E-stop on the reliable control channel.
    // `motion::input` must ALWAYS pick the reliable E-stop ahead of velocity traffic.
    let mut listen = moq_tokio::listen::Config::default();
    listen.tcp.bind = Some("127.0.0.1:0".parse().unwrap());
    let mut server = listen
        .init(Default::default())
        .unwrap()
        .listen()
        .await
        .unwrap();
    let url: url::Url = format!("tcp://{}", server.tcp_local_addr().unwrap())
        .parse()
        .unwrap();
    let connecting = moq_tokio::connect::Config::default()
        .init(Default::default())
        .unwrap()
        .connect(url);
    let (connection, _peer) = tokio::join!(connecting, async {
        server.accept().await.unwrap().ok().await.unwrap()
    });
    let connection = connection.unwrap();
    let mut relay = relay::Relay::new(connection.monitor());

    for _ in 0..100 {
        let mut bad = CommandMessage::from_relay_path(
            ".ros/cmd/rank-1/flooder",
            CommandKind::Twist,
            flooder_twist.clone(),
        )
        .unwrap();
        bad.expected_lease_epoch = Some(epoch);
        assert!(flooder_slot.send(Ok(bad)));
    }
    let estop =
        CommandMessage::from_relay_path(".ros/cmd/rank-3/driver", CommandKind::Estop, []).unwrap();
    control_tx.try_send(Ok(estop)).unwrap();
    let Input::Control(cmd) = input(&mut relay, &motion, &mut control_rx, &mut vel_rx)
        .await
        .unwrap()
    else {
        panic!("velocity flood delayed reliable E-stop control input");
    };
    motion.command(cmd).unwrap();
    assert!(motion.bridge.lease().estop);
}

#[tokio::test(flavor = "multi_thread")]
async fn apply_twist_does_not_publish_unchanged_lease_or_lock_fence_gate() {
    use futures_util::FutureExt;
    let domain = crate::test_dds::claim_dds_domain();
    let (mut motion, _graph, route) = motion(domain.id()).await;
    let (mut reader, _node) = reader(domain.id(), &motion).await;
    claim(&mut motion);
    motion.publish().unwrap();

    let mut leases = moq_json::snapshot::Consumer::<rpc::LeaseSnapshot>::new(
        route.broadcast().consume().track("lease").unwrap(),
        Default::default(),
    );
    let initial = leases.next().await.unwrap().unwrap().value;
    assert_ne!(initial.owner, 0);

    let mut moving = moq_ros_dds::zero_twist_payload();
    moving[4..12].copy_from_slice(&0.5f64.to_le_bytes());
    let mut cmd = CommandMessage::from_relay_path(
        ".ros/cmd/rank-3/driver",
        CommandKind::Twist,
        moving.clone(),
    )
    .unwrap();
    cmd.expected_lease_epoch = Some(initial.lease_epoch);
    // `apply_twist` takes `&self` (cannot touch `leases` or `gate`).
    motion.apply_twist(Ok(cmd)).unwrap();
    assert!(
        motion
            .writer
            .as_ref()
            .unwrap()
            .wait_for_ack(ACK_TIMEOUT)
            .await
    );
    assert_eq!(received(&mut reader), [moving]);
    assert!(
        leases.next().now_or_never().is_none(),
        "apply_twist must not publish unchanged ros/lease snapshots"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn shutdown_publishes_lease_and_finishes_track_after_unsent_stop() {
    let domain = crate::test_dds::claim_dds_domain();
    let (mut motion, _graph, route) = motion(domain.id()).await;
    let (mut reader, _node) = reader(domain.id(), &motion).await;
    // Simulate a prior failed stop after the lease was already cleared (`owner == 0`).
    assert_eq!(motion.bridge.lease().owner, 0);
    motion.unsent_stop = true;
    motion.shutdown().await;
    assert!(!motion.unsent_stop);
    assert_eq!(received(&mut reader), [moq_ros_dds::zero_twist_payload()]);

    let mut leases = moq_json::snapshot::Consumer::<rpc::LeaseSnapshot>::new(
        route.broadcast().consume().track("lease").unwrap(),
        Default::default(),
    );
    let published = leases
        .next()
        .await
        .unwrap()
        .expect("shutdown with unsent_stop must publish lease snapshot")
        .value;
    assert_eq!(published, motion.gate.snapshot());
    // Track must be finished cleanly so connection.drain can complete.
    assert!(leases.next().await.unwrap().is_none());
}

#[tokio::test(flavor = "multi_thread")]
async fn owner_zero_shutdown_blocks_rpc_fences_and_action_registration() {
    let domain = crate::test_dds::claim_dds_domain();
    let (mut motion, _graph, _route) = motion(domain.id()).await;
    let snapshot = motion.gate.snapshot();
    assert_eq!(snapshot.owner, 0);
    assert!(!snapshot.estop);
    let fence = rpc::CausalFence::new(&snapshot.broadcast_identity, snapshot.lease_epoch).unwrap();

    // Before shutdown, owner == 0 admits RPCs and action registrations.
    assert!(motion.gate.check("pilot", Some(&fence)).is_ok());
    let (action_id, cancelled) = motion
        .gate
        .check_and_register_action("pilot", Some(&fence))
        .unwrap();
    assert!(!cancelled.load(Ordering::Acquire));

    motion.shutdown().await;

    // Even though owner == 0 and estop remains false, shutdown trips `closed` fail-closed.
    assert!(cancelled.load(Ordering::Acquire));
    assert_eq!(
        motion.gate.check("pilot", Some(&fence)).unwrap_err().code,
        rpc::RpcStatusCode::Cancelled
    );
    assert_eq!(
        motion
            .gate
            .dispatch("pilot", &fence, || ())
            .unwrap_err()
            .code,
        rpc::RpcStatusCode::Cancelled
    );
    assert_eq!(
        motion
            .gate
            .check_and_register_action("pilot", Some(&fence))
            .unwrap_err()
            .code,
        rpc::RpcStatusCode::Cancelled
    );
    motion.gate.finish_action(action_id);
}

#[tokio::test(start_paused = true)]
async fn withdrawn_command_path_bounds_drain_when_peer_never_finishes() {
    let origin = moq_tokio::origin::spawn();
    let path = ".ros/cmd/rank-3/driver";
    let route = origin.route(path, Default::default()).unwrap();
    let lease = route
        .broadcast()
        .create_track(
            "lease",
            moq_net::track::Info::default().with_timescale(moq_net::Timescale::MICRO),
        )
        .unwrap();
    let (tx, _rx) = tokio::sync::mpsc::channel(1);
    let (slots, _vel_rx) = velocity_slots();
    let (hold, withdrawn) = tokio::sync::oneshot::channel();
    let task = tokio::spawn(consume_command_path(
        origin.consume(),
        path.into(),
        tx,
        slots.slot(),
        moq_net::Identity::random(),
        withdrawn,
    ));
    let mut demand = lease.demand();
    while !demand.wanted_changed().await.unwrap() {}
    // Withdraw without finishing `lease` (simulating a dead client that never sends FIN).
    route.withdraw();
    drop(hold);
    let started = tokio::time::Instant::now();
    tokio::time::timeout(COMMAND_DRAIN_TIMEOUT + Duration::from_secs(1), task)
        .await
        .expect("withdrawn route leaked past COMMAND_DRAIN_TIMEOUT")
        .unwrap();
    assert!(started.elapsed() >= COMMAND_DRAIN_TIMEOUT);
    drop(lease);
}

#[tokio::test(start_paused = true)]
async fn same_identity_handover_refreshes_tracks_for_late_cmd_vel() {
    let origin = moq_tokio::origin::spawn();
    let path = ".ros/cmd/rank-3/driver";
    let identity = moq_net::Identity::random();
    let first = origin
        .route(
            path,
            moq_net::origin::RouteOptions::hidden().with_identity(identity.clone(), 0),
        )
        .unwrap();
    first.announce().unwrap();

    let (slots, mut vel_rx) = velocity_slots();
    let slot = slots.slot();
    let consumer = origin.consume();
    let broadcast = consumer
        .request(path, Some(identity.clone()))
        .await
        .unwrap();
    let task = tokio::spawn(async move {
        consume_cmd_vel_track(&consumer, broadcast, &slot, path).await;
    });
    for _ in 0..8 {
        tokio::task::yield_now().await;
    }
    let mut v0 = first
        .broadcast()
        .create_datagrams(
            "cmd_vel",
            moq_net::datagram::Info::default().with_timescale(moq_net::Timescale::MICRO),
        )
        .unwrap();

    while v0.priority().is_none() {
        v0.priority_changed().await;
    }
    let payload = CmdVelFrame::new(1, moq_ros_dds::zero_twist_payload())
        .unwrap()
        .encode()
        .unwrap();
    v0.write(moq_net::datagram::Datagram::new(
        moq_net::Timestamp::from_micros(1).unwrap(),
        payload.clone(),
    ))
    .unwrap();
    assert_eq!(
        vel_rx.recv().await.unwrap().unwrap().kind,
        CommandKind::Twist
    );

    // Hand over to epoch 1 with the SAME identity, BEFORE creating `cmd_vel` on epoch 1.
    // Drop the old epoch route so stale `tracks` from epoch 0 would immediately close and
    // terminate `consume_cmd_vel_track` unless `tracks` is refreshed to epoch 1.
    let second = origin
        .route(
            path,
            moq_net::origin::RouteOptions::hidden().with_identity(identity, 1),
        )
        .unwrap();
    second.announce().unwrap();
    first.withdraw();
    v0.finish();
    drop(first);
    // Let consume_cmd_vel_track resolve epoch 1 and block in `track_added` waiting for `cmd_vel`.
    for _ in 0..8 {
        tokio::task::yield_now().await;
    }
    let mut v1 = second
        .broadcast()
        .create_datagrams(
            "cmd_vel",
            moq_net::datagram::Info::default().with_timescale(moq_net::Timescale::MICRO),
        )
        .unwrap();
    tokio::time::timeout(Duration::from_secs(2), async {
        while v1.priority().is_none() {
            v1.priority_changed().await;
        }
    })
    .await
    .expect("refreshed tracks listener did not observe late cmd_vel on epoch 1");
    v1.write(moq_net::datagram::Datagram::new(
        moq_net::Timestamp::from_micros(2).unwrap(),
        payload,
    ))
    .unwrap();
    assert_eq!(
        tokio::time::timeout(Duration::from_secs(2), vel_rx.recv())
            .await
            .unwrap()
            .unwrap()
            .unwrap()
            .kind,
        CommandKind::Twist
    );
    task.abort();
}
