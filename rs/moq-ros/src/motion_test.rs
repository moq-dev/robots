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
        leases: snapshot_producer(track),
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
    let claim = CommandMessage::from_relay_path(path, CommandKind::Claim, [])
        .unwrap()
        .with_grant_id(1);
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
    let release =
        CommandMessage::from_relay_path(".ros/cmd/rank-3/driver", CommandKind::Release, [])
            .unwrap()
            .with_grant_id(1);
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
    let Input::Lost = input(&mut relay, &mut rx).await.unwrap() else {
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
    let consumer = moq_tokio::origin::spawn().consume();
    let robot = motion.robot.clone();
    let lease = async {
        let ordered = subscribe_commands(&broadcast.consume()).await.unwrap();
        consume_command_track(ordered, &tx, path, &robot).await;
    };
    tokio::pin!(lease);
    assert!(lease.as_mut().now_or_never().is_none());
    let consume = consume_cmd_vel_track(&consumer, broadcast.consume(), &tx, path);
    tokio::pin!(consume);

    let zero = moq_ros_dds::zero_twist_payload();
    let mut moving = zero.clone();
    moving[4..12].copy_from_slice(&1.0f64.to_le_bytes());
    let frame = CmdVelFrame::new(
        motion.bridge.lease().lease_epoch,
        motion.bridge.lease().grant_id,
        moving.clone(),
    )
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
            motion.command(rx.try_recv().unwrap()).unwrap();
        } else {
            assert!(rx.is_empty());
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
                .unwrap()
                .with_grant_id(1);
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
    let (tx, mut rx) = tokio::sync::mpsc::channel(1);
    let (_hold, withdrawn) = tokio::sync::oneshot::channel();
    let task = tokio::spawn(consume_command_path(
        origin.consume(),
        path.into(),
        tx,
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
        let payload = CmdVelFrame::new(1, 1, moq_ros_dds::zero_twist_payload())
            .unwrap()
            .encode()
            .unwrap();
        velocity
            .write(moq_net::datagram::Datagram::new(
                moq_net::Timestamp::from_micros(epoch + 1).unwrap(),
                payload,
            ))
            .unwrap();
        assert_eq!(rx.recv().await.unwrap().unwrap().kind, CommandKind::Twist);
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
    let (hold, withdrawn) = tokio::sync::oneshot::channel();
    let task = tokio::spawn(consume_command_path(
        origin.consume(),
        path.into(),
        tx,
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
    let (tx, mut rx) = tokio::sync::mpsc::channel(1);
    let read = consume_cmd_vel_track(&consumer, broadcast, &tx, path);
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
    let frame = CmdVelFrame::new(1, 1, moq_ros_dds::zero_twist_payload())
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
    assert_eq!(rx.try_recv().unwrap().unwrap().kind, CommandKind::Twist);
}

#[tokio::test(flavor = "multi_thread")]
async fn same_operator_same_rank_race_rejects_loser_motion_and_release() {
    let domain = crate::test_dds::claim_dds_domain();
    let (mut motion, _graph, _route) = motion(domain.id()).await;
    let (mut reader, _node) = reader(domain.id(), &motion).await;
    let path = ".ros/cmd/rank-3/driver";
    let winner_claim = CommandMessage::from_relay_path(path, CommandKind::Claim, [])
        .unwrap()
        .with_expected_epoch(0)
        .with_grant_id(11);
    let loser_claim = CommandMessage::from_relay_path(path, CommandKind::Claim, [])
        .unwrap()
        .with_expected_epoch(0)
        .with_grant_id(12);
    assert!(motion.apply(&winner_claim).unwrap().accepted);
    assert!(!motion.apply(&loser_claim).unwrap().accepted);

    let echoed = motion.gate.snapshot();
    assert_eq!(echoed.lease_epoch, 1);
    assert_eq!(echoed.grant_id, 11);
    assert_eq!(echoed.owner, moq_ros_dds::operator_key("driver"));
    assert_eq!(echoed.rank, 3);

    // A spoofed CmdVelFrame carrying the loser's grant_id must be rejected at
    // admit_cmd_at and never publish to DDS /cmd_vel.
    let mut moving = moq_ros_dds::zero_twist_payload();
    moving[4..12].copy_from_slice(&0.5f64.to_le_bytes());
    let loser_wire = CmdVelFrame::new(1, 12, moving.clone())
        .unwrap()
        .encode()
        .unwrap();
    let loser_twist = CommandMessage::from_cmd_vel_frame(path, &loser_wire).unwrap();
    assert!(matches!(
        motion.apply(&loser_twist),
        Err(moq_ros_dds::BridgeError::Unauthorized)
    ));
    motion.command(Ok(loser_twist)).unwrap();

    // The loser's release must not end the winner's grant or emit a zero Twist.
    let loser_release = CommandMessage::from_relay_path(path, CommandKind::Release, [])
        .unwrap()
        .with_grant_id(12);
    let rejected_release = motion.apply(&loser_release).unwrap();
    assert!(!rejected_release.accepted && !rejected_release.emitted_zero_twist);
    assert_eq!(motion.gate.snapshot(), echoed);
    assert!(received(&mut reader).is_empty());

    // The winner's own CmdVelFrame carrying grant_id 11 IS admitted and reaches DDS.
    let winner_wire = CmdVelFrame::new(1, 11, moving.clone())
        .unwrap()
        .encode()
        .unwrap();
    let winner_twist = CommandMessage::from_cmd_vel_frame(path, &winner_wire).unwrap();
    motion.command(Ok(winner_twist)).unwrap();
    assert!(
        motion
            .writer
            .as_ref()
            .unwrap()
            .wait_for_ack(ACK_TIMEOUT)
            .await
    );
    assert_eq!(received(&mut reader), [moving]);

    // E-stop never requires a grant or a lease.
    let estop =
        CommandMessage::from_relay_path(".ros/cmd/bystander", CommandKind::Estop, []).unwrap();
    motion.command(Ok(estop)).unwrap();
    let stopped = motion.gate.snapshot();
    assert!(stopped.estop && stopped.owner == 0 && stopped.grant_id == 0);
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
