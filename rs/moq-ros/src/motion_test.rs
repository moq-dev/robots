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
    motion.writer.as_ref().unwrap().matched().await;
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
    let (mut motion, _graph, route) = motion(110).await;
    let (mut reader, _node) = reader(110, &motion).await;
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
async fn shutdown_without_a_lease_writes_only_a_stop_that_failed() {
    let (mut motion, _graph, _route) = motion(111).await;
    let (mut reader, _node) = reader(111, &motion).await;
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
    let (mut motion, _graph, _route) = motion(112).await;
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
    let clear =
        CommandMessage::from_relay_path(".ros/cmd/rank-3/driver", CommandKind::ClearEstop, [])
            .unwrap();
    assert!(motion.apply(&clear).unwrap().accepted);
    claim(motion);
}
