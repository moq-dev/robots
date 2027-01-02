use moq_ros_dds::bridge::CommandBridge;
use moq_ros_dds::ros_bridge::TopicClass;
use moq_ros_dds::{
    BridgeConfig, CommandKind, CommandMessage, DdsConfig, DdsParticipant, DdsQos, DdsSample,
    DdsTopic, Durability, JoinBridge, LiveCommandBridge, MockRelay, Reliability, UpBridge,
    zero_twist_payload,
};

fn topic(name: &str, durability: Durability) -> DdsTopic {
    DdsTopic::new(
        name,
        "example_msgs/msg/Bytes",
        "a".repeat(64),
        DdsQos {
            reliability: Reliability::Reliable,
            durability,
            history_depth: 16,
        },
    )
    .unwrap()
}

#[test]
fn volatile_topics_are_lazy_and_detach_immediately() {
    let relay = MockRelay::new();
    let mut up = UpBridge::new(
        DdsParticipant::new(DdsConfig::default()),
        relay.clone(),
        BridgeConfig::default(),
        11,
    );
    up.register_topic(topic("/cmd_vel", Durability::Volatile), TopicClass::CmdVel)
        .unwrap();
    let mut writer = up.create_writer("/cmd_vel").unwrap();
    let sample = writer.publish(vec![1, 2, 3]).unwrap();
    assert!(!up.forward_sample(sample).unwrap());
    assert_eq!(relay.stats().unwrap().topic_bytes, 0);

    let mut join = JoinBridge::new(
        DdsParticipant::new(DdsConfig::default()),
        relay.clone(),
        BridgeConfig::default(),
        22,
    );
    join.import_catalog().unwrap();
    let mut mirror = join.attach_local_reader("/cmd_vel").unwrap();
    assert_eq!(relay.subscriber_count("/cmd_vel"), 1);
    let sample = writer.publish(vec![4, 5]).unwrap();
    assert!(up.forward_sample(sample).unwrap());
    assert_eq!(mirror.poll().unwrap().unwrap().payload, vec![4, 5]);
    mirror.close();
    assert_eq!(relay.subscriber_count("/cmd_vel"), 0);
}

#[test]
fn join_prefix_names_local_demand_without_changing_remote_track() {
    let relay = MockRelay::new();
    let mut up = UpBridge::new(
        DdsParticipant::new(DdsConfig::default()),
        relay.clone(),
        BridgeConfig::default(),
        11,
    );
    up.register_topic(topic("/scan", Durability::Volatile), TopicClass::Other)
        .unwrap();
    let mut join = JoinBridge::new(
        DdsParticipant::new(DdsConfig::default()),
        relay,
        BridgeConfig {
            prefix: "/bot42".into(),
            ..BridgeConfig::default()
        },
        22,
    );
    join.import_catalog().unwrap();
    let mut mirror = join.attach_local_reader("/scan").unwrap();
    assert_eq!(join.local_reader_count("/scan"), 1);
    let mut writer = up.create_writer("/scan").unwrap();
    let sample = writer.publish(vec![9]).unwrap();
    assert!(up.forward_sample(sample).unwrap());
    assert_eq!(mirror.poll().unwrap().unwrap().topic, "/bot42/scan");
}

#[test]
fn mirror_writer_is_not_reexported_by_the_up_bridge() {
    let relay = MockRelay::new();
    let participant = DdsParticipant::new(DdsConfig::default());
    let mut up = UpBridge::new(
        participant.clone(),
        relay.clone(),
        BridgeConfig::default(),
        11,
    );
    up.register_topic(topic("/scan", Durability::Volatile), TopicClass::Other)
        .unwrap();
    let mut join = JoinBridge::new(
        DdsParticipant::new(DdsConfig::default()),
        relay.clone(),
        BridgeConfig::default(),
        22,
    );
    join.import_catalog().unwrap();
    let mirror = join.attach_local_reader("/scan").unwrap();
    up.ignore_writer_gid(mirror.writer_gid());
    let sample = DdsSample {
        topic: "/scan".into(),
        writer_gid: mirror.writer_gid(),
        sequence: 1,
        type_hash: "a".repeat(64),
        payload: vec![1],
    };
    assert!(!up.forward_sample(sample).unwrap());
    assert_eq!(relay.stats().unwrap().topic_bytes, 0);
}

#[test]
fn multi_megabyte_latched_group_reaches_late_joiner_from_two_writers() {
    let relay = MockRelay::new();
    let participant = DdsParticipant::new(DdsConfig::default());
    let mut up = UpBridge::new(
        participant.clone(),
        relay.clone(),
        BridgeConfig::default(),
        1,
    );
    up.register_topic(
        topic("/tf_static", Durability::TransientLocal),
        TopicClass::Transform,
    )
    .unwrap();
    let mut first = up.create_writer("/tf_static").unwrap();
    let mut second = up.create_writer("/tf_static").unwrap();
    let a = first.publish(vec![7; 2 * 1024 * 1024]).unwrap();
    let b = second.publish(vec![8; 2 * 1024 * 1024]).unwrap();
    assert_eq!(up.forward_latched_group("/tf_static", &[a, b]).unwrap(), 2);

    let mut join = JoinBridge::new(
        DdsParticipant::new(DdsConfig::default()),
        relay,
        BridgeConfig::default(),
        2,
    );
    join.import_catalog().unwrap();
    let mut mirror = join.attach_local_reader("/tf_static").unwrap();
    let one = mirror.poll().unwrap().unwrap();
    let two = mirror.poll().unwrap().unwrap();
    assert_eq!(one.payload.len(), 2 * 1024 * 1024);
    assert_eq!(two.payload.len(), 2 * 1024 * 1024);
    assert_ne!(one.writer_gid, two.writer_gid);
}

#[test]
fn lease_is_reliable_when_datagrams_are_lost_and_zero_twist_is_emitted() {
    let relay = MockRelay::new();
    relay.set_datagram_loss(true).unwrap();
    let participant = DdsParticipant::new(DdsConfig::default());
    let mut bridge = CommandBridge::new(
        participant,
        relay.clone(),
        BridgeConfig::default().authorize_operator("operator", 4),
    );
    bridge
        .register_cmd_vel(topic("/cmd_vel", Durability::Volatile))
        .unwrap();
    let claim = CommandMessage::new("robot/.ros/cmd/rank-4/operator", CommandKind::Claim, [])
        .unwrap()
        .with_grant_id(1);
    relay.publish_command(claim).unwrap();
    assert!(bridge.process_pending(10).unwrap()[0].accepted);
    let epoch = bridge.lease().lease_epoch;
    let twist = CommandMessage::new(
        "robot/.ros/cmd/rank-4/operator",
        CommandKind::Twist,
        vec![1],
    )
    .unwrap()
    .with_expected_epoch(epoch)
    .with_grant_id(1);
    relay.publish_command(twist).unwrap();
    assert!(bridge.process_pending(11).unwrap().is_empty());
    let estop =
        CommandMessage::new("robot/.ros/cmd/rank-4/operator", CommandKind::Estop, []).unwrap();
    relay.publish_command(estop).unwrap();
    let estop_result = bridge.process_pending(12).unwrap()[0].clone();
    assert!(estop_result.accepted && estop_result.emitted_zero_twist);
    let release = CommandMessage::new("robot/.ros/cmd/rank-4/operator", CommandKind::Release, [])
        .unwrap()
        .with_grant_id(1);
    relay.publish_command(release).unwrap();
    let result = bridge.process_pending(13).unwrap()[0].clone();
    assert!(!result.accepted);
    assert!(bridge.zero_twist_count() >= 1);
    assert_eq!(zero_twist_payload().len(), 52);
    assert_eq!(&zero_twist_payload()[..4], &[0, 1, 0, 0]);
    assert!(relay.lease().unwrap().is_some());
}

#[test]
fn epoch_and_rank_fences_reject_stale_or_escalated_commands() {
    let relay = MockRelay::new();
    let participant = DdsParticipant::new(DdsConfig::default());
    let mut bridge = CommandBridge::new(
        participant,
        relay,
        BridgeConfig::default()
            .authorize_operator("low", 2)
            .authorize_operator("high", 7),
    );
    let escalated = CommandMessage::new("robot/.ros/cmd/rank-7/low", CommandKind::Claim, [])
        .unwrap()
        .with_grant_id(1);
    assert!(bridge.apply(escalated, 1).is_err());
    let claim = CommandMessage::new("robot/.ros/cmd/rank-2/low", CommandKind::Claim, [])
        .unwrap()
        .with_grant_id(1);
    let first = bridge.apply(claim, 2).unwrap();
    let stale = CommandMessage::new("robot/.ros/cmd/rank-2/low", CommandKind::Claim, [])
        .unwrap()
        .with_expected_epoch(first.state.lease_epoch - 1)
        .with_grant_id(2);
    assert!(!bridge.apply(stale, 3).unwrap().accepted);
}

#[test]
fn dead_man_timeout_gates_twist_and_emits_zero() {
    let relay = MockRelay::new();
    let participant = DdsParticipant::new(DdsConfig::default());
    let mut bridge = CommandBridge::new(
        participant,
        relay,
        BridgeConfig {
            lease_ttl_ms: 10,
            ..BridgeConfig::default()
        }
        .authorize_operator("operator", 3),
    );
    bridge
        .register_cmd_vel(topic("/cmd_vel", Durability::Volatile))
        .unwrap();
    let claim = CommandMessage::new("robot/.ros/cmd/rank-3/operator", CommandKind::Claim, [])
        .unwrap()
        .with_grant_id(1);
    bridge.apply(claim, 10).unwrap();
    let timeout = bridge.tick(21).unwrap();
    assert!(timeout.accepted && timeout.emitted_zero_twist);
    let twist = CommandMessage::new(
        "robot/.ros/cmd/rank-3/operator",
        CommandKind::Twist,
        vec![1],
    )
    .unwrap()
    .with_grant_id(1);
    assert!(bridge.apply(twist, 22).is_err());
}

#[test]
fn twist_requires_an_explicit_lease_epoch_and_grant() {
    let relay = MockRelay::new();
    let mut bridge = CommandBridge::new(
        DdsParticipant::new(DdsConfig::default()),
        relay,
        BridgeConfig::default().authorize_operator("operator", 3),
    );
    bridge
        .apply(
            CommandMessage::new("robot/.ros/cmd/rank-3/operator", CommandKind::Claim, [])
                .unwrap()
                .with_grant_id(7),
            1,
        )
        .unwrap();
    let no_epoch = CommandMessage::new(
        "robot/.ros/cmd/rank-3/operator",
        CommandKind::Twist,
        zero_twist_payload(),
    )
    .unwrap()
    .with_grant_id(7);
    assert!(bridge.apply(no_epoch, 2).is_err());
    let no_grant = CommandMessage::new(
        "robot/.ros/cmd/rank-3/operator",
        CommandKind::Twist,
        zero_twist_payload(),
    )
    .unwrap()
    .with_expected_epoch(1);
    assert!(bridge.apply(no_grant, 2).is_err());
    let zero_grant = CommandMessage::new(
        "robot/.ros/cmd/rank-3/operator",
        CommandKind::Twist,
        zero_twist_payload(),
    )
    .unwrap()
    .with_expected_epoch(1)
    .with_grant_id(0);
    assert!(bridge.apply(zero_grant, 2).is_err());
}

#[test]
fn relay_authorized_cmd_vel_frame_reaches_live_bridge() {
    let mut bridge = LiveCommandBridge::new(BridgeConfig::default());
    let claim =
        CommandMessage::from_relay_path("robot/.ros/cmd/rank-3/operator", CommandKind::Claim, [])
            .unwrap()
            .with_grant_id(9);
    let claimed = bridge.apply(&claim, 1).unwrap();
    assert_eq!(claimed.state.grant_id, 9);
    let frame = CommandMessage::from_relay_path(
        "robot/.ros/cmd/rank-3/operator",
        CommandKind::Twist,
        [0, 1, 0, 0, 9],
    )
    .unwrap()
    .with_expected_epoch(claimed.state.lease_epoch)
    .with_grant_id(9);
    assert!(bridge.apply(&frame, 2).unwrap().accepted);
}

#[test]
fn rejected_pending_command_does_not_drop_following_estop() {
    let relay = MockRelay::new();
    let mut bridge = CommandBridge::new(
        DdsParticipant::new(DdsConfig::default()),
        relay.clone(),
        BridgeConfig::default()
            .authorize_operator("low", 2)
            .authorize_operator("high", 7),
    );
    relay
        .publish_command(
            CommandMessage::new("robot/.ros/cmd/rank-7/low", CommandKind::Claim, [])
                .unwrap()
                .with_grant_id(1),
        )
        .unwrap();
    relay
        .publish_command(
            CommandMessage::new("robot/.ros/cmd/rank-2/low", CommandKind::Estop, []).unwrap(),
        )
        .unwrap();
    assert!(bridge.process_pending(1).is_err());
    assert!(bridge.lease().estop);
}

#[test]
fn a_stale_session_cannot_release_or_renew_a_reclaimed_lease() {
    let path = "robot/.ros/cmd/rank-3/operator";
    let config = || BridgeConfig::default().authorize_operator("operator", 3);
    let command = |kind, epoch: Option<u64>, grant: u64| {
        let command = CommandMessage::new(path, kind, [])
            .unwrap()
            .with_grant_id(grant);
        match epoch {
            Some(epoch) => command.with_expected_epoch(epoch),
            None => command,
        }
    };
    let mut live = LiveCommandBridge::new(config());
    let mut mock = CommandBridge::new(
        DdsParticipant::new(DdsConfig::default()),
        MockRelay::new(),
        config(),
    );
    let mut apply = |command: CommandMessage, now| {
        let result = live.apply(&command, now).unwrap();
        assert_eq!(result, mock.apply(command, now).unwrap());
        result
    };
    let old = apply(command(CommandKind::Claim, None, 1), 1).state;
    let new = apply(command(CommandKind::Claim, None, 2), 2).state;
    for kind in [CommandKind::Heartbeat, CommandKind::Release] {
        let result = apply(command(kind, Some(old.lease_epoch), 1), 3);
        assert!(!result.accepted && !result.emitted_zero_twist);
        assert_eq!(result.state, new);
    }
    assert!(apply(command(CommandKind::Heartbeat, Some(new.lease_epoch), 2), 4).accepted);
    assert!(apply(command(CommandKind::Heartbeat, None, 2), 5).accepted);
    assert!(apply(command(CommandKind::Release, Some(new.lease_epoch), 2), 6).accepted);
}

#[test]
fn competing_claims_of_one_operator_only_release_their_own_grant() {
    for losing_rank in [3, 5, 7] {
        let mut live = LiveCommandBridge::new(BridgeConfig::default());
        let mut mock = CommandBridge::new(
            DdsParticipant::new(DdsConfig::default()),
            MockRelay::new(),
            BridgeConfig::default(),
        );
        let command = |rank, kind| {
            CommandMessage::from_relay_path(
                format!("robot/.ros/cmd/rank-{rank}/operator"),
                kind,
                [0, 1, 0, 0, 9],
            )
            .unwrap()
        };
        let mut apply = |cmd: CommandMessage| {
            let result = live.apply(&cmd, 1);
            let other = mock.apply(cmd, 1);
            assert_eq!(result.as_ref().ok(), other.as_ref().ok());
            result
        };
        let winner = apply(
            command(5, CommandKind::Claim)
                .with_expected_epoch(0)
                .with_grant_id(11),
        )
        .unwrap();
        assert!(winner.accepted);
        let epoch = winner.state.lease_epoch;
        let lost = apply(
            command(losing_rank, CommandKind::Claim)
                .with_expected_epoch(0)
                .with_grant_id(12),
        )
        .unwrap();
        assert!(!lost.accepted && !lost.emitted_zero_twist);
        for kind in [CommandKind::Release, CommandKind::Heartbeat] {
            for grant in [None, Some(0), Some(12)] {
                let mut cmd = command(losing_rank, kind);
                cmd.grant_id = grant;
                let denied = apply(cmd).unwrap();
                assert!(!denied.accepted && !denied.emitted_zero_twist);
                assert_eq!(denied.state, winner.state);
            }
            // Even when another rank reads the winning grant_id from ros/lease,
            // it must not renew or release the owning rank's lease.
            if losing_rank != 5 {
                let cmd = command(losing_rank, kind)
                    .with_expected_epoch(epoch)
                    .with_grant_id(11);
                let denied = apply(cmd).unwrap();
                assert!(!denied.accepted && !denied.emitted_zero_twist);
                assert_eq!(denied.state, winner.state);
            }
        }
        assert!(
            apply(
                command(losing_rank, CommandKind::Twist)
                    .with_expected_epoch(epoch)
                    .with_grant_id(12)
            )
            .is_err()
        );
        if losing_rank != 5 {
            assert!(
                apply(
                    command(losing_rank, CommandKind::Twist)
                        .with_expected_epoch(epoch)
                        .with_grant_id(11)
                )
                .is_err()
            );
        }
        assert!(
            apply(
                command(5, CommandKind::Twist)
                    .with_expected_epoch(epoch)
                    .with_grant_id(11)
            )
            .unwrap()
            .accepted
        );
        let release = command(5, CommandKind::Release).with_grant_id(11);
        let stopped = apply(release.clone()).unwrap();
        assert!(stopped.accepted && stopped.emitted_zero_twist);
        let duplicate = apply(release).unwrap();
        assert!(!duplicate.accepted && !duplicate.emitted_zero_twist);
        assert_eq!(duplicate.state, stopped.state);
    }
}

#[test]
fn shutdown_revokes_an_active_lease_once() {
    let mut bridge = LiveCommandBridge::new(BridgeConfig::default());
    let idle = bridge.lease();
    let result = bridge.shutdown(1);
    assert!(!result.accepted && !result.emitted_zero_twist);
    assert_eq!(result.state, idle);
    assert_eq!(bridge.lease(), idle);

    let path = "robot/.ros/cmd/rank-3/operator";
    let claim = CommandMessage::from_relay_path(path, CommandKind::Claim, [])
        .unwrap()
        .with_grant_id(1);
    let held = bridge.apply(&claim, 10).unwrap().state;
    assert_ne!(held.owner, 0);
    assert_eq!(held.grant_id, 1);
    // Even a clock that went backward must not keep the robot moving.
    let result = bridge.shutdown(5);
    assert!(result.accepted && result.emitted_zero_twist);
    assert!(result.state.estop);
    assert_eq!(result.state.owner, 0);
    assert_eq!(result.state.grant_id, 0);
    assert!(result.state.lease_epoch > held.lease_epoch);
    assert_eq!(bridge.lease(), result.state);
    let twist = CommandMessage::from_relay_path(path, CommandKind::Twist, zero_twist_payload())
        .unwrap()
        .with_expected_epoch(held.lease_epoch)
        .with_grant_id(1);
    assert!(bridge.apply(&twist, 11).is_err());

    let again = bridge.shutdown(12);
    assert!(!again.accepted && !again.emitted_zero_twist);
    assert_eq!(again.state, result.state);
}
