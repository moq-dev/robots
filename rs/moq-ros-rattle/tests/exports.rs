use moq_ros_rattle::{CompiledSchema, ros_bridge, ros_schema};

#[test]
fn schema_binding_hashes_message_text() {
    let hash = ros_schema::hash_msg_text("std_msgs/msg/String", "string data\n");
    assert_eq!(
        hash,
        "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18"
    );
}

#[test]
fn bridge_binding_advances_demand() {
    let state = ros_bridge::Demand {
        remote_subscribers: 0,
        local_readers: 0,
        local_attached: false,
        remote_attached: false,
        latched: false,
        ring: false,
        origin: ros_bridge::DemandOrigin::Local,
        local_pub_advertised: false,
    };
    let (next, actions) = ros_bridge::demand_step(state, 1, 1);
    assert!(next.local_attached);
    assert!(actions.attach_local);
    assert!(!actions.subscribe_remote);
}

#[test]
fn bridge_binding_claims_empty_lease() {
    let result = ros_bridge::claim(ros_bridge::empty_lease(100), 7, 5, 5, None, 10);
    assert!(result.accepted);
    assert_eq!(result.state.owner, 7);
    assert_eq!(result.event, ros_bridge::LeaseEvent::Claim);
}

#[test]
fn bridge_binding_fails_closed() {
    for prefix in ["fleet/%2e%2e/other", "fleet/a%2fb", "fleet/%00/bot", "%FF"] {
        assert_eq!(ros_bridge::track_path(prefix.as_bytes(), b"/scan"), "");
    }
    assert_eq!(ros_bridge::track_path(b"", b"/scan"), "ros/t/%2Fscan");
    assert!(!ros_bridge::prefix_matches(b"/cmd_vel", b""));
    let snapshot = ros_bridge::SnapshotBounds {
        writers: 0,
        frames: 0,
        bytes: 0,
    };
    assert!(!ros_bridge::snapshot_replace(snapshot, 0, 0, 1, 1, 0, 1, 1, 1).accepted);
}

#[test]
fn bridge_binding_forces_transport() {
    use ros_bridge::{Durability, Reliability, TopicClass, TrackKind, TransportOverride};
    let base = ros_bridge::policy(
        Reliability::BestEffort,
        Durability::Volatile,
        TopicClass::Sensor,
        5000,
        1,
    );
    let forced = ros_bridge::policy_with_override(
        base,
        ros_bridge::PolicyOverride {
            allowed: true,
            max_age_ms: None,
            max_rate_hz: None,
            priority: None,
            transport: TransportOverride::Reliable,
        },
    );
    assert_eq!(forced.kind, TrackKind::Ascending);
    assert!(forced.reliable);
}

#[test]
fn bridge_binding_stops_on_a_regressed_clock() {
    let held = ros_bridge::claim(ros_bridge::empty_lease(100), 7, 5, 5, None, 10).state;
    assert!(!ros_bridge::heartbeat(held, 7, 9).accepted);
    assert!(!ros_bridge::admit_cmd_at(held, 7, held.lease_epoch, 9));
    let stopped = ros_bridge::disconnect(held, 7, 9);
    assert!(stopped.accepted && stopped.emit_zero_twist && stopped.state.estop);
    assert_eq!(stopped.state.last_heartbeat, 10);
}

#[test]
fn cdr_binding_reuses_compiled_schema() {
    let schema = CompiledSchema::new("std_msgs/msg/String", "string data\n", "").unwrap();
    let frame = [0, 1, 0, 0, 6, 0, 0, 0, b'h', b'e', b'l', b'l', b'o', 0];
    assert_eq!(schema.decode(&frame), r#"{"data":"hello"}"#);
    assert_eq!(schema.encode(r#"{"data":"hello"}"#), frame);
}
