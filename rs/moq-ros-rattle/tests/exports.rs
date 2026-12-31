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
fn cdr_binding_reuses_compiled_schema() {
    let schema = CompiledSchema::new("std_msgs/msg/String", "string data\n", "").unwrap();
    let frame = [0, 1, 0, 0, 6, 0, 0, 0, b'h', b'e', b'l', b'l', b'o', 0];
    assert_eq!(schema.decode(&frame), r#"{"data":"hello"}"#);
    assert_eq!(schema.encode(r#"{"data":"hello"}"#), frame);
}
