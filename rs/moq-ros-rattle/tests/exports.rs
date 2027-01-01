use moq_ros_rattle::{CdrError, CompiledSchema, ros_bridge, ros_schema};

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
    let result = ros_bridge::claim(ros_bridge::empty_lease(100), 7, 5, 5, None, None, 10);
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
    let held = ros_bridge::claim(ros_bridge::empty_lease(100), 7, 5, 5, None, None, 10).state;
    assert!(!ros_bridge::heartbeat(held, 7, None, None, 9).accepted);
    assert!(!ros_bridge::admit_cmd_at(held, 7, 5, held.lease_epoch, 9));
    let stopped = ros_bridge::disconnect(held, 7, 9);
    assert!(stopped.accepted && stopped.emit_zero_twist && stopped.state.estop);
    assert_eq!(stopped.state.last_heartbeat, 10);
}

#[test]
fn cdr_binding_reuses_compiled_schema() {
    let schema = CompiledSchema::new("std_msgs/msg/String", "string data\n", "").unwrap();
    let frame = [0, 1, 0, 0, 6, 0, 0, 0, b'h', b'e', b'l', b'l', b'o', 0];
    assert_eq!(schema.decode(&frame).unwrap(), r#"{"data":"hello"}"#);
    assert_eq!(schema.encode(r#"{"data":"hello"}"#).unwrap(), frame);
}

#[test]
fn cdr_binding_reports_typed_errors() {
    let string = CompiledSchema::new("std_msgs/msg/String", "string data\n", "").unwrap();
    let wide = CompiledSchema::new("example/msg/Wide", "wstring data\n", "").unwrap_err();
    assert_eq!(wide, CdrError::UnsupportedEncoding);
    assert_eq!(
        CompiledSchema::new("example/msg/Root", "Missing value\n", "").unwrap_err(),
        CdrError::InvalidSchema
    );
    for representation in [2, 3, 4, 5, 10, 11] {
        assert_eq!(
            string.decode(&[0, representation, 0, 0]),
            Err(CdrError::UnsupportedEncoding)
        );
    }
    assert_eq!(string.decode(&[0, 1, 0, 0]), Err(CdrError::InvalidFrame));
    let too_large = vec![0; 16 * 1024 * 1024 + 1];
    assert_eq!(string.decode(&too_large), Err(CdrError::PayloadTooLarge));
    for (json, error) in [
        (r#"{"data":1}"#, CdrError::InvalidJson),
        (r#"{"data":"x","more":1}"#, CdrError::UnknownField),
        (r#"{"data":"x","data":"y"}"#, CdrError::DuplicateField),
        (r#"{}"#, CdrError::MissingField),
    ] {
        assert_eq!(string.encode(json), Err(error), "{json}");
    }
    assert_eq!(wide.to_string(), "unsupported CDR encoding");
}

#[test]
fn cdr_binding_formats_byte_sequences() {
    let schema = CompiledSchema::new("example/msg/Bytes", "uint8[] data\n", "").unwrap();
    let frame = [0, 1, 0, 0, 3, 0, 0, 0, 1, 2, 3];
    for (json, expected) in [
        (schema.decode(&frame), r#"{"data":[1,2,3]}"#),
        (schema.decode_base64(&frame), r#"{"data":"AQID"}"#),
        (
            schema.decode_metadata(&frame),
            r#"{"data":{"offset":8,"length":3}}"#,
        ),
    ] {
        assert_eq!(json.unwrap(), expected);
    }
    assert_eq!(schema.encode(r#"{"data":[1,2,3]}"#).unwrap(), frame);
    assert_eq!(schema.encode_base64(r#"{"data":"AQID"}"#).unwrap(), frame);
    for (json, blobs) in [
        (r#"{"data":{"offset":8,"length":3}}"#, &frame[..]),
        (r#"{"data":{"length":3,"offset":1}}"#, &[0, 1, 2, 3, 4]),
    ] {
        assert_eq!(schema.encode_with_blobs(json, blobs).unwrap(), frame);
    }
    for json in [
        r#"{"data":{"offset":1,"length":3}}"#,
        r#"{"data":"AQID"}"#,
        r#"{"data":[1,2,3]}"#,
    ] {
        assert_eq!(
            schema.encode_with_blobs(json, &[1, 2, 3]),
            Err(CdrError::InvalidJson)
        );
    }
}

#[test]
fn cdr_binding_carries_bulk_bytes() {
    let schema = CompiledSchema::new("example/msg/Bytes", "uint8[] data\n", "").unwrap();
    let blobs = vec![7; 64 * 1024 * 1024];
    let json = |length: usize| format!(r#"{{"data":{{"offset":0,"length":{length}}}}}"#);
    let frame = schema
        .encode_with_blobs(&json(blobs.len() - 8), &blobs)
        .unwrap();
    assert_eq!(frame.len(), blobs.len());
    let spans = schema.decode_metadata(&frame).unwrap();
    assert_eq!(
        spans,
        format!(r#"{{"data":{{"offset":8,"length":{}}}}}"#, blobs.len() - 8)
    );
    assert!(schema.encode_with_blobs(&spans, &frame).unwrap() == frame);
    assert_eq!(schema.decode_base64(&frame), Err(CdrError::PayloadTooLarge));
    assert_eq!(
        schema.encode_with_blobs(&json(blobs.len() - 7), &blobs),
        Err(CdrError::PayloadTooLarge)
    );
}
