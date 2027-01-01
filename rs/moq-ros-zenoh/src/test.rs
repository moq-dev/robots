use super::*;

// Golden names from ros2/rmw_zenoh docs/design.md and Jazzy rosidl.
const HASH: &str = "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18";
const NODE_KEY: &str = "@ros2_lv/0/8b20917502ee955ac4476e0266340d5c/0/0/NN/%/%/talker";
fn token(kind: &str, qos: &str) -> String {
    format!(
        "@ros2_lv/0/8b20917502ee955ac4476e0266340d5c/0/10/{kind}/%/%/talker/%ns%chatter/std_msgs::msg::dds_::String_/{HASH}/{qos}"
    )
}
fn types() -> Hashes {
    Hashes::from([("std_msgs/msg/String".into(), HASH.into())])
}

#[test]
fn native_keys_distinguish_liveliness_and_data_names() {
    let node = KeyExpr::try_from(NODE_KEY).unwrap();
    let Entity::Node(n) = Rmw::parse_liveliness(&node).unwrap() else {
        panic!()
    };
    assert_eq!(
        Rmw::node_liveliness_key_expr(&n).unwrap().as_str(),
        NODE_KEY
    );
    for (wire, kind) in [("MP", Kind::Publisher), ("MS", Kind::Subscription)] {
        let key = KeyExpr::try_from(token(wire, "::,7:,:,:,,")).unwrap();
        let parsed = parse(&key, &types()).unwrap();
        assert_eq!(parsed.name, "/ns/chatter");
        assert_eq!(parsed.kind, kind);
        assert_eq!(parsed.qos.history_depth, 7);
        let Entity::Endpoint(e) = Rmw::parse_liveliness(&key).unwrap() else {
            panic!()
        };
        assert_eq!(
            Rmw::topic_key_expr(&e).unwrap().as_str(),
            format!("0/ns/chatter/std_msgs::msg::dds_::String_/{HASH}")
        );
        assert_eq!(
            Rmw::liveliness_key_expr(&e, &n.z_id).unwrap().as_str(),
            key.as_str()
        );
    }
}

#[test]
fn malformed_or_incompatible_tokens_cannot_create_routes() {
    let key = token("MP", "::,7:,:,:,,");
    for bad in [
        key.replace(HASH, "RIHS01_bad"),
        key.replace("df668c", "df668d"),
        key.replace("%ns", "%ns-bad"),
        key.replace("/MP/", "/xx/"),
        format!("{key}/extra"),
        token("MP", "9:8:,10:,:,:,,"),
    ] {
        assert!(parse(&KeyExpr::try_from(bad).unwrap(), &types()).is_none());
    }
}
#[test]
fn compact_qos_preserves_history_reliability_and_durability() {
    for reliability in [Reliability::Reliable, Reliability::BestEffort] {
        for durability in [Durability::Volatile, Durability::TransientLocal] {
            for history_depth in [1, 7, 42, 256] {
                let q = DdsQos {
                    reliability,
                    durability,
                    history_depth,
                };
                let key = KeyExpr::try_from(token("MP", &qos(q).encode())).unwrap();
                assert_eq!(parse(&key, &types()).unwrap().qos, q);
            }
        }
    }
    assert_eq!(
        local(QosProfile::decode("2:1:,1:,:,:,,").unwrap()),
        DdsQos {
            reliability: Reliability::BestEffort,
            durability: Durability::TransientLocal,
            history_depth: 1
        }
    );
}
#[test]
fn attachment_has_exact_zenoh_serialization() {
    let gid = [0xab; 16];
    let header = attachment(73, gid).unwrap();
    let (seq, stamp, id) = decode(Some(&header)).unwrap();
    assert_eq!((seq, id), (73, gid));
    let mut wire = 73i64.to_le_bytes().to_vec();
    wire.extend_from_slice(&stamp.to_le_bytes());
    wire.push(16);
    wire.extend_from_slice(&gid);
    assert_eq!(wire, header.to_bytes().as_ref());
    for end in 0..wire.len() {
        assert!(decode(Some(&wire[..end].to_vec().into())).is_none())
    }
    wire[16] = 255;
    assert!(decode(Some(&wire.into())).is_none());
}

#[test]
fn native_service_and_action_keys_require_the_whole_wrapper_hash() {
    let hashes = Hashes::from([
        (
            "example_interfaces/srv/AddTwoInts".into(),
            "RIHS01_e118de6bf5eeb66a2491b5bda11202e7b68f198d6f67922cf30364858239c81a".into(),
        ),
        (
            "example_interfaces/action/Fibonacci_SendGoal".into(),
            "RIHS01_d1a57fb2a4afe8c21e34fb10db206f16ce6729b28531141472df92277c55b557".into(),
        ),
    ]);
    for (name, ty) in [
        ("%sum", "example_interfaces/srv/AddTwoInts"),
        (
            "%fib%_action%send_goal",
            "example_interfaces/action/Fibonacci_SendGoal",
        ),
    ] {
        let wire = wire_name(ty).unwrap();
        for kind in ["SS", "SC"] {
            let token = format!(
                "@ros2_lv/0/f9980ee0495eaafb3e38f0d19e2eae12/0/10/{kind}/%/%/server/{name}/{wire}/{}/::,10:,:,:,,",
                hashes[ty]
            );
            let key = KeyExpr::try_from(token).unwrap();
            let endpoint = parse(&key, &hashes).unwrap();
            assert_eq!(endpoint.ty, ty);
            assert_eq!(endpoint.name, name.replace('%', "/"));
            assert!(parse(&key, &types()).is_none());
        }
    }
}

#[test]
fn discovery_counts_live_tokens_once_and_fails_closed_at_the_byte_limit() {
    use zenoh::sample::SampleBuilder;
    let key = KeyExpr::try_from(token("MP", "::,1:,:,:,,")).unwrap();
    let mut d = Discovery::default();
    let hashes = types();
    let put = || SampleBuilder::put(key.clone(), ZBytes::new()).into();
    d.observe(put(), &hashes);
    d.observe(put(), &hashes);
    assert_eq!(d.endpoints.len(), 1);
    assert_eq!(d.bytes, key.len());
    d.observe(SampleBuilder::delete(key.clone()).into(), &hashes);
    assert!(d.endpoints.is_empty());
    assert_eq!(d.bytes, 0);
    d.bytes = MAX_CATALOG_BYTES - key.len() + 1;
    d.observe(put(), &hashes);
    assert!(d.overflow && d.endpoints.is_empty());
}
