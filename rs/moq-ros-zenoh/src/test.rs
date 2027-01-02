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
    let n = ros::parse_token(NODE_KEY).unwrap();
    assert_eq!(n.kind, Kind::Node);
    assert_eq!(ros::format_token(&n).unwrap(), NODE_KEY);
    assert_eq!(
        ros::format_token(&node(
            78,
            "e3dc3e144080e00476f1089e3f074d2".parse().unwrap()
        ))
        .unwrap(),
        "@ros2_lv/78/e3dc3e144080e00476f1089e3f074d2/0/0/NN/%/%/moq_ros_bridge"
    );
    for (wire, kind) in [("MP", Kind::Publisher), ("MS", Kind::Subscriber)] {
        let key = KeyExpr::try_from(token(wire, "::,7:,:,:,,")).unwrap();
        let parsed = parse(&key, &types()).unwrap();
        assert_eq!(parsed.name, "/ns/chatter");
        assert_eq!(parsed.kind, kind);
        assert_eq!(parsed.qos.history_depth, 7);
        let e = ros::parse_token(key.as_str()).unwrap();
        assert_eq!(
            ros::topic_key(e.domain, &e.name, &e.ty, &e.hash).unwrap(),
            format!("0/ns/chatter/std_msgs::msg::dds_::String_/{HASH}")
        );
        assert_eq!(ros::format_token(&e).unwrap(), key.as_str());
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
        token("MP", "::"),
        token("MP", "::,7:,:,:2,"),
        token("MP", "::,18446744073709551616:,:,:,,"),
        key.replace("talker", "nø"),
        key.replace("::dds_::", "::"),
        key.replace("/0/10/", "/0/18446744073709551616/"),
        key.replace("8b209", "0b209"),
    ] {
        assert!(parse(&KeyExpr::try_from(bad).unwrap(), &types()).is_err());
    }
}
#[test]
fn compact_qos_preserves_history_reliability_and_durability() {
    // XXH3-128 of newline-terminated hiroz 0.2.1 encodings in depth order.
    use Durability::*;
    use Reliability::*;
    for (reliability, durability, golden) in [
        (Reliable, Volatile, 0x53666bc581e17ce70eebfd1253654630),
        (Reliable, TransientLocal, 0x66c329afc501635715d41ab9e8bcc4e4),
        (BestEffort, Volatile, 0x702ad30225ac528a28fa92bba2bec198),
        (
            BestEffort,
            TransientLocal,
            0x4756879e49a1b12ebbfdb6871dfcd884,
        ),
    ] {
        let mut all = String::new();
        for history_depth in 1..=MAX_CATALOG_ENTRIES as u64 {
            let q = DdsQos {
                reliability,
                durability,
                history_depth,
            };
            let wire = ros::format_qos(qos(q)).unwrap();
            all.push_str(&wire);
            all.push('\n');
            assert_eq!(local(ros::parse_qos(&wire).unwrap()), q);
        }
        assert_eq!(xxhash_rust::xxh3::xxh3_128(all.as_bytes()), golden);
    }
    assert_eq!(ros::format_qos(rpc_qos()).unwrap(), "::,10:,:,:,,");
    for (history_depth, expected) in [(0, 1), (u64::MAX, MAX_CATALOG_ENTRIES as u64)] {
        let q = qos(DdsQos {
            history_depth,
            ..Default::default()
        });
        assert_eq!(q.depth, expected);
    }
}

#[test]
fn legacy_profiles_keep_the_original_gid_and_catalog_limits() {
    use zenoh::sample::SampleBuilder;
    let mut d = Discovery::default();
    for (wire, depth) in [
        ("::,7", 7),
        ("::,07:::", 7),
        ("::,0:,:,:,,", 42),
        (":::::", 42),
        ("::,7:1,2:3,4:2,5,6", 7),
        ("::2,0:,:,:,,", 4096),
        ("::,18446744073709551615:,:,:,,", 4096),
    ] {
        let s = token("MP", wire).replace("df668c", "DF668C");
        let id = xxhash_rust::xxh3::xxh3_128(s.as_bytes()).to_le_bytes();
        let key = KeyExpr::try_from(s).unwrap();
        d.observe(
            SampleBuilder::put(key.clone(), ZBytes::new()).into(),
            &types(),
        );
        assert_eq!(d.endpoints[&id].qos.history_depth, depth);
        d.observe(SampleBuilder::delete(key).into(), &types());
        assert_eq!(d.bytes, 0);
    }
    let key = token("MP", "::,7:,:,:,,");
    for len in [65535, 65536] {
        let s = key.replace("talker", &"a".repeat(len - key.len() + "talker".len()));
        let key = KeyExpr::try_from(s).unwrap();
        d.observe(SampleBuilder::put(key, ZBytes::new()).into(), &types());
        assert_eq!((d.bytes, d.endpoints.len(), d.overflow), (65535, 1, false));
    }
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
    for (name, ty, wire) in [
        (
            "%sum",
            "example_interfaces/srv/AddTwoInts",
            "example_interfaces::srv::dds_::AddTwoInts_",
        ),
        (
            "%fib%_action%send_goal",
            "example_interfaces/action/Fibonacci_SendGoal",
            "example_interfaces::action::dds_::Fibonacci_SendGoal_",
        ),
    ] {
        for kind in ["SS", "SC"] {
            let token = format!(
                "@ros2_lv/0/f9980ee0495eaafb3e38f0d19e2eae12/0/10/{kind}/%/%/server/{name}/{wire}/{}/::,10:,:,:,,",
                hashes[ty]
            );
            let key = KeyExpr::try_from(token).unwrap();
            let endpoint = parse(&key, &hashes).unwrap();
            assert_eq!(endpoint.ty, ty);
            assert_eq!(endpoint.name, name.replace('%', "/"));
            assert!(parse(&key, &types()).is_err());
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

#[tokio::test(flavor = "multi_thread")]
async fn motion_publisher_uses_realtime_priority_and_block_congestion_and_preempts_twists() {
    let config = zenoh::Config::from_json5(
        r#"{mode:"router",listen:{endpoints:["tcp/127.0.0.1:0"]},
            scouting:{multicast:{enabled:false},gossip:{enabled:false}}}"#,
    )
    .unwrap();
    let router = zenoh::open(config).await.unwrap();
    let locator = router.info().locators().await[0].to_string();
    let port = locator.rsplit(':').next().unwrap().parse().unwrap();
    let mut schemas = SchemaCatalog::new();
    let ty = "geometry_msgs/msg/Twist";
    let hash = schemas
        .insert_msg(
            ty,
            "float64 lx\nfloat64 ly\nfloat64 lz\nfloat64 ax\nfloat64 ay\nfloat64 az\n",
        )
        .unwrap()
        .type_hash
        .clone();
    let graph = Graph::open(0, &schemas, port, false)
        .await
        .unwrap()
        .unwrap();
    let writer = graph
        .motion_publisher(
            "/cmd_vel",
            ty,
            DdsQos {
                reliability: Reliability::Reliable,
                durability: Durability::Volatile,
                history_depth: 32,
            },
        )
        .unwrap();
    assert_eq!(writer.priority(), Priority::RealTime);
    assert_eq!(writer.congestion_control(), CongestionControl::Block);

    let sub = router
        .declare_subscriber(format!("0/cmd_vel/geometry_msgs::msg::dds_::Twist_/{hash}"))
        .await
        .unwrap();
    writer.wait_matched().await.unwrap();

    let zero = moq_ros_dds::zero_twist_payload();
    let mut moving = zero.clone();
    moving[4..12].copy_from_slice(&2.5f64.to_le_bytes());
    writer.write_twist(moving).unwrap();
    writer.write_stop(zero.clone()).unwrap();
    assert!(
        writer
            .wait_for_stop(std::time::Duration::from_secs(2))
            .await
    );
    assert_eq!(writer.stop_state(), StopState::Idle);

    // Local subscriber must observe the zero Twist (either after or preempting the moving Twist).
    let mut saw_zero = false;
    for _ in 0..2 {
        let sample = tokio::time::timeout(std::time::Duration::from_secs(2), sub.recv_async())
            .await
            .unwrap()
            .unwrap();
        if sample.payload().to_bytes().as_ref() == zero.as_slice() {
            saw_zero = true;
            break;
        }
    }
    assert!(saw_zero, "subscriber never received zero Twist");

    // Once the Zenoh session is closed, write_stop must fail closed (never silently return Ok).
    graph.close().await;
    assert!(writer.write_stop(zero).is_err());
}

/// Zenoh reports success for a put that it drops because the router is away.
#[tokio::test(flavor = "multi_thread")]
async fn a_stop_sent_while_the_router_is_away_arrives_once_it_returns() {
    use std::time::Duration;
    let config = zenoh::Config::from_json5(
        r#"{mode:"router",listen:{endpoints:["tcp/127.0.0.1:0"]},
            scouting:{multicast:{enabled:false},gossip:{enabled:false}}}"#,
    )
    .unwrap();
    let router = zenoh::open(config).await.unwrap();
    let locator = router.info().locators().await[0].to_string();
    let address = locator.strip_prefix("tcp/").unwrap().to_owned();
    // A link that can be cut, and then refuses until it is restored.
    let proxy = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = proxy.local_addr().unwrap().port();
    let (up, mut link) = tokio::sync::watch::channel(true);
    tokio::spawn(async move {
        loop {
            let (mut client, _) = proxy.accept().await.unwrap();
            if !*link.borrow_and_update() {
                continue;
            }
            let mut peer = tokio::net::TcpStream::connect(&address).await.unwrap();
            tokio::select! {
                _ = tokio::io::copy_bidirectional(&mut client, &mut peer) => {}
                _ = link.wait_for(|up| !up) => {}
            }
        }
    });
    let mut schemas = SchemaCatalog::new();
    let ty = "geometry_msgs/msg/Twist";
    let text = "float64 lx\nfloat64 ly\nfloat64 lz\nfloat64 ax\nfloat64 ay\nfloat64 az\n";
    let hash = schemas.insert_msg(ty, text).unwrap().type_hash.clone();
    let graph = Graph::open(0, &schemas, port, false)
        .await
        .unwrap()
        .unwrap();
    let writer = graph
        .motion_publisher("/cmd_vel", ty, DdsQos::default())
        .unwrap();
    // A ring, recorder or viewer makes the bridge read the topic itself.
    let _own = graph.subscribe("/cmd_vel", ty, DdsQos::default()).unwrap();
    let base = router
        .declare_subscriber(format!("0/cmd_vel/geometry_msgs::msg::dds_::Twist_/{hash}"))
        .await
        .unwrap();
    writer.wait_matched().await.unwrap();
    let received = async || {
        let sample = tokio::time::timeout(Duration::from_secs(10), base.recv_async());
        let sample = sample.await.expect("no Twist arrived").unwrap();
        sample.payload().to_bytes().to_vec()
    };
    let zero = moq_ros_dds::zero_twist_payload();
    let mut forward = zero.clone();
    forward[4..12].copy_from_slice(&1.0f64.to_le_bytes());
    writer.write_twist(forward.clone()).unwrap();
    assert_eq!(received().await, forward);

    up.send(false).unwrap();
    tokio::time::timeout(Duration::from_secs(10), async {
        while writer.matched().unwrap() {
            tokio::task::yield_now().await;
        }
    })
    .await
    .expect("the cut link was not noticed");
    writer.write_stop(zero.clone()).unwrap();
    assert!(!writer.wait_for_stop(Duration::from_millis(200)).await);
    // No new motion may overtake the stop.
    writer.write_twist(forward.clone()).unwrap();
    assert_eq!(writer.stop_state(), StopState::InFlight);

    up.send(true).unwrap();
    assert_eq!(received().await, zero);
    assert!(writer.wait_for_stop(Duration::from_secs(10)).await);
    writer.write_twist(forward.clone()).unwrap();
    assert_eq!(received().await, forward);
}
