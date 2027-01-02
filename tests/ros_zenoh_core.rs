mod fail_alloc;
use ros_zenoh_core::*;

const HASH: &str = "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18";
const ADD: &str = "RIHS01_e118de6bf5eeb66a2491b5bda11202e7b68f198d6f67922cf30364858239c81a";
const GOAL: &str = "RIHS01_d1a57fb2a4afe8c21e34fb10db206f16ce6729b28531141472df92277c55b557";
const RX: &[u8] = include_bytes!("fixtures/zenoh/rust-rx.bin");

fn token(kind: &str, qos: &str) -> String {
    format!(
        "@ros2_lv/0/8b20917502ee955ac4476e0266340d5c/0/10/{kind}/%/%/talker/%ns%chatter/std_msgs::msg::dds_::String_/{HASH}/{qos}"
    )
}

#[test]
fn captured_attachment_and_publisher() {
    let wire = &RX[4708..4741];
    let publisher = std::str::from_utf8(&RX[1508..1702]).unwrap();
    let t = parse_token(publisher).unwrap();
    assert_eq!(format_token(&t).unwrap(), publisher);
    assert_eq!(t.name, "/robot/chat");
    let a = decode_attachment(wire).unwrap();
    assert_eq!(
        a,
        Attachment {
            sequence: 1,
            timestamp_ns: 1798844528164156541,
            gid: gid(publisher.as_bytes()).unwrap()
        }
    );
    assert_eq!(encode_attachment(a), wire);
    assert!(matches_reply(
        a,
        Attachment {
            timestamp_ns: -1,
            ..a
        },
        4
    ));
    assert!(!matches_reply(a, Attachment { sequence: 2, ..a }, 4));
    assert!(!matches_reply(a, Attachment { gid: [1; 16], ..a }, 4));
    for size in [0, 3, 4194305, usize::MAX] {
        assert!(!matches_reply(a, a, size));
    }
    let mut g = discovery();
    let key = topic_key(t.domain, &t.name, &t.ty, &t.hash).unwrap();
    observe(&mut g, publisher, 0, &key, "moq_ros_bridge", true).unwrap();
    assert!(writer(&g, a.gid, 0, 14));
    assert!(writer(&g, a.gid, 0, 67108864));
    assert!(!writer(&g, a.gid, 0, 67108865));
    assert!(!writer(&g, a.gid, 1, 14));
    assert!(!writer(&g, [1; 16], 0, 14));
    observe(&mut g, publisher, 0, &key, "moq_ros_bridge", false).unwrap();
    assert!(!writer(&g, a.gid, 0, 14));
    for i in 0..33 {
        assert_eq!(decode_attachment(&wire[..i]), None);
    }
    assert_eq!(decode_attachment(&RX[4708..4742]), None);
    for n in 0..=255 {
        let mut bad = encode_attachment(a);
        bad[16] = n;
        assert_eq!(decode_attachment(&bad).is_some(), n == 16);
    }
    for seq in [i64::MIN, -1, 0, 73, i64::MAX] {
        let header = Attachment {
            sequence: seq,
            timestamp_ns: !seq,
            gid: [0xab; 16],
        };
        assert_eq!(decode_attachment(&encode_attachment(header)), Some(header));
    }
}

#[test]
fn native_names_and_profiles() {
    let node = "@ros2_lv/0/8b20917502ee955ac4476e0266340d5c/0/0/NN/%/%/talker";
    assert_eq!(format_token(&parse_token(node).unwrap()).unwrap(), node);
    for (wire, kind) in [("MP", Kind::Publisher), ("MS", Kind::Subscriber)] {
        let s = token(wire, "::,7:,:,:,,");
        let t = parse_token(&s).unwrap();
        assert_eq!(
            (t.kind, t.name.as_str(), t.ty.as_str(), t.qos.unwrap().depth),
            (kind, "/ns/chatter", "std_msgs/msg/String", 7)
        );
        assert_eq!(
            topic_key(t.domain, &t.name, &t.ty, &t.hash).unwrap(),
            format!("0/ns/chatter/std_msgs::msg::dds_::String_/{HASH}")
        );
        assert_eq!(format_token(&t).unwrap(), s);
        for end in 0..s.len() {
            assert!(parse_token(&s[..end]).is_err());
        }
    }
    let base = parse_qos("2:1:,1:,:,:,,").unwrap();
    assert!(!base.reliable && base.transient_local);
    assert_eq!(history_depth(base), 1);
    assert_eq!(
        history_depth(Qos {
            depth: u64::MAX,
            ..base
        }),
        4096
    );
    assert_eq!(
        history_depth(Qos {
            keep_all: true,
            ..base
        }),
        4096
    );
    for reliable in [true, false] {
        for transient_local in [true, false] {
            for depth in [1, 7, 42, 256] {
                let qos = Qos {
                    reliable,
                    transient_local,
                    depth,
                    ..base
                };
                let encoded = format_qos(qos).unwrap();
                assert_eq!(parse_token(&token("MP", &encoded)).unwrap().qos, Some(qos));
            }
        }
    }
    for s in ["::,4:1,2:,:3,,2", "::2,:,:,:,,", ":1:,1000:,:10,0:,,"] {
        assert_eq!(format_qos(parse_qos(s).unwrap()).unwrap(), s);
    }
}

#[test]
fn bridge_admission_keeps_legacy_spellings_separate_from_strict_tokens() {
    let canonical = token("MP", "::,7:,:,:,,");
    let expected = parse_token(&canonical).unwrap();
    for s in [
        token("MP", "::,7"),
        token("MP", "::,7:,:"),
        token("MP", "::,+007:::"),
        token("MP", "::,7:,:,:,,::"),
        canonical.replace("/0/10/", "/+0/010/"),
        canonical.replace("8b209", "+008b209"),
        canonical.replace("df668c", "DF668C"),
        canonical.replace("a70d", "a7+d"),
    ] {
        assert!(parse_token(&s).is_err(), "{s}");
        assert_eq!(parse_endpoint(&s).unwrap(), expected, "{s}");
    }
    let old = token("MS", "2:1:2,0:1,2:3,4:2,5,6").replace("%/%/talker", "e/%ns%sub/my-node");
    let t = parse_endpoint(&old).unwrap();
    assert_eq!(t.namespace, "/ns/sub");
    let q = t.qos.unwrap();
    assert!(!q.reliable && q.transient_local && q.keep_all);
    assert_eq!(q.liveliness, 2);
    assert_eq!(q.deadline, Duration { sec: 1, nsec: 2 });
    assert_eq!(q.lifespan, Duration { sec: 3, nsec: 4 });
    assert_eq!(q.lease, Duration { sec: 5, nsec: 6 });
    let ambiguous = canonical.replace("std_msgs", "custom_dds_");
    assert_eq!(
        parse_token(&ambiguous).unwrap().ty,
        "custom_dds_/msg/String"
    );
    assert_eq!(parse_endpoint(&ambiguous), Err(Error::Invalid));
    let unambiguous = canonical.replace("std_msgs", "dds_example");
    assert_eq!(
        parse_endpoint(&unambiguous).unwrap().ty,
        "dds_example/msg/String"
    );
    for bad in [
        token("MP", "::"),
        token("MP", "::,+"),
        token("MP", "::,1:,:,:,"),
        token("MP", "::,1:,:,:,1,18446744073709551616"),
        canonical.replace("a70d", "a70+"),
        canonical.replace("8b209", "08b209"),
        canonical.replace("talker", "café"),
        canonical.replace("/0/8b", "/4294967296/8b"),
        format!("{canonical}/extra"),
    ] {
        assert_eq!(parse_endpoint(&bad), Err(Error::Invalid), "{bad}");
    }
    assert_eq!(parse_endpoint(&"a".repeat(65536)), Err(Error::Limit));
    assert_eq!(
        fail_alloc::without_heap(|| parse_endpoint(&canonical)),
        Err(Error::OutOfMemory)
    );
}

#[test]
fn only_the_expected_wrapper_can_create_a_route() {
    for (name, ty, hash) in [
        ("/sum", "example_interfaces/srv/AddTwoInts", ADD),
        (
            "/fib/_action/send_goal",
            "example_interfaces/action/Fibonacci_SendGoal",
            GOAL,
        ),
    ] {
        let key = topic_key(0, name, ty, hash).unwrap();
        for kind in [Kind::Service, Kind::Client] {
            let mut t = parse_token(&token("SS", "::,10:,:,:,,")).unwrap();
            t.kind = kind;
            t.name = name.into();
            t.ty = ty.into();
            t.hash = hash.into();
            let s = format_token(&t).unwrap();
            assert_eq!(parse_token(&s).unwrap(), t);
            let mut g = discovery();
            assert_eq!(
                observe(
                    &mut g,
                    &s,
                    1,
                    &key.replace(hash, HASH),
                    "moq_ros_bridge",
                    true
                ),
                Err(Error::Invalid)
            );
            assert_eq!(g.endpoints.len(), 0);
            observe(&mut g, &s, 1, &key, "moq_ros_bridge", true).unwrap();
            assert_eq!(g.endpoints[0].kind, kind);
        }
    }
    let s = token("MP", "::,7:,:,:,,");
    for bad in [
        s.replace(HASH, "RIHS01_bad"),
        s.replace("%ns", "%ns-bad"),
        s.replace("/MP/", "/xx/"),
        format!("{s}/extra"),
        token("MP", "9:8:,10:,:,:,,"),
        s.replace("dds_", "dds"),
        s.replace("8b209", "0b209"),
        s.replace("talker", "a*b"),
    ] {
        assert!(parse_token(&bad).is_err(), "{bad}");
    }
    assert_eq!(
        fail_alloc::without_heap(|| parse_token(&s)),
        Err(Error::OutOfMemory)
    );
}

#[test]
fn accounting_and_both_write_conditions() {
    let s = token("MS", "::,1:,:,:,,");
    let key = topic_key(0, "/ns/chatter", "std_msgs/msg/String", HASH).unwrap();
    let mut g = discovery();
    assert!(!reader(&g, 7, true).writable);
    assert_eq!(
        observe(
            &mut g,
            &s.replace("df668c", "df668d"),
            7,
            &key,
            "moq_ros_bridge",
            true
        ),
        Err(Error::Invalid)
    );
    for _ in 0..2 {
        observe(&mut g, &s, 7, &key, "moq_ros_bridge", true).unwrap();
    }
    for (channel, key, node) in [
        (8, key.as_str(), "moq_ros_bridge"),
        (7, "other", "moq_ros_bridge"),
        (7, &key, "talker"),
    ] {
        assert_eq!(
            observe(&mut g, &s, channel, key, node, true),
            Err(Error::Invalid)
        );
    }
    assert_eq!((g.endpoints.len(), g.bytes), (1, s.len()));
    assert!(reader(&g, 7, true).writable);
    assert!(!reader(&g, 7, false).writable);
    assert!(!reader(&g, 8, true).writable);
    observe(&mut g, &s, 7, &key, "moq_ros_bridge", false).unwrap();
    assert_eq!((g.endpoints.len(), g.bytes), (0, 0));
    observe(&mut g, &s, 7, &key, "talker", true).unwrap();
    assert!(!reader(&g, 7, true).liveliness);
    observe(&mut g, &s, 7, &key, "talker", false).unwrap();
    g.bytes = 1048576 - s.len() + 1;
    assert_eq!(
        observe(&mut g, &s, 7, &key, "moq_ros_bridge", true),
        Err(Error::Limit)
    );
    assert!(g.overflow);
    assert_eq!(
        observe(&mut g, &s, 7, &key, "moq_ros_bridge", false),
        Err(Error::Limit)
    );
    assert!(!reader(&g, 7, true).writable);
    let mut g = discovery();
    assert_eq!(
        fail_alloc::without_heap(|| observe(&mut g, &s, 7, &key, "moq_ros_bridge", true)),
        Err(Error::OutOfMemory)
    );
    assert!(g.overflow);
}

#[test]
fn small_graphs_are_order_independent_and_do_not_loop() {
    // All subsets of four bridges, a native service and a bridge client.
    // Permute every view. Numeric 0x100 precedes 1 in ZenohId order.
    let peers = ["100", "1", "2", "ff"];
    for path in [
        "/add",
        "/fib/_action/get_result",
        "/fib/_action/cancel_goal",
    ] {
        let mut t = parse_token(&token("SC", "::,7:,:,:,,")).unwrap();
        t.name = path.into();
        t.ty = "example_interfaces/srv/AddTwoInts".into();
        t.hash = ADD.into();
        let key = topic_key(0, path, &t.ty, ADD).unwrap();
        for mask in 0..64 {
            let mut g = discovery();
            t.kind = Kind::Client;
            t.node = if mask & 32 == 0 {
                "client"
            } else {
                "moq_ros_bridge"
            }
            .into();
            t.zid = "5".into();
            let client = format_token(&t).unwrap();
            let id = gid(client.as_bytes()).unwrap();
            observe(&mut g, &client, 1, &key, "moq_ros_bridge", true).unwrap();
            t.kind = Kind::Service;
            for (i, zid) in peers.into_iter().chain(["6"]).enumerate() {
                if mask & (1 << i) == 0 {
                    continue;
                }
                t.node = if i == 4 { "native" } else { "moq_ros_bridge" }.into();
                t.zid = zid.into();
                observe(
                    &mut g,
                    &format_token(&t).unwrap(),
                    1,
                    &key,
                    "moq_ros_bridge",
                    true,
                )
                .unwrap();
            }
            fn permutations(g: &mut Discovery, start: usize, check: &impl Fn(&Discovery)) {
                if start == g.endpoints.len() {
                    check(g);
                    return;
                }
                for i in start..g.endpoints.len() {
                    g.endpoints.swap(i, start);
                    permutations(g, start + 1, check);
                    g.endpoints.swap(i, start);
                }
            }
            permutations(&mut g, 0, &|g| {
                let mut leaders = 0;
                for (i, zid) in peers.iter().enumerate() {
                    if mask & (1 << i) == 0 {
                        continue;
                    }
                    let local = rank(zid).unwrap();
                    let expected = if mask & 32 != 0 {
                        Route::Reject
                    } else if mask & 16 != 0 || mask & ((1 << i) - 1) != 0 {
                        if path == "/add" {
                            Route::Reject
                        } else {
                            Route::OwnedGoalsOnly
                        }
                    } else if path != "/add" && (mask & 15u32).count_ones() > 1 {
                        Route::CheckPeers
                    } else {
                        Route::Primary
                    };
                    let r = route(g, id, 1, local);
                    assert_eq!(r, expected);
                    assert_eq!(route(g, id, 2, local), Route::Reject);
                    leaders += usize::from(matches!(r, Route::Primary | Route::CheckPeers));
                }
                assert_eq!(leaders, usize::from(mask & 15 != 0 && mask & 48 == 0));
            });
            g.overflow = true;
            assert_eq!(route(&g, id, 1, rank("100").unwrap()), Route::Reject);
        }
    }
}
