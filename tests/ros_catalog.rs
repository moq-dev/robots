mod fail_alloc;

use ros_catalog::*;

const CATALOG: &[u8] = include_bytes!("fixtures/ros_catalog/valid.json");
const COMPACT: &[u8] = include_bytes!("fixtures/ros_catalog/encoded.bin");
const COMMANDS: &str = include_str!("fixtures/ros_command/valid.jsonl");
const LEASES: &str = include_str!("fixtures/ros_lease/valid.jsonl");
const STOP: &[u8] = include_bytes!("fixtures/ros_command/stop.bin");

#[test]
fn golden_bytes() {
    assert_eq!(catalog_bytes(), 1048576);
    assert_eq!(catalog_entries(), 4096);
    assert_eq!(lease_bytes(), 1048576);
    assert_eq!(encode_catalog(CATALOG).unwrap(), COMPACT);
    for bad in [
        include_bytes!("fixtures/ros_catalog/malformed.json").as_slice(),
        include_bytes!("fixtures/ros_catalog/unknown-root-field.json"),
        include_bytes!("fixtures/ros_catalog/unknown-clock-field.json"),
    ] {
        assert!(!decode_catalog(bad));
    }
    for line in include_str!("fixtures/ros_command/invalid.jsonl").lines() {
        assert_eq!(decode_command(line.as_bytes()), None, "{line}");
    }
    for line in COMMANDS.lines() {
        assert!(valid_command(line.as_bytes()), "{line}");
    }
    let command = decode_command(COMMANDS.lines().nth(3).unwrap().as_bytes()).unwrap();
    assert_eq!(command.kind, CommandKind::Takeover);
    assert_eq!(command.expected_lease_epoch, Some(42));
    assert_eq!(command.grant_id, Some(9007199254740993));
    let release = decode_command(COMMANDS.lines().nth(4).unwrap().as_bytes()).unwrap();
    assert_eq!(release.grant_id, Some(u64::MAX));
    assert_eq!(release.expected_lease_epoch, None);
    let encoded = encode_command("release", "null", "18446744073709551615", "test").unwrap();
    assert_eq!(encoded,br#"{"kind":"release","expected_lease_epoch":null,"grant_id":18446744073709551615,"expected_broadcast_identity":"test"}"#);
    let decoded = decode_command(&encoded).unwrap();
    assert!(targets(&decoded, "test"));
    assert!(!targets(&decoded, "other"));
    for line in include_str!("fixtures/ros_lease/invalid.jsonl").lines() {
        assert_eq!(decode_lease(line.as_bytes()), None, "{line}");
    }
    for line in LEASES.lines() {
        let lease = decode_lease(line.as_bytes()).unwrap();
        assert_eq!(lease.changed_at, u64::MAX);
        assert_eq!(lease.grant_id, 9007199254740994);
        assert_eq!(lease.owner, 3159282601090220207);
        assert_eq!(
            status_lease(format!(r#"{{"lease":{line}}}"#).as_bytes()),
            Some(lease)
        );
    }
    let line = LEASES.lines().next().unwrap().as_bytes();
    assert_eq!(encode_lease(&decode_lease(line).unwrap()).unwrap(), line);
    let stop = decode_motion(STOP).unwrap();
    assert_eq!(stop.lease_epoch, 0x0102030405060708);
    assert_eq!(stop.grant_id, 0x090a0b0c0d0e0f10);
    assert_eq!(stop.cdr, zero_twist_payload());
    assert_eq!(
        encode_motion(stop.lease_epoch, stop.grant_id, &stop.cdr).unwrap(),
        STOP
    );
    assert_eq!(encode_motion(stop.lease_epoch, 0, &stop.cdr), None);
    let mut zero_grant = STOP.to_vec();
    zero_grant[8..16].fill(0);
    assert_eq!(decode_motion(&zero_grant), None);
}

#[test]
fn limits_and_mutations() {
    let lease = LEASES.lines().next().unwrap();
    let command = COMMANDS.lines().next().unwrap();
    let mut parity = Vec::new();
    for (sample, limit, check) in [
        (COMPACT, 1048576, decode_catalog as fn(&[u8]) -> bool),
        (command.as_bytes(), 1048576, valid_command),
        (lease.as_bytes(), 1048576, |b| decode_lease(b).is_some()),
    ] {
        let mut padded = sample.to_vec();
        padded.resize(limit, b' ');
        assert!(check(&padded));
        padded.push(b' ');
        assert!(!check(&padded));
        for i in 0..sample.len() {
            assert!(!check(&sample[..i]), "cut at {i}");
            let mut mutated = sample.to_vec();
            mutated[i] ^= 1;
            parity.push(u8::from(check(&mutated)));
            mutated[i] = 255;
            assert!(!check(&mutated));
        }
        assert!(!check(&[sample, b"x"].concat()));
    }
    // The WASM suite repeats each mutation in order, including mutations
    // that still name valid topics, hashes and operator identities.
    std::fs::write(".tmp/crates/ros_catalog/mutations.bin", parity).unwrap();
    for token in [
        "9007199254740992",
        "-0",
        "0.0",
        "1e1",
        "01",
        "null",
        r#""0""#,
    ] {
        let text = std::str::from_utf8(COMPACT)
            .unwrap()
            .replace("\"capacity\":0", &format!("\"capacity\":{token}"));
        assert!(!decode_catalog(text.as_bytes()), "{token}");
    }
    for extension in [
        "[1,]",
        "[}",
        "{\"x\":}",
        "true false",
        "1e+",
        "{\"x\":0,}",
        "\"\\ud800\"",
    ] {
        let text = format!("{},\"future\":{extension}}}", &lease[..lease.len() - 1]);
        assert_eq!(decode_lease(text.as_bytes()), None);
    }
    assert!(!valid_command(br#"{"kind":"claim","ki\u006ed":"estop"}"#));
    for n in 0..21 {
        assert_eq!(decode_motion(&STOP[..n]), None);
    }
    assert_eq!(decode_motion(&vec![0; 65553]), None);
}

#[test]
fn no_memory_is_refusal() {
    assert!(!fail_alloc::without_heap(|| decode_catalog(COMPACT)));
    assert_eq!(fail_alloc::without_heap(|| decode_motion(STOP)), None);
    let cmd = COMMANDS.lines().next().unwrap().as_bytes();
    assert_eq!(fail_alloc::without_heap(|| decode_command(cmd)), None);
    let lease = LEASES.lines().next().unwrap().as_bytes();
    assert_eq!(fail_alloc::without_heap(|| decode_lease(lease)), None);
    assert_eq!(
        fail_alloc::without_heap(|| dds_topic_name("/chatter")),
        None
    );
    let mut index = schema_index();
    assert_eq!(
        fail_alloc::without_heap(|| index_source(
            &mut index,
            "pkg/msg/A.msg",
            "pkg/msg/A",
            "bool a"
        )),
        Err(SourceError::OutOfMemory)
    );
    assert_eq!(
        fail_alloc::without_heap(|| index_source(
            &mut index,
            "pkg/msg/A.idl",
            "pkg/msg/A",
            "struct A { boolean a; };"
        )),
        Err(SourceError::OutOfMemory)
    );
}

#[test]
fn workspace() {
    let mut index = schema_index();
    let mut expected = String::new();
    for (name, body) in [
        (
            "Point",
            include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Point.msg"),
        ),
        (
            "Quaternion",
            include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Quaternion.msg"),
        ),
    ] {
        let path = format!("share/geometry_msgs/msg/{name}.msg");
        let ty = type_name_for_path(&path).unwrap();
        assert_eq!(ty, format!("geometry_msgs/msg/{name}"));
        index_source(&mut index, &path, &ty, body).unwrap();
        if !expected.is_empty() {
            expected.push_str("\n===\n");
        }
        expected.push_str(&format!("{ty}\n{body}"));
    }
    let pose = include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Pose.msg");
    assert_eq!(
        references_for(&index, "geometry_msgs/msg/Pose", pose).unwrap(),
        expected
    );
    let mut index = schema_index();
    for (ty, body) in [("A", "B[] sub"), ("B", "C child"), ("C", "bool value")] {
        index_source(&mut index, "", &format!("p/msg/{ty}"), body).unwrap();
    }
    assert_eq!(
        references_for(&index, "other/msg/Root", "p/A x\np/C y").unwrap(),
        "p/msg/C\nbool value\n===\np/msg/B\nC child\n===\np/msg/A\nB[] sub"
    );
    assert_eq!(references_for(&index, "p/msg/C", "A parent"), None);
    assert_eq!(references_for(&index, "p/msg/A", "A self"), None);
    assert_eq!(
        references_for_deps(&index, "other/msg/Root", "p/msg/A\np/msg/C\n").unwrap(),
        "p/msg/C\nbool value\n===\np/msg/B\nC child\n===\np/msg/A\nB[] sub"
    );
    let mut header_index = schema_index();
    index_source(
        &mut header_index,
        "share/std_msgs/msg/Header.msg",
        "std_msgs/msg/Header",
        "string frame_id\n",
    )
    .unwrap();
    assert_eq!(
        references_for(
            &header_index,
            "sensor_msgs/msg/Image",
            "string COLOR=\"#ff0000\" # comment\nstd_msgs/Header header\n",
        )
        .unwrap(),
        "std_msgs/msg/Header\nstring frame_id\n"
    );
    let mut humble = schema_index();
    index_source(&mut humble, "", "pkg/action/Go_Goal", "pkg/Item item\n").unwrap();
    index_source(
        &mut humble,
        "share/pkg/msg/Item.msg",
        "pkg/msg/Item",
        "uint32 id\n",
    )
    .unwrap();
    index_source(
        &mut humble,
        "share/pkg/srv/Foo.srv",
        "pkg/srv/Foo",
        "pkg/Item item\n---\nbool ok\n",
    )
    .unwrap();
    index_source(
        &mut humble,
        "share/pkg/srv/Foo_Request.msg",
        "pkg/srv/Foo_Request",
        "pkg/Item item\n",
    )
    .unwrap();
    index_source(
        &mut humble,
        "share/pkg/srv/Foo_Response.msg",
        "pkg/srv/Foo_Response",
        "bool ok\n",
    )
    .unwrap();
    assert_eq!(
        file_references(
            &humble,
            "share/pkg/srv/Foo_Request.msg",
            "pkg/srv/Foo_Request"
        )
        .unwrap(),
        "pkg/msg/Item\nuint32 id\n"
    );
    assert_eq!(
        file_references(&humble, "share/pkg/srv/Foo.srv", "pkg/srv/Foo").unwrap(),
        "pkg/msg/Item\nuint32 id\n"
    );
    assert_eq!(
        file_references(&humble, "", "pkg/action/Go_Goal").unwrap(),
        "pkg/msg/Item\nuint32 id\n"
    );
    assert_eq!(
        type_name_for_path("share/p/idl/Test.idl").as_deref(),
        Some("p/msg/Test")
    );
    assert!(prefer_source("Test.idl", "Test.msg"));
}

#[test]
fn rpc_and_names() {
    assert_eq!(dds_topic_name("/cmd_vel").as_deref(), Some("rt/cmd_vel"));
    assert_eq!(ros_topic_name("rt/cmd_vel").as_deref(), Some("/cmd_vel"));
    assert_eq!(
        dds_type_name("std_msgs/msg/String").as_deref(),
        Some("std_msgs::msg::dds_::String_")
    );
    assert_eq!(
        service_endpoint("rq/demoRequest"),
        Some(("/demo".into(), ServiceKind::Request))
    );
    assert_eq!(
        action_endpoint("rt/rq/move/_action/send_goalRequest"),
        Some(("/move".into(), ActionKind::SendGoal))
    );
    let mask = locator(0, locator_kind(true, 16), true);
    assert!(shm_only(true, mask));
    assert!(!warn(true, true, mask, 0));
    assert!(!shm_only(true, locator(mask, LocatorKind::Udpv6, true)));
    let guid: [u8; 16] = std::array::from_fn(|i| i as u8);
    let identity = sample_identity(&guid, 0x0102030405060708).unwrap();
    assert_eq!(identity[..16], guid);
    assert_eq!(identity[16..], [4, 3, 2, 1, 8, 7, 6, 5]);
    assert!(matches_reply(&identity, &identity));
    assert!(!matches_reply(&identity, &identity[..23]));
    assert!(in_band_header(&[1, 16]));
    assert!(!in_band_header(&[1, 15]));
    let wire = encapsulate(&STOP[16..], &guid).unwrap();
    assert_eq!(wire, [&STOP[16..20], &guid, &STOP[20..]].concat());
    assert_eq!(request_header(&wire), Some(guid));
    assert_eq!(strip_header(&wire, &guid).unwrap(), &STOP[16..]);
    for i in 0..20 {
        assert_eq!(request_header(&wire[..i]), None);
    }
    for i in 0..16 {
        let mut other = guid;
        other[i] ^= 1;
        assert_eq!(strip_header(&wire, &other), None);
    }
}

#[test]
fn jazzy_twist() {
    let line = include_str!("fixtures/ros_cdr/jazzy/official/captures.jsonl")
        .lines()
        .find(|line| line.contains("\"geometry_msgs/msg/Twist\""))
        .unwrap();
    let hex = line
        .split_once("\"hex\": \"")
        .unwrap()
        .1
        .split_once('"')
        .unwrap()
        .0;
    let cdr: Vec<_> = (0..hex.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
        .collect();
    let frame = [&STOP[..16], &cdr].concat();
    assert_eq!(
        encode_motion(0x0102030405060708, 0x090a0b0c0d0e0f10, &cdr).unwrap(),
        frame
    );
    let decoded = decode_motion(&frame).unwrap();
    assert_eq!(decoded.grant_id, 0x090a0b0c0d0e0f10);
    assert_eq!(decoded.cdr, cdr);
}

#[test]
fn collection_and_depth_boundaries() {
    let doc = std::str::from_utf8(COMPACT).unwrap();
    let lease = LEASES.lines().next().unwrap();
    for (extra, valid) in [(0, true), (1, false)] {
        let profiles = vec!["\"q\""; 4096 + extra].join(",");
        let text = doc.replace("[\"reliable\"]", &format!("[{profiles}]"));
        assert_eq!(decode_catalog(text.as_bytes()), valid);
        let text = doc.replace("/chatter", &("é".repeat(2048) + &"a".repeat(extra)));
        assert_eq!(decode_catalog(text.as_bytes()), valid);
        let field = doc
            .split_once("\"fields\":[")
            .unwrap()
            .1
            .split_once(']')
            .unwrap()
            .0;
        let fields = vec![field; 512 + extra].join(",");
        let reference = format!(r#"{{"type_name":"p/msg/B","fields":[{fields}]}}"#);
        let nested = doc.replace(
            "\"referenced_type_descriptions\":[]",
            &format!("\"referenced_type_descriptions\":[{reference}]"),
        );
        assert_eq!(decode_catalog(nested.as_bytes()), valid);
        let text = format!(
            "{},\"future\":{}0{}}}",
            &lease[..lease.len() - 1],
            "[".repeat(126 + extra),
            "]".repeat(126 + extra)
        );
        assert_eq!(decode_lease(text.as_bytes()).is_some(), valid);
    }
}

#[test]
fn longest_closure() {
    let mut index = schema_index();
    for n in 0..=512 {
        let body = if n == 512 {
            "bool flag".into()
        } else {
            format!("N{:03} child", n + 1)
        };
        index_source(&mut index, "", &format!("p/msg/N{n:03}"), &body).unwrap();
    }
    let refs = references_for(&index, "p/msg/Root", "N001 root").unwrap();
    assert_eq!(refs.split("\n===\n").count(), 512);
    assert_eq!(references_for(&index, "p/msg/Root", "N000 root"), None);
}

#[test]
fn clear_estop_requires_current_epoch() {
    let state = initial(5000);
    let stopped = apply(
        state,
        CommandKind::Estop,
        "admin",
        7,
        Some(7),
        true,
        None,
        None,
        &[],
        10,
    )
    .unwrap();
    assert!(stopped.accepted && stopped.state.estop && stopped.emit_zero_twist);
    for epoch in [None, Some(state.lease_epoch)] {
        let refused = apply(
            stopped.state,
            CommandKind::ClearEstop,
            "admin",
            7,
            Some(7),
            true,
            epoch,
            None,
            &[],
            11,
        )
        .unwrap();
        assert!(!refused.accepted && !refused.state_changed && !refused.emit_zero_twist);
        assert!(refused.state == stopped.state);
    }
    let cleared = apply(
        stopped.state,
        CommandKind::ClearEstop,
        "admin",
        7,
        Some(7),
        true,
        Some(stopped.state.lease_epoch),
        None,
        &[],
        11,
    )
    .unwrap();
    assert!(cleared.accepted && cleared.state_changed && !cleared.state.estop);
}

#[test]
fn heartbeat_and_release_require_owning_rank_even_with_winning_grant() {
    let held = apply(
        initial(5000),
        CommandKind::Claim,
        "driver",
        5,
        Some(7),
        true,
        Some(0),
        Some(11),
        &[],
        10,
    )
    .unwrap();
    assert!(held.accepted && held.state.owner_rank == 5 && held.state.grant_id == 11);
    for other_rank in [3u8, 7u8] {
        for kind in [CommandKind::Heartbeat, CommandKind::Release] {
            let refused = apply(
                held.state,
                kind,
                "driver",
                other_rank,
                Some(7),
                true,
                Some(held.state.lease_epoch),
                Some(11),
                &[],
                20,
            )
            .unwrap();
            assert!(!refused.accepted && !refused.state_changed && !refused.emit_zero_twist);
            assert!(refused.state == held.state);
        }
    }
    let renewed = apply(
        held.state,
        CommandKind::Heartbeat,
        "driver",
        5,
        Some(7),
        true,
        Some(held.state.lease_epoch),
        Some(11),
        &[],
        20,
    )
    .unwrap();
    assert!(renewed.accepted && renewed.state.last_heartbeat == 20);
    let released = apply(
        renewed.state,
        CommandKind::Release,
        "driver",
        5,
        Some(7),
        true,
        Some(renewed.state.lease_epoch),
        Some(11),
        &[],
        25,
    )
    .unwrap();
    assert!(released.accepted && released.emit_zero_twist && released.state.owner == 0);
}
