use ros_schema::{
    canonical_json_msg, catalog_round_trip_text, hash_canonical_text, hash_msg_text,
    parse_action_text, parse_srv_text,
};

fn golden() -> [(&'static str, &'static str, &'static str); 3] {
    [
        (
            "std_msgs/msg/String",
            "string data\n",
            "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18",
        ),
        (
            "geometry_msgs/msg/Pose",
            "Point position\nQuaternion orientation\n",
            "RIHS01_d501954e9476cea2996984e812054b68026ae0bfae789d9a10b23daf35cc90fa",
        ),
        ("sensor_msgs/msg/Range", "", ""),
    ]
}

#[test]
fn official_hashes_and_comment_whitespace_normalization() {
    let (name, source, expected) = golden()[0];
    assert_eq!(hash_msg_text(name, source), expected);
    let mutated = "\n# injected comment\n  string   data   # trailing comment\n";
    assert_eq!(hash_msg_text(name, mutated), expected);
    let pose = golden()[1];
    assert_eq!(
        hash_msg_text(pose.0, pose.1),
        "RIHS01_0b8f74a2a5f29caeaf44e820dfe9724509796d4cd7ed487f45d98d015564c448"
    );
    assert_eq!(
        hash_canonical_text(include_str!(
            "../rattle/ros_schema/fixtures/jazzy/canonical/geometry_msgs_Pose.json"
        )),
        pose.2
    );
}

#[test]
fn malformed_and_bounds_fail_closed() {
    assert!(
        hash_msg_text(
            "std_msgs/msg/String",
            "string data\n".repeat(200_000).as_str()
        )
        .is_empty()
    );
    assert!(hash_msg_text("std_msgs/msg/String", "string[<=] data\n").is_empty());
    assert!(
        hash_msg_text(
            "std_srvs/srv/SetBool",
            "bool data\n---\nbool success\n---\n"
        )
        .is_empty()
    );
}

#[test]
fn truncation_mutations_never_panic() {
    let input = b"uint32 width\nuint8[] data\n# comment\n";
    for end in 0..=input.len() {
        let text = std::str::from_utf8(&input[..end]).unwrap();
        let _ = hash_msg_text("sensor_msgs/msg/Image", text);
    }
}

#[test]
fn canonical_json_is_stable_and_excludes_defaults() {
    let json = canonical_json_msg("std_msgs/msg/String", "string data # comment\n");
    assert!(json.contains("\"type_name\": \"std_msgs/msg/String\""));
    assert!(json.contains("\"name\": \"data\""));
    assert!(!json.contains("default_value"));
}

#[test]
fn official_package_corpus_and_humble_negative_control() {
    let cases = [
        (
            "std_msgs/msg/String",
            "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18",
            include_str!("../rattle/ros_schema/fixtures/jazzy/canonical/std_msgs_String.json"),
        ),
        (
            "geometry_msgs/msg/Pose",
            "RIHS01_d501954e9476cea2996984e812054b68026ae0bfae789d9a10b23daf35cc90fa",
            include_str!("../rattle/ros_schema/fixtures/jazzy/canonical/geometry_msgs_Pose.json"),
        ),
        (
            "sensor_msgs/msg/Image",
            "RIHS01_d31d41a9a4c4bc8eae9be757b0beed306564f7526c88ea6a4588fb9582527d47",
            include_str!("../rattle/ros_schema/fixtures/jazzy/canonical/sensor_msgs_Image.json"),
        ),
        (
            "nav_msgs/msg/Odometry",
            "RIHS01_3cc97dc7fb7502f8714462c526d369e35b603cfc34d946e3f2eda2766dfec6e0",
            include_str!("../rattle/ros_schema/fixtures/jazzy/canonical/nav_msgs_Odometry.json"),
        ),
        (
            "tf2_msgs/msg/TFMessage",
            "RIHS01_e369d0f05a23ae52508854b66f6aa0437f3449d652e8cbf22d5abe85d020f087",
            include_str!("../rattle/ros_schema/fixtures/jazzy/canonical/tf2_msgs_TFMessage.json"),
        ),
        (
            "std_srvs/srv/SetBool",
            "RIHS01_abe9e4bb6b41b40e6789712c00ec8871923e089af3f667a79992a428cff2da0a",
            include_str!("../rattle/ros_schema/fixtures/jazzy/canonical/std_srvs_SetBool.json"),
        ),
        (
            "rcl_interfaces/msg/Parameter",
            "RIHS01_ddfe6442cffc462317adb5c92536a7b6dd55858c5c3e1e328165a6b73c2831af",
            include_str!(
                "../rattle/ros_schema/fixtures/jazzy/canonical/rcl_interfaces_Parameter.json"
            ),
        ),
        (
            "action_msgs/msg/GoalInfo",
            "RIHS01_6398fe763154554353930716b225947f93b672f0fb2e49fdd01bb7a7e37933e9",
            include_str!("../rattle/ros_schema/fixtures/jazzy/canonical/action_msgs_GoalInfo.json"),
        ),
    ];
    for (name, expected, canonical) in cases {
        assert_eq!(hash_canonical_text(canonical), expected, "{name}");
    }
    let jazzy =
        include_str!("../rattle/ros_schema/fixtures/jazzy/canonical/sensor_msgs_Range.json");
    let humble =
        include_str!("../rattle/ros_schema/fixtures/humble/canonical/sensor_msgs_Range.json");
    assert_ne!(hash_canonical_text(jazzy), hash_canonical_text(humble));
}

#[test]
fn catalog_round_trip_is_canonical() {
    assert!(catalog_round_trip_text(
        "std_msgs/msg/String",
        "string data\n",
        1
    ));
    assert!(catalog_round_trip_text(
        "geometry_msgs/msg/Pose",
        "Point position\nQuaternion orientation\n",
        7
    ));
    assert!(!catalog_round_trip_text(
        "std_msgs/msg/String",
        "string[<=] data\n",
        1
    ));
}

#[test]
fn service_and_action_dividers_are_structural() {
    assert!(parse_srv_text(
        "std_srvs/srv/SetBool",
        "bool data\n---\nbool success\nstring message\n"
    ));
    assert!(!parse_srv_text(
        "std_srvs/srv/SetBool",
        "bool data\n---\nbool success\n---\n"
    ));
    assert!(parse_action_text(
        "example/action/DoThing",
        "int32 goal\n---\nbool result\n---\nstring feedback\n"
    ));
    assert!(!parse_action_text(
        "example/action/DoThing",
        "int32 goal\n---\nbool result\n"
    ));
}
