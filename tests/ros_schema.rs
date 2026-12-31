use ros_schema::{
    canonical_json_msg, canonical_json_with_references_text, catalog_round_trip_escaped_text,
    catalog_round_trip_multi_text, catalog_round_trip_populated_text, catalog_round_trip_text,
    catalog_round_trip_with_references_text, hash_action_text, hash_canonical_text, hash_msg_text,
    hash_msg_with_references_text, hash_srv_text, json_schema_with_references_text,
    parse_action_text, parse_action_wrappers_text, parse_idl_text, parse_msg_text, parse_srv_text,
    parse_srv_wrappers_text,
};
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::ptr;

struct FailAlloc;

thread_local! {
    static FAIL_ALLOCATIONS: Cell<bool> = const { Cell::new(false) };
}

unsafe impl GlobalAlloc for FailAlloc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if FAIL_ALLOCATIONS.with(Cell::get) {
            ptr::null_mut()
        } else {
            unsafe { System.alloc(layout) }
        }
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        unsafe {
            System.dealloc(pointer, layout);
        }
    }
}

#[global_allocator]
static ALLOCATOR: FailAlloc = FailAlloc;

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
    assert!(hash_msg_text(pose.0, pose.1).is_empty());
    assert_eq!(
        hash_canonical_text(include_str!(
            "../rattle/ros_schema/fixtures/jazzy/canonical/geometry_msgs_Pose.json"
        )),
        pose.2
    );
    let refs = format!(
        "geometry_msgs/msg/Point\n{}\n===\ngeometry_msgs/msg/Quaternion\n{}",
        include_str!("../rattle/ros_schema/fixtures/jazzy/official/geometry_msgs/msg/Point.msg"),
        include_str!(
            "../rattle/ros_schema/fixtures/jazzy/official/geometry_msgs/msg/Quaternion.msg"
        ),
    );
    assert_eq!(hash_msg_with_references_text(pose.0, pose.1, &refs), pose.2);
    let extra_refs = format!(
        "{}\n===\n{}\n===\nstd_msgs/msg/String\nstring data\n",
        refs.split("\n===\n").next().unwrap(),
        refs.split("\n===\n").nth(1).unwrap(),
    );
    assert!(hash_msg_with_references_text(pose.0, pose.1, &extra_refs).is_empty());
    let cycle_refs = "example/msg/A\nexample/msg/B b\n===\nexample/msg/B\nexample/msg/C c\n===\nexample/msg/C\nexample/msg/A a\n";
    assert!(
        hash_msg_with_references_text("example/msg/Root", "example/msg/A a\n", cycle_refs)
            .is_empty()
    );
    let chain_refs = "example/msg/A\nexample/msg/B b\n===\nexample/msg/B\nexample/msg/C c\n===\nexample/msg/C\nexample/msg/D d\n===\nexample/msg/D\nexample/msg/E e\n===\nexample/msg/E\nexample/msg/F f\n===\nexample/msg/F\nexample/msg/G g\n===\nexample/msg/G\nexample/msg/H h\n===\nexample/msg/H\nuint32 value\n";
    assert!(
        !hash_msg_with_references_text("example/msg/Root", "example/msg/A a\n", chain_refs)
            .is_empty()
    );
    let long_cycle_refs = "example/msg/A\nexample/msg/B b\n===\nexample/msg/B\nexample/msg/C c\n===\nexample/msg/C\nexample/msg/D d\n===\nexample/msg/D\nexample/msg/E e\n===\nexample/msg/E\nexample/msg/F f\n===\nexample/msg/F\nexample/msg/G g\n===\nexample/msg/G\nexample/msg/H h\n===\nexample/msg/H\nexample/msg/A a\n";
    assert!(
        hash_msg_with_references_text("example/msg/Root", "example/msg/A a\n", long_cycle_refs)
            .is_empty()
    );
    let mut too_many_refs = String::new();
    for index in 0..513 {
        too_many_refs.push_str(&format!(
            "example/msg/Ref{index}\nuint32 value\n{}",
            if index == 512 { "" } else { "\n===\n" }
        ));
    }
    assert!(
        hash_msg_with_references_text("example/msg/Root", "uint32 value\n", &too_many_refs)
            .is_empty()
    );
}

#[test]
fn sha256_padding_covers_second_block_without_allocation() {
    let input = "x".repeat(56);
    assert_eq!(
        hash_canonical_text(&input),
        "RIHS01_04c26261370ee7541549d16dee320c723e3fd14671e66a099afe0a377c16888e"
    );
}

#[test]
fn bounded_parser_fails_closed_when_allocator_refuses_memory() {
    FAIL_ALLOCATIONS.with(|value| value.set(true));
    let result = hash_msg_text("example/msg/Oom", "string data\n");
    FAIL_ALLOCATIONS.with(|value| value.set(false));
    assert!(result.is_empty());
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
    let schema = ros_schema::json_schema_text("sensor_msgs/msg/Image", "uint8[] data\n");
    assert!(schema.contains("\"data\":{\"type\":\"array\""));
    assert!(schema.contains("\"items\":{\"type\":\"integer\"}"));
    let wide_integer_schema = ros_schema::json_schema_text(
        "example/msg/WideIntegers",
        "int64 signed\nuint64 unsigned\n",
    );
    assert!(wide_integer_schema.contains("\"signed\":{\"type\":\"string\"}"));
    assert!(wide_integer_schema.contains("\"unsigned\":{\"type\":\"string\"}"));
    let pose_refs = "geometry_msgs/msg/Point\nfloat64 x\nfloat64 y\nfloat64 z\n===\ngeometry_msgs/msg/Quaternion\nfloat64 x\nfloat64 y\nfloat64 z\nfloat64 w\n";
    let pose_schema = json_schema_with_references_text(
        "geometry_msgs/msg/Pose",
        "Point position\nQuaternion orientation\n",
        pose_refs,
    );
    assert!(pose_schema.contains("\"$defs\":{\"geometry_msgs/msg/Point\""));
    assert!(pose_schema.contains("\"$ref\":\"#/$defs/geometry_msgs~1msg~1Point\""));
}

#[test]
fn parser_matches_char_empty_defaults_and_bounded_strings() {
    assert_eq!(
        hash_msg_text("std_msgs/msg/Char", "char data\n"),
        "RIHS01_3ad2d04dd29ba19d04b16659afa3ccaedd691914b02a64e82e252f2fa6a586a9"
    );
    assert_eq!(
        hash_msg_text("std_msgs/msg/Empty", ""),
        "RIHS01_20b625256f32d5dbc0d04fee44f43c41e51c70d3502f84b4a08e7a9c26a96312"
    );
    assert_eq!(
        hash_msg_text(
            "geometry_msgs/msg/Quaternion",
            "float64 x 0.0\nfloat64 y 0.0\nfloat64 z 0.0\nfloat64 w 1.0\n"
        ),
        "RIHS01_8a765f66778c8ff7c8ab94afcc590a2ed5325a1d9a076ffff38fbce36f458684"
    );
    let bounded = canonical_json_msg("example/msg/Bounded", "string<=10[<=5] names\n");
    assert!(bounded.contains("\"type_id\": 117"));
    assert!(bounded.contains("\"capacity\": 5"));
    assert!(bounded.contains("\"string_capacity\": 10"));
    assert!(hash_msg_text("example/msg/Bounded", "string<=10 name\n").starts_with("RIHS01_"));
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
        (
            "rcl_interfaces/msg/ParameterDescriptor",
            "RIHS01_52175dbfda6c51153101d33d2a9da05743f66f02d5ab2ca9ec4709b46b73d704",
            include_str!(
                "../rattle/ros_schema/fixtures/jazzy/canonical/rcl_interfaces_ParameterDescriptor.json"
            ),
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
    assert!(parse_msg_text(
        "sensor_msgs/msg/Range",
        include_str!("../rattle/ros_schema/fixtures/jazzy/official/sensor_msgs/msg/Range.msg")
    ));
    assert!(parse_msg_text(
        "sensor_msgs/msg/Range",
        include_str!("../rattle/ros_schema/fixtures/humble/official/sensor_msgs/msg/Range.msg")
    ));
}

#[test]
fn official_action_source_hash_matches_jazzy_fixture() {
    let action = include_str!(
        "../rattle/ros_schema/fixtures/jazzy/official/tf2_msgs/action/LookupTransform.action"
    );
    let references = format!(
        "builtin_interfaces/msg/Duration\n{}\n===\nbuiltin_interfaces/msg/Time\n{}\n===\ngeometry_msgs/msg/Quaternion\n{}\n===\ngeometry_msgs/msg/Transform\n{}\n===\ngeometry_msgs/msg/TransformStamped\n{}\n===\ngeometry_msgs/msg/Vector3\n{}\n===\nservice_msgs/msg/ServiceEventInfo\n{}\n===\nstd_msgs/msg/Header\n{}\n===\ntf2_msgs/msg/TF2Error\n{}\n===\nunique_identifier_msgs/msg/UUID\n{}",
        include_str!(
            "../rattle/ros_schema/fixtures/jazzy/official/builtin_interfaces/msg/Duration.msg"
        ),
        include_str!(
            "../rattle/ros_schema/fixtures/jazzy/official/builtin_interfaces/msg/Time.msg"
        ),
        include_str!(
            "../rattle/ros_schema/fixtures/jazzy/official/geometry_msgs/msg/Quaternion.msg"
        ),
        include_str!(
            "../rattle/ros_schema/fixtures/jazzy/official/geometry_msgs/msg/Transform.msg"
        ),
        include_str!(
            "../rattle/ros_schema/fixtures/jazzy/official/geometry_msgs/msg/TransformStamped.msg"
        ),
        include_str!("../rattle/ros_schema/fixtures/jazzy/official/geometry_msgs/msg/Vector3.msg"),
        include_str!(
            "../rattle/ros_schema/fixtures/jazzy/official/service_msgs/msg/ServiceEventInfo.msg"
        ),
        include_str!("../rattle/ros_schema/fixtures/jazzy/official/std_msgs/msg/Header.msg"),
        include_str!("../rattle/ros_schema/fixtures/jazzy/official/tf2_msgs/msg/TF2Error.msg"),
        include_str!(
            "../rattle/ros_schema/fixtures/jazzy/official/unique_identifier_msgs/msg/UUID.msg"
        ),
    );
    assert_eq!(
        hash_action_text("tf2_msgs/action/LookupTransform", action, &references),
        "RIHS01_0b8adf6bc0b5958879e3265b41a457e03558fe523890a81252c70eba97a82c5d"
    );
}

#[test]
fn official_parser_hashes_match_across_jazzy_and_humble() {
    let jazzy_string =
        include_str!("../rattle/ros_schema/fixtures/jazzy/official/std_msgs/msg/String.msg");
    let humble_string =
        include_str!("../rattle/ros_schema/fixtures/humble/official/std_msgs/msg/String.msg");
    assert_eq!(
        hash_msg_text("std_msgs/msg/String", jazzy_string),
        hash_msg_text("std_msgs/msg/String", humble_string)
    );

    let jazzy_pose_refs = format!(
        "geometry_msgs/msg/Point\n{}\n===\ngeometry_msgs/msg/Quaternion\n{}",
        include_str!("../rattle/ros_schema/fixtures/jazzy/official/geometry_msgs/msg/Point.msg"),
        include_str!(
            "../rattle/ros_schema/fixtures/jazzy/official/geometry_msgs/msg/Quaternion.msg"
        ),
    );
    let humble_pose_refs = format!(
        "geometry_msgs/msg/Point\n{}\n===\ngeometry_msgs/msg/Quaternion\n{}",
        include_str!("../rattle/ros_schema/fixtures/humble/official/geometry_msgs/msg/Point.msg"),
        include_str!(
            "../rattle/ros_schema/fixtures/humble/official/geometry_msgs/msg/Quaternion.msg"
        ),
    );
    let jazzy_pose =
        include_str!("../rattle/ros_schema/fixtures/jazzy/official/geometry_msgs/msg/Pose.msg");
    let humble_pose =
        include_str!("../rattle/ros_schema/fixtures/humble/official/geometry_msgs/msg/Pose.msg");
    assert_eq!(
        hash_msg_with_references_text("geometry_msgs/msg/Pose", jazzy_pose, &jazzy_pose_refs),
        "RIHS01_d501954e9476cea2996984e812054b68026ae0bfae789d9a10b23daf35cc90fa"
    );
    assert_eq!(
        hash_msg_with_references_text("geometry_msgs/msg/Pose", humble_pose, &humble_pose_refs),
        "RIHS01_d501954e9476cea2996984e812054b68026ae0bfae789d9a10b23daf35cc90fa"
    );

    let jazzy_goal_refs = format!(
        "builtin_interfaces/msg/Time\n{}\n===\nunique_identifier_msgs/msg/UUID\n{}",
        include_str!(
            "../rattle/ros_schema/fixtures/jazzy/official/builtin_interfaces/msg/Time.msg"
        ),
        include_str!(
            "../rattle/ros_schema/fixtures/jazzy/official/unique_identifier_msgs/msg/UUID.msg"
        ),
    );
    let humble_goal_refs = format!(
        "builtin_interfaces/msg/Time\n{}\n===\nunique_identifier_msgs/msg/UUID\n{}",
        include_str!(
            "../rattle/ros_schema/fixtures/humble/official/builtin_interfaces/msg/Time.msg"
        ),
        include_str!(
            "../rattle/ros_schema/fixtures/humble/official/unique_identifier_msgs/msg/UUID.msg"
        ),
    );
    assert_eq!(
        hash_msg_with_references_text(
            "action_msgs/msg/GoalInfo",
            include_str!(
                "../rattle/ros_schema/fixtures/jazzy/official/action_msgs/msg/GoalInfo.msg"
            ),
            &jazzy_goal_refs
        ),
        "RIHS01_6398fe763154554353930716b225947f93b672f0fb2e49fdd01bb7a7e37933e9"
    );
    assert_eq!(
        hash_msg_with_references_text(
            "action_msgs/msg/GoalInfo",
            include_str!(
                "../rattle/ros_schema/fixtures/humble/official/action_msgs/msg/GoalInfo.msg"
            ),
            &humble_goal_refs
        ),
        "RIHS01_6398fe763154554353930716b225947f93b672f0fb2e49fdd01bb7a7e37933e9"
    );

    // The official rcl_interfaces descriptor exercises bounded sequences
    // from the Jazzy corpus while its nested range records stay in the same
    // parser and reference-resolution path.
    let descriptor_refs = format!(
        "rcl_interfaces/msg/FloatingPointRange\n{}\n===\nrcl_interfaces/msg/IntegerRange\n{}",
        include_str!(
            "../rattle/ros_schema/fixtures/jazzy/official/rcl_interfaces/msg/FloatingPointRange.msg"
        ),
        include_str!(
            "../rattle/ros_schema/fixtures/jazzy/official/rcl_interfaces/msg/IntegerRange.msg"
        ),
    );
    let descriptor_hash = hash_msg_with_references_text(
        "rcl_interfaces/msg/ParameterDescriptor",
        include_str!(
            "../rattle/ros_schema/fixtures/jazzy/official/rcl_interfaces/msg/ParameterDescriptor.msg"
        ),
        &descriptor_refs,
    );
    assert_eq!(
        descriptor_hash,
        "RIHS01_52175dbfda6c51153101d33d2a9da05743f66f02d5ab2ca9ec4709b46b73d704"
    );
    assert_eq!(
        canonical_json_with_references_text(
            "rcl_interfaces/msg/ParameterDescriptor",
            include_str!(
                "../rattle/ros_schema/fixtures/jazzy/official/rcl_interfaces/msg/ParameterDescriptor.msg"
            ),
            &descriptor_refs,
        ),
        include_str!(
            "../rattle/ros_schema/fixtures/jazzy/canonical/rcl_interfaces_ParameterDescriptor.json"
        )
    );

    assert!(parse_srv_text(
        "std_srvs/srv/SetBool",
        include_str!("../rattle/ros_schema/fixtures/jazzy/official/std_srvs/srv/SetBool.srv")
    ));
    assert!(parse_srv_text(
        "std_srvs/srv/SetBool",
        include_str!("../rattle/ros_schema/fixtures/humble/official/std_srvs/srv/SetBool.srv")
    ));
}

#[test]
fn catalog_round_trip_is_canonical() {
    assert!(catalog_round_trip_text(
        "std_msgs/msg/String",
        "string data\n",
        1
    ));
    assert!(!catalog_round_trip_text(
        "geometry_msgs/msg/Pose",
        "Point position\nQuaternion orientation\n",
        7
    ));
    let refs = format!(
        "geometry_msgs/msg/Point\n{}\n===\ngeometry_msgs/msg/Quaternion\n{}",
        include_str!("../rattle/ros_schema/fixtures/jazzy/official/geometry_msgs/msg/Point.msg"),
        include_str!(
            "../rattle/ros_schema/fixtures/jazzy/official/geometry_msgs/msg/Quaternion.msg"
        ),
    );
    assert!(catalog_round_trip_with_references_text(
        "geometry_msgs/msg/Pose",
        "Point position\nQuaternion orientation\n",
        &refs,
        7,
    ));
    let encoded_with_references = ros_schema::catalog_encode_with_references_text(
        "geometry_msgs/msg/Pose",
        "Point position\nQuaternion orientation\n",
        &refs,
        7,
    );
    assert!(encoded_with_references.contains("geometry_msgs/msg/Point"));
    assert!(ros_schema::catalog_decode_text(&encoded_with_references));
    assert!(!catalog_round_trip_text(
        "std_msgs/msg/String",
        "string[<=] data\n",
        1
    ));
    assert!(catalog_round_trip_multi_text(
        "std_msgs/msg/String",
        "string data\n",
        "std_msgs/msg/Bool",
        "bool data\n",
        2,
    ));
    assert!(catalog_round_trip_multi_text(
        "geometry_msgs/msg/Quaternion",
        "float64 x 0.0\nfloat64 y 0.0\nfloat64 z 0.0\nfloat64 w 1.0\n",
        "std_msgs/msg/String",
        "string data\n",
        4,
    ));
    assert!(catalog_round_trip_populated_text(
        "std_msgs/msg/String",
        "string data\n",
        3,
    ));
    assert!(catalog_round_trip_escaped_text());
    assert!(!ros_schema::catalog_decode_text(
        "{\"version\":1,\"types\":[{\"type_name\":\"x\",\"type_hash\":\"RIHS01_bad\",\"definition\":{}}],\"topics\":[],\"services\":[],\"actions\":[],\"cameras\":[],\"qos_profiles\":[]}"
    ));
    assert!(!ros_schema::catalog_decode_text(
        "{\"version\":1,\"types\":[{\"type_name\":\"x\",\"type_hash\":\"RIHS01_bad\",\"definition\":{\"type_description\":{\"type_name\":\"x\",\"fields\":[oops]},\"referenced_type_descriptions\":[]}}],\"topics\":[],\"services\":[],\"actions\":[],\"cameras\":[],\"qos_profiles\":[]}"
    ));
    assert!(!ros_schema::catalog_decode_text(
        "{\"version\":1,\"types\":[{\"type_name\":\"x\",\"type_hash\":\"RIHS01_bad\",\"definition\":{\"type_description\":{\"type_name\":\"x\",\"fields\":[{\"name\":\"a\",\"type\":{\"type_id\":oops,\"capacity\":0,\"string_capacity\":0,\"nested_type_name\":\"\"}}]},\"referenced_type_descriptions\":[]}}],\"topics\":[],\"services\":[],\"actions\":[],\"cameras\":[],\"qos_profiles\":[]}"
    ));
    assert!(!ros_schema::catalog_decode_text(
        "{\"version\":1,\"types\":[{\"type_name\":\"x\",\"type_hash\":\"RIHS01_bad\",\"definition\":{\"type_description\":{\"type_name\":\"x\",\"fields\":[{\"name\":\"a\",\"type\":{\"type_id\":1 0,\"capacity\":0,\"string_capacity\":0,\"nested_type_name\":\"\"}}]},\"referenced_type_descriptions\":[]}}],\"topics\":[],\"services\":[],\"actions\":[],\"cameras\":[],\"qos_profiles\":[]}"
    ));
    assert!(!ros_schema::catalog_decode_text(
        "{\"version\":1,\"types\":[{\"type_name\":\"x\",\"type_hash\":\"RIHS01_bad\",\"definition\":{\"type_description\":{\"type_name\":\"x\",\"fields\":[{\"name\":\"a\",oops,\"b\",\"type\":{\"type_id\":17,\"capacity\":0,\"string_capacity\":0,\"nested_type_name\":\"\"}}]},\"referenced_type_descriptions\":[]}}],\"topics\":[],\"services\":[],\"actions\":[],\"cameras\":[],\"qos_profiles\":[]}"
    ));
    assert!(!ros_schema::catalog_decode_text(
        "{\"version\":1,\"types\":[{\"type_name\":\"x\",\"type_hash\":\"RIHS01_bad\",\"definition\":{\"type_description\":{\"type_name\":\"x\",oops,\"y\",\"fields\":[]},\"referenced_type_descriptions\":[]}}],\"topics\":[],\"services\":[],\"actions\":[],\"cameras\":[],\"qos_profiles\":[]}"
    ));
    assert!(!ros_schema::catalog_decode_text(
        "{\"version\":1,\"types\":[{\"type_name\":\"x\",\"type_hash\":\"RIHS01_bad\",\"definition\":{\"type_description\":{\"type_name\":\"x\",\"fields\":[{\"name\":\"a\",\"type\":{\"type_id\":017,\"capacity\":0,\"string_capacity\":0,\"nested_type_name\":\"\"}}]},\"referenced_type_descriptions\":[]}}],\"topics\":[],\"services\":[],\"actions\":[],\"cameras\":[],\"qos_profiles\":[]}"
    ));
    let compact_definition = canonical_json_msg("std_msgs/msg/String", "string data\n")
        .replace(": ", ":")
        .replace(", ", ",");
    let compact_catalog = format!(
        "{{\"version\":1,\"types\":[{{\"type_name\":\"std_msgs/msg/String\",\"type_hash\":\"{}\",\"definition\":{}}}],\"topics\":[],\"services\":[],\"actions\":[],\"cameras\":[],\"qos_profiles\":[]}}",
        hash_msg_text("std_msgs/msg/String", "string data\n"),
        compact_definition,
    );
    assert!(ros_schema::catalog_decode_text(&compact_catalog));
    assert!(!ros_schema::catalog_decode_text(
        "{\"version\":1,\"types\":[{\"type_name\":\"x\",\"type_hash\":\"RIHS01_bad\",\"definition\":{\"type_description\": {\"type_name\": oops, \"fields\": []}, \"referenced_type_descriptions\": []}}],\"topics\":[],\"services\":[],\"actions\":[],\"cameras\":[],\"qos_profiles\":[]}"
    ));
    assert!(!ros_schema::catalog_decode_text(
        "{\"version\":1,\"types\":[{\"type_name\":\"x\",\"type_hash\":\"RIHS01_bad\",\"definition\":{\"type_description\": {\"type_name\": \"x\", \"fields\": [{\"name\": \"x\", \"type\": {\"type_id\": 17, \"capacity\": 0, \"string_capacity\": 0, \"nested_type_name\": \"\"}}]}, \"referenced_type_descriptions\": []}}],\"topics\":[{\"name\":\"n\",\"type_name\":\"x\",\"type_hash\":\"h\",\"qos_profile\":\"reliable\",\"extra\":\"x\"}],\"services\":[],\"actions\":[],\"cameras\":[],\"qos_profiles\":[]}"
    ));
    let full_catalog = "{\"version\":3,\"types\":[],\"topics\":[{\"name\":\"/cam\",\"type_name\":\"sensor_msgs/msg/Image\",\"type_hash\":\"RIHS01_x\",\"qos_profile\":\"reliable\"}],\"services\":[{\"name\":\"/svc\",\"request_type\":\"std_srvs/srv/SetBool_Request\",\"response_type\":\"std_srvs/srv/SetBool_Response\",\"request_hash\":\"RIHS01_r\",\"response_hash\":\"RIHS01_s\"}],\"actions\":[{\"name\":\"/act\",\"goal_type\":\"example/action/DoThing_Goal\",\"result_type\":\"example/action/DoThing_Result\",\"feedback_type\":\"example/action/DoThing_Feedback\",\"goal_hash\":\"RIHS01_g\",\"result_hash\":\"RIHS01_r\",\"feedback_hash\":\"RIHS01_f\"}],\"cameras\":[{\"name\":\"cam\",\"track\":\"/cam.hang\",\"codec\":\"h264\",\"width\":640,\"height\":480}],\"qos_profiles\":[\"reliable\"]}";
    let canonical = ros_schema::catalog_encode_full_text(full_catalog);
    assert!(canonical.contains("\"topics\":[{\"name\":\"/cam\""));
    assert_eq!(
        ros_schema::catalog_decode_full_text(full_catalog),
        canonical
    );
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
    assert!(parse_srv_wrappers_text(
        "std_srvs/srv/SetBool",
        "bool data\n---\nbool success\nstring message\n"
    ));
    let service_refs = "builtin_interfaces/msg/Time\nint32 sec\nuint32 nanosec\n===\nservice_msgs/msg/ServiceEventInfo\nuint8 event_type\nbuiltin_interfaces/msg/Time stamp\nuint8[16] client_gid\nint64 sequence_number\n";
    assert_eq!(
        hash_srv_text(
            "std_srvs/srv/SetBool",
            "bool data\n---\nbool success\nstring message\n",
            service_refs,
        ),
        "RIHS01_abe9e4bb6b41b40e6789712c00ec8871923e089af3f667a79992a428cff2da0a"
    );
    assert!(parse_action_text(
        "example/action/DoThing",
        "int32 goal\n---\nbool result\n---\nstring feedback\n"
    ));
    assert!(parse_action_wrappers_text(
        "example/action/DoThing",
        "int32 goal\n---\nbool result\n---\nstring feedback\n"
    ));
    let action_refs = "builtin_interfaces/msg/Time\nint32 sec\nuint32 nanosec\n===\nservice_msgs/msg/ServiceEventInfo\nuint8 event_type\nbuiltin_interfaces/msg/Time stamp\nuint8[16] client_gid\nint64 sequence_number\n===\nunique_identifier_msgs/msg/UUID\nuint8[16] uuid\n";
    assert!(
        !hash_action_text(
            "example/action/DoThing",
            "int32 goal\n---\nbool result\n---\nstring feedback\n",
            action_refs,
        )
        .is_empty()
    );
    assert!(!parse_action_text(
        "example/action/DoThing",
        "int32 goal\n---\nbool result\n"
    ));
    assert!(parse_idl_text(
        "example/msg/Point",
        "module example { struct Point { double x; double y; }; };"
    ));
    assert!(parse_idl_text(
        "example/msg/Idl",
        "// struct in a comment\nmodule example { struct Idl { unsigned long count; octet bytes[4]; sequence<double> values; sequence<unsigned long> more; }; };"
    ));
    assert!(parse_idl_text(
        "example/msg/IdlBounded",
        "module example { struct IdlBounded { string<10> label; sequence<double, 4> values; geometry_msgs::msg::Point point; }; };"
    ));
    assert!(parse_idl_text(
        "sensor_msgs/msg/Image",
        "module sensor_msgs { module msg { typedef double double__36[36]; @verbatim(language=\"comment\") struct Image { sequence<uint8> data; sequence<string> labels; double__36 covariance; }; }; };"
    ));
    assert!(parse_idl_text(
        "unique_identifier_msgs/msg/UUID",
        "// struct before the declaration\nmodule unique_identifier_msgs { module msg { typedef uint8 uint8__16[16]; struct UUID { uint8__16 uuid; }; }; };"
    ));
    assert!(parse_idl_text(
        "example/msg/IdlExtra",
        "/* leading */ module example { typedef double Covariance[9]; @verbatim(language=\"comment;with:semicolon\") struct IdlExtra { @key boolean enabled; sequence<boolean> flags; Covariance covariance; // trailing\n }; };"
    ));
    assert!(parse_idl_text(
        "example/msg/Commented",
        "module example { @verbatim(language=\"comment\", text=\"Mirrors struct Foo { int x; }\") struct Commented { int32 value; }; };"
    ));
    assert!(parse_idl_text(
        "example/msg/CommentedAlias",
        "module example { @verbatim(language=\"comment\", text=\"construct a four-element alias\") typedef geometry_msgs::msg::Point geometry_msgs__msg__Point__4[4]; struct CommentedAlias { geometry_msgs__msg__Point__4 points; }; };"
    ));
    assert!(ros_schema::hash_idl_text(
        "example/msg/IdlExtra",
        "module example { typedef double Covariance[9]; struct IdlExtra { sequence<boolean> flags; Covariance covariance; }; };",
        ""
    )
    .starts_with("RIHS01_"));
    assert_eq!(
        ros_schema::hash_idl_text(
            "example/msg/Root",
            "module example { struct Root { geometry_msgs::msg::Point point; }; };",
            "geometry_msgs/msg/Point\nfloat64 x\nfloat64 y\nfloat64 z\n"
        ),
        "RIHS01_84ae195686f09abe8bd1c40370d6c2cd7ee72477ef84ea188b1b5305affb4fed"
    );
}

#[test]
fn official_sources_are_parsed_before_fixture_hashes() {
    let image =
        include_str!("../rattle/ros_schema/fixtures/jazzy/official/sensor_msgs/msg/Image.msg");
    assert!(ros_schema::parse_msg_text("sensor_msgs/msg/Image", image));
    let tf =
        include_str!("../rattle/ros_schema/fixtures/jazzy/official/tf2_msgs/msg/TFMessage.msg");
    assert!(ros_schema::parse_msg_text("tf2_msgs/msg/TFMessage", tf));
    let action = include_str!(
        "../rattle/ros_schema/fixtures/jazzy/official/tf2_msgs/action/LookupTransform.action"
    );
    assert!(parse_action_text("tf2_msgs/action/LookupTransform", action));
    assert!(parse_action_wrappers_text(
        "tf2_msgs/action/LookupTransform",
        action
    ));
    let time_idl = include_str!(
        "../rattle/ros_schema/fixtures/jazzy/official/builtin_interfaces/msg/Time.idl"
    );
    assert!(parse_idl_text("builtin_interfaces/msg/Time", time_idl));
    assert_eq!(
        ros_schema::hash_idl_text("builtin_interfaces/msg/Time", time_idl, ""),
        hash_msg_text(
            "builtin_interfaces/msg/Time",
            include_str!(
                "../rattle/ros_schema/fixtures/jazzy/official/builtin_interfaces/msg/Time.msg"
            )
        )
    );
    let uuid_idl = include_str!(
        "../rattle/ros_schema/fixtures/jazzy/official/unique_identifier_msgs/msg/UUID.idl"
    );
    assert!(parse_idl_text("unique_identifier_msgs/msg/UUID", uuid_idl));
    assert_eq!(
        ros_schema::hash_idl_text("unique_identifier_msgs/msg/UUID", uuid_idl, ""),
        hash_msg_text(
            "unique_identifier_msgs/msg/UUID",
            include_str!(
                "../rattle/ros_schema/fixtures/jazzy/official/unique_identifier_msgs/msg/UUID.msg"
            )
        )
    );
}
