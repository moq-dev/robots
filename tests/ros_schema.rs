use ros_schema::{
    ActionPart, DescriptorError, IdlError, SrvPart, action_part_canonical_json_text,
    action_part_dependencies_text, action_part_hash_text, canonical_json_with_references_text,
    hash_action_text, hash_idl_text, hash_msg_with_references_text, hash_srv_text,
    idl_canonical_json_text, idl_dependencies_text, json_schema_with_references_text,
    msg_dependencies_text, parse_action_text, parse_srv_text, srv_part_canonical_json_text,
    srv_part_dependencies_text, srv_part_hash_text,
};
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::ptr;

struct FailAlloc;

thread_local! {
    // usize::MAX disables failure. Otherwise exactly this allocation attempt
    // fails. Track live bytes independently for each test thread.
    static LIVE: Cell<isize> = const { Cell::new(0) };
    static FAIL_ALLOCATIONS: Cell<usize> = const { Cell::new(usize::MAX) };
    static ALLOCATION_ATTEMPTS: Cell<usize> = const { Cell::new(0) };
}

unsafe impl GlobalAlloc for FailAlloc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let attempt = ALLOCATION_ATTEMPTS.with(|count| {
            let value = count.get();
            count.set(value.saturating_add(1));
            value
        });
        let fail_at = FAIL_ALLOCATIONS.with(Cell::get);
        if attempt == fail_at {
            ptr::null_mut()
        } else {
            let pointer = unsafe { System.alloc(layout) };
            if !pointer.is_null() {
                LIVE.set(LIVE.get() + layout.size() as isize);
            }
            pointer
        }
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        LIVE.set(LIVE.get() - layout.size() as isize);
        unsafe {
            System.dealloc(pointer, layout);
        }
    }
}

#[global_allocator]
static ALLOCATOR: FailAlloc = FailAlloc;

fn msg_hash(name: &str, source: &str) -> String {
    hash_msg_with_references_text(name, source, "")
}

fn canonical(name: &str, source: &str) -> String {
    canonical_json_with_references_text(name, source, "")
}

fn schema_for(name: &str, source: &str) -> String {
    json_schema_with_references_text(name, source, "")
}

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
    assert_eq!(msg_hash(name, source), expected);
    let mutated = "\n# injected comment\n  string   data   # trailing comment\n";
    assert_eq!(msg_hash(name, mutated), expected);
    let pose = golden()[1];
    assert!(msg_hash(pose.0, pose.1).is_empty());
    let refs = format!(
        "geometry_msgs/msg/Point\n{}\n===\ngeometry_msgs/msg/Quaternion\n{}",
        include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Point.msg"),
        include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Quaternion.msg"),
    );
    assert_eq!(hash_msg_with_references_text(pose.0, pose.1, &refs), pose.2);
    let reverse = refs.rsplit("\n===\n").collect::<Vec<_>>().join("\n===\n");
    assert_eq!(
        hash_msg_with_references_text(pose.0, pose.1, &reverse),
        pose.2
    );
    assert_eq!(
        canonical_json_with_references_text(pose.0, pose.1, &reverse),
        include_str!("fixtures/ros_schema/jazzy/canonical/geometry_msgs_Pose.json")
    );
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
fn hardened_bounds_and_field_text() {
    for source in [
        "uint8[0] value\n",
        "uint8[005] value\n",
        "uint8[<=0] value\n",
        "string<=0 value\n",
        "wstring<=005 value\n",
    ] {
        assert!(
            msg_hash("example/msg/Bad", source).is_empty(),
            "accepted {source:?}"
        );
    }
    assert!(msg_hash("example/msg/Duplicate", "uint8 value\nuint16 value\n").is_empty());
    assert!(msg_hash("example/msg/Long", &format!("uint8 {}\n", "x".repeat(4097))).is_empty());
    assert!(
        msg_hash(
            "example/msg/LongDefault",
            &format!("string value {}\n", "x".repeat(4097))
        )
        .is_empty()
    );
}

/// The IDL must describe exactly what the `.msg` source does.
fn assert_idl_matches_msg(idl: &str, msg: &str) {
    let expected = msg_hash("example/msg/Same", msg);
    assert!(expected.starts_with("RIHS01_"), "bad oracle {msg:?}");
    assert_eq!(
        hash_idl_text("example/msg/Same", idl, "").unwrap(),
        expected,
        "{idl:?}"
    );
}

#[test]
fn idl_sequences_match_msg_types() {
    assert_idl_matches_msg(
        "struct Same { sequence<wchar> a; sequence<wstring> b; sequence<wchar, 3> c; };",
        "wchar[] a\nwstring[] b\nwchar[<=3] c\n",
    );
    assert_idl_matches_msg(
        "struct Same { sequence<string<8>> a; sequence<string<8>, 4> b; sequence<wstring<5>, 2> c; };",
        "string<=8[] a\nstring<=8[<=4] b\nwstring<=5[<=2] c\n",
    );
    for idl in [
        "struct Bad { sequence<string<0>> a; };",
        "struct Bad { sequence<string<08>> a; };",
        "struct Bad { sequence<uint8, 0> a; };",
        "struct Bad { sequence<uint8, 04> a; };",
        "struct Bad { string<0> a; };",
        "struct Bad { uint8 a[0]; };",
        "struct Bad { uint8 a; uint16 a; };",
    ] {
        assert!(
            hash_idl_text("example/msg/Bad", idl, "").is_err(),
            "accepted {idl:?}"
        );
    }
}

#[test]
fn idl_matches_complete_struct_tokens_and_exactly_one_requested_definition() {
    for separator in [" ", "\t", "\n", "\r", "\r\n", "/* gap */"] {
        assert_idl_matches_msg(
            &format!("struct Other {{}}; struct{separator}Same {{ long a; }}; struct End {{}};"),
            "int32 a",
        );
    }
    for input in [
        "construct Same {};",
        "_struct Same {};",
        "1struct Same {};",
        "struct Other {};",
        "// struct Same {};",
    ] {
        assert_eq!(
            hash_idl_text("example/msg/Same", input, ""),
            Err(IdlError::NoMatchingStruct)
        );
    }
    for input in [
        "struct Same {}; struct Same {};",
        "struct Same { long a; }; struct Other {}; struct Same { long b; };",
    ] {
        assert_eq!(
            hash_idl_text("example/msg/Same", input, ""),
            Err(IdlError::InvalidDefinition)
        );
    }
}

#[test]
fn idl_empty_structs_and_scoped_names() {
    for idl in [
        "struct Same {};",
        "struct Same { };",
        "struct Same { /* nothing */ };",
        "module example { module msg { @verbatim(text=\"{}\") struct Same {\n}; }; };",
    ] {
        assert_idl_matches_msg(idl, "");
    }
    let point = "geometry_msgs/msg/Point\nfloat64 x\n";
    let expected =
        hash_msg_with_references_text("example/msg/Root", "geometry_msgs/msg/Point point\n", point);
    assert!(expected.starts_with("RIHS01_"));
    assert_eq!(
        hash_idl_text(
            "example/msg/Root",
            "struct Root { ::geometry_msgs::msg::Point point; };",
            point
        )
        .unwrap(),
        expected
    );
    for name in ["9pkg::msg::Point", "::::msg::Point", "a-b::msg::Point"] {
        assert!(
            hash_idl_text(
                "example/msg/Root",
                &format!("struct Root {{ {name} point; }};"),
                ""
            )
            .is_err()
        );
    }
}

#[test]
fn idl_stacked_annotations_are_stripped() {
    for annotations in [
        "@key ",
        "@key\t",
        "@key\n",
        "@verbatim(text=\"a\") @key\t",
        "@verbatim(text=\"a\")@key ",
        "@key @verbatim(text=\"a\") ",
        "@verbatim(text=\"(a) b) @key c; \\\" }\")\n@key\t",
        "@verbatim (language=\"comment\", text=\n\"a\" \"\\n\" \"b)\")\n",
        "@range(min=(1), max=(2)) @key @id(3) @optional\t",
    ] {
        assert_idl_matches_msg(
            &format!("struct Same {{ {annotations}unsigned long id; uint8 tail; }};"),
            "uint32 id\nuint8 tail\n",
        );
    }
    for idl in [
        "struct Bad { @key; };",
        "struct Bad { @ key uint8 a; };",
        "struct Bad { @key(\"a) uint8 a; };",
        "struct Bad { @key-x uint8 a; };",
    ] {
        assert!(
            hash_idl_text("example/msg/Bad", idl, "").is_err(),
            "accepted {idl:?}"
        );
    }
}

const TIME: &str = "builtin_interfaces/msg/Time\nint32 sec\nuint32 nanosec";
const HEADER: &str = "std_msgs/msg/Header\nbuiltin_interfaces/msg/Time stamp\nstring frame_id";

#[test]
fn json_schema_references_and_string_bounds() {
    let schema = schema_for(
        "example/msg/Wide",
        "wchar value\nstring<=8 text\nwstring<=4[<=2] wide\nstring free\n",
    );
    assert!(schema.contains("\"value\":{\"type\":\"integer\"}"));
    assert!(schema.contains("\"text\":{\"type\":\"string\",\"maxLength\":8}"));
    assert!(schema.contains("\"items\":{\"type\":\"string\",\"maxLength\":4}"));
    assert!(schema.contains("\"free\":{\"type\":\"string\"}"));

    let schema = |references: &str| {
        json_schema_with_references_text("example/msg/Root", "std_msgs/Header header\n", references)
    };
    // Dependency order, sorted order, and unused entries all generate.
    let sorted = schema(&format!("{TIME}\n===\n{HEADER}"));
    assert_eq!(schema(&format!("{HEADER}\n===\n{TIME}")), sorted);
    assert_eq!(
        sorted,
        expected_schema(
            "example/msg/Root",
            r##""type":"object","properties":{"header":{"$ref":"#/$defs/std_msgs~1msg~1Header"}},"required":["header"],"additionalProperties":false,"$defs":{"builtin_interfaces/msg/Time":{"type":"object","properties":{"sec":{"type":"integer"},"nanosec":{"type":"integer"}},"required":["sec","nanosec"],"additionalProperties":false},"std_msgs/msg/Header":{"type":"object","properties":{"stamp":{"$ref":"#/$defs/builtin_interfaces~1msg~1Time"},"frame_id":{"type":"string"}},"required":["stamp","frame_id"],"additionalProperties":false}}"##
        )
    );
    let unused = schema(&format!(
        "{HEADER}\n===\n{TIME}\n===\nexample/msg/User\nexample/msg/Root root"
    ));
    assert!(unused.contains("\"root\":{\"$ref\":\"#\"}"), "{unused}");
    for (reason, references) in [
        ("unresolved", HEADER.to_owned()),
        ("duplicate", format!("{HEADER}\n===\n{TIME}\n===\n{TIME}")),
        (
            "root redefined",
            format!("{HEADER}\n===\n{TIME}\n===\nexample/msg/Root\nuint8 a"),
        ),
        (
            "cyclic",
            format!("{HEADER}\n===\nbuiltin_interfaces/msg/Time\nstd_msgs/msg/Header h"),
        ),
        (
            "unused cycle",
            format!("{HEADER}\n===\n{TIME}\n===\nexample/msg/Loop\nLoop next"),
        ),
    ] {
        assert!(schema(&references).is_empty(), "accepted {reason}");
    }
}

/// Every spelling of a message without fields, including those rebuilt from a
/// catalog, where the placeholder is `uint8` from `.msg` and `byte` from IDL.
const EMPTY_DEFINITIONS: [&str; 5] = [
    "",
    "# nothing here\n",
    "uint8 LIMIT=3\n",
    "uint8 structure_needs_at_least_one_member\n",
    "byte structure_needs_at_least_one_member\n",
];
const EMPTY_OBJECT: &str = r#""type":"object","properties":{},"additionalProperties":false"#;

fn expected_schema(type_name: &str, body: &str) -> String {
    format!(
        r#"{{"$schema":"https://json-schema.org/draft/2020-12/schema","title":"{type_name}",{body}}}"#
    )
}

#[test]
fn json_schema_omits_the_empty_message_placeholder() {
    for source in EMPTY_DEFINITIONS {
        for name in [
            "std_msgs/msg/Empty",
            "std_srvs/srv/Empty_Request",
            "std_srvs/srv/Empty_Response",
            "example/action/Empty_Goal",
            "example/action/Empty_Result",
            "example/action/Empty_Feedback",
        ] {
            assert_eq!(
                schema_for(name, source),
                expected_schema(name, EMPTY_OBJECT),
                "{name} {source:?}"
            );
        }
        let references = format!("std_msgs/msg/Empty\n{source}");
        let definitions = format!(r#""$defs":{{"std_msgs/msg/Empty":{{{EMPTY_OBJECT}}}}}"#);
        for (root, object) in [
            (
                "std_msgs/Empty trigger\n",
                r##""type":"object","properties":{"trigger":{"$ref":"#/$defs/std_msgs~1msg~1Empty"}},"required":["trigger"],"additionalProperties":false"##,
            ),
            (source, EMPTY_OBJECT),
        ] {
            assert_eq!(
                json_schema_with_references_text("example/msg/Root", root, &references),
                expected_schema("example/msg/Root", &format!("{object},{definitions}")),
                "{root:?} {source:?}"
            );
        }
    }
}

#[test]
fn json_schema_keeps_fields_that_only_look_like_the_placeholder() {
    for (fields, properties) in [
        (
            "string structure_needs_at_least_one_member\n",
            r#""structure_needs_at_least_one_member":{"type":"string"}"#,
        ),
        (
            "int8 structure_needs_at_least_one_member\n",
            r#""structure_needs_at_least_one_member":{"type":"integer"}"#,
        ),
        (
            "uint8[2] structure_needs_at_least_one_member\n",
            r#""structure_needs_at_least_one_member":{"type":"array","items":{"type":"integer"},"minItems":2,"maxItems":2}"#,
        ),
        (
            "uint8 structure_needs_at_least_one_member\nbool b\n",
            r#""structure_needs_at_least_one_member":{"type":"integer"},"b":{"type":"boolean"}"#,
        ),
        ("uint8 other\n", r#""other":{"type":"integer"}"#),
    ] {
        let name = "example/msg/Named";
        let required = fields
            .lines()
            .map(|l| format!(r#""{}""#, l.split_whitespace().nth(1).unwrap()))
            .collect::<Vec<_>>()
            .join(",");
        assert_eq!(
            schema_for(name, fields),
            expected_schema(
                name,
                &format!(
                    r#""type":"object","properties":{{{properties}}},"required":[{required}],"additionalProperties":false"#
                )
            )
        );
    }
}

// The hashes other than that of `std_msgs/msg/Empty` come from a separate
// REP-2011 encoder that also reproduces the official `SetBool` hash.
#[test]
fn empty_definitions_keep_their_placeholder_in_hashes() {
    for source in &EMPTY_DEFINITIONS[..4] {
        assert_eq!(
            msg_hash("std_msgs/msg/Empty", source),
            "RIHS01_20b625256f32d5dbc0d04fee44f43c41e51c70d3502f84b4a08e7a9c26a96312"
        );
    }
    assert_eq!(
        hash_idl_text("example/msg/Empty", "struct Empty {};", "").unwrap(),
        "RIHS01_e26c7a54dea779dcf4b26a9a7441d2cd92c18af320f08f77b378dda771553c01"
    );
    let info = "service_msgs/msg/ServiceEventInfo\nuint8 event_type\nbuiltin_interfaces/msg/Time stamp\nuint8[16] client_gid\nint64 sequence_number";
    let references = format!("{TIME}\n===\n{info}");
    assert_eq!(
        hash_srv_text("std_srvs/srv/Empty", "---", &references),
        "RIHS01_5888399dedec5ccc85ea6451949fd2c9f97bfdf963f9a588821639fcd31b5d19"
    );
    let references = format!("{references}\n===\nunique_identifier_msgs/msg/UUID\nuint8[16] uuid");
    assert_eq!(
        hash_action_text("example/action/Empty", "---\n---", &references),
        "RIHS01_0257fc410798eb06f63964005e4dc6d8303582eeec6fc1f39585f900f3903c33"
    );
}

#[test]
fn canonical_output_is_capped_while_it_grows() {
    // These references stay far below the input cap, while their field objects
    // multiply the output past `MAX_HASH_BYTES`.
    let mut root = String::new();
    let mut references = String::new();
    for index in 0..24 {
        root.push_str(&format!("R{index:03} f{index}\n"));
        if index != 0 {
            references.push_str("\n===\n");
        }
        references.push_str(&format!("example/msg/R{index:03}"));
        for field in 0..500 {
            references.push_str(&format!("\nbool f{field}"));
        }
    }
    assert!(references.len() < 1024 * 1024);
    let small = references.split("\n===\n").next().unwrap();
    assert!(!canonical_json_with_references_text("example/msg/Root", "R000 f\n", small).is_empty());
    assert!(canonical_json_with_references_text("example/msg/Root", &root, &references).is_empty());
    assert!(hash_msg_with_references_text("example/msg/Root", &root, &references).is_empty());

    let long = "x".repeat(4000);
    let fields: String = (0..261).map(|i| format!("bool f{i}{long}\n")).collect();
    assert!(fields.len() < 1024 * 1024);
    let fits: String = fields.lines().take(130).map(|l| format!("{l}\n")).collect();
    assert!(!schema_for("example/msg/Long", &fits).is_empty());
    assert!(schema_for("example/msg/Long", &fields).is_empty());
    assert!(canonical("example/msg/Long", &fields).is_empty());
}

/// Force exactly one allocation failure per run, including the first allocation.
fn sweep<T: PartialEq + std::fmt::Debug>(call: impl Fn() -> T, rejected: T) -> T {
    ALLOCATION_ATTEMPTS.set(0);
    let success = call();
    let attempts = ALLOCATION_ATTEMPTS.get();
    assert!(attempts > 0);
    let live = LIVE.get();
    for failure in 0..attempts {
        ALLOCATION_ATTEMPTS.set(0);
        FAIL_ALLOCATIONS.set(failure);
        let result = call();
        FAIL_ALLOCATIONS.set(usize::MAX);
        assert_eq!(result, rejected, "allocation {failure}");
        assert_eq!(LIVE.get(), live, "leaked at allocation {failure}");
    }
    success
}

#[test]
fn idl_allocation_failure_cannot_skip_a_struct_or_alias() {
    let name = "example/msg/Root";
    let idl = r#"typedef unsigned long Values[3];
        struct Root {
            @verbatim(text="(key)") @key Values values;
            uint8__4 bytes;
            sequence<example::msg::Child, 2> children;
        };"#;
    let refs = "example/msg/Child\nbool flag";
    let msg = "uint32[3] values\nuint8[4] bytes\nChild[<=2] children";
    let expected = hash_msg_with_references_text(name, msg, refs);
    assert!(expected.starts_with("RIHS01_"));
    assert_eq!(
        sweep(
            || hash_idl_text(name, idl, refs),
            Err(IdlError::InvalidDefinition)
        )
        .unwrap(),
        expected
    );
    assert_eq!(
        sweep(
            || idl_dependencies_text(name, idl),
            Err(IdlError::InvalidDefinition)
        )
        .unwrap(),
        "example/msg/Child\n"
    );
}

#[test]
fn bounded_parser_fails_closed_when_allocator_refuses_memory() {
    ALLOCATION_ATTEMPTS.with(|value| value.set(0));
    FAIL_ALLOCATIONS.with(|value| value.set(0));
    let result = msg_hash("example/msg/Oom", "string data\n");
    FAIL_ALLOCATIONS.with(|value| value.set(usize::MAX));
    assert!(result.is_empty());
}

#[test]
fn malformed_and_bounds_fail_closed() {
    assert!(
        msg_hash(
            "std_msgs/msg/String",
            "string data\n".repeat(200_000).as_str()
        )
        .is_empty()
    );
    assert!(msg_hash("std_msgs/msg/String", "string[<=] data\n").is_empty());
    assert!(
        msg_hash(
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
        let _ = msg_hash("sensor_msgs/msg/Image", text);
    }
}

#[test]
fn canonical_json_is_stable_and_excludes_defaults() {
    let json = canonical("std_msgs/msg/String", "string data # comment\n");
    assert!(json.contains("\"type_name\": \"std_msgs/msg/String\""));
    assert!(json.contains("\"name\": \"data\""));
    assert!(!json.contains("default_value"));
    let schema = schema_for("sensor_msgs/msg/Image", "uint8[] data\n");
    assert!(schema.contains("\"data\":{\"type\":\"array\""));
    assert!(schema.contains("\"items\":{\"type\":\"integer\"}"));
    let wide_integer_schema = schema_for(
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
fn comments_inside_quoted_defaults_and_constants_are_preserved() {
    assert!(
        !msg_hash(
            "example/msg/Color",
            "string COLOR=\"#ff0000\"\nstring data \"a#b\" # trailing comment\n",
        )
        .is_empty()
    );
    assert_eq!(
        msg_hash(
            "example/msg/Color",
            "string COLOR=\"#ff0000\"\nstring data\n"
        ),
        msg_hash(
            "example/msg/Color",
            "string COLOR=\"#00ff00\"\nstring data\n"
        ),
    );
    assert_eq!(
        msg_hash("example/msg/Color", "string data \"a#b\" # trailing\n"),
        msg_hash("example/msg/Color", "string data\n"),
    );
    assert!(!msg_hash("example/msg/Color", "string data '#ff0000' # trailing\n").is_empty());
    assert!(msg_hash("example/msg/Color", "string data=\"a#b\"\n").is_empty());
}

#[test]
fn cyclic_references_reject_even_when_parsing_runs_out_of_memory() {
    let references = "example/msg/A\nexample/msg/A a\n";
    let hash =
        || hash_msg_with_references_text("example/msg/Root", "example/msg/A a\n", references);
    assert_eq!(sweep(hash, String::new()), "");
}

#[test]
fn parser_matches_char_empty_defaults_and_bounded_strings() {
    assert_eq!(
        msg_hash("std_msgs/msg/Char", "char data\n"),
        "RIHS01_3ad2d04dd29ba19d04b16659afa3ccaedd691914b02a64e82e252f2fa6a586a9"
    );
    assert_eq!(
        msg_hash("std_msgs/msg/Empty", ""),
        "RIHS01_20b625256f32d5dbc0d04fee44f43c41e51c70d3502f84b4a08e7a9c26a96312"
    );
    assert_eq!(
        msg_hash(
            "geometry_msgs/msg/Quaternion",
            "float64 x 0.0\nfloat64 y 0.0\nfloat64 z 0.0\nfloat64 w 1.0\n"
        ),
        "RIHS01_8a765f66778c8ff7c8ab94afcc590a2ed5325a1d9a076ffff38fbce36f458684"
    );
    let bounded = canonical("example/msg/Bounded", "string<=10[<=5] names\n");
    assert!(bounded.contains("\"type_id\": 117"));
    assert!(bounded.contains("\"capacity\": 5"));
    assert!(bounded.contains("\"string_capacity\": 10"));
    assert!(msg_hash("example/msg/Bounded", "string<=10 name\n").starts_with("RIHS01_"));
}

#[test]
fn parameter_matches_official_description_and_hash() {
    let name = "rcl_interfaces/msg/Parameter";
    let root = "string name\nParameterValue value";
    let refs = "rcl_interfaces/msg/ParameterValue
        uint8 type
        bool bool_value
        int64 integer_value
        float64 double_value
        string string_value
        byte[] byte_array_value
        bool[] bool_array_value
        int64[] integer_array_value
        float64[] double_array_value
        string[] string_array_value";
    assert_eq!(
        canonical_json_with_references_text(name, root, refs),
        include_str!("fixtures/ros_schema/jazzy/canonical/rcl_interfaces_Parameter.json")
    );
    assert_eq!(
        hash_msg_with_references_text(name, root, refs),
        "RIHS01_ddfe6442cffc462317adb5c92536a7b6dd55858c5c3e1e328165a6b73c2831af"
    );
}

#[test]
fn official_action_source_hash_matches_jazzy_fixture() {
    let action =
        include_str!("fixtures/ros_schema/jazzy/official/tf2_msgs/action/LookupTransform.action");
    let references = format!(
        "builtin_interfaces/msg/Duration\n{}\n===\nbuiltin_interfaces/msg/Time\n{}\n===\ngeometry_msgs/msg/Quaternion\n{}\n===\ngeometry_msgs/msg/Transform\n{}\n===\ngeometry_msgs/msg/TransformStamped\n{}\n===\ngeometry_msgs/msg/Vector3\n{}\n===\nservice_msgs/msg/ServiceEventInfo\n{}\n===\nstd_msgs/msg/Header\n{}\n===\ntf2_msgs/msg/TF2Error\n{}\n===\nunique_identifier_msgs/msg/UUID\n{}",
        include_str!("fixtures/ros_schema/jazzy/official/builtin_interfaces/msg/Duration.msg"),
        include_str!("fixtures/ros_schema/jazzy/official/builtin_interfaces/msg/Time.msg"),
        include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Quaternion.msg"),
        include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Transform.msg"),
        include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/TransformStamped.msg"),
        include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Vector3.msg"),
        include_str!("fixtures/ros_schema/jazzy/official/service_msgs/msg/ServiceEventInfo.msg"),
        include_str!("fixtures/ros_schema/jazzy/official/std_msgs/msg/Header.msg"),
        include_str!("fixtures/ros_schema/jazzy/official/tf2_msgs/msg/TF2Error.msg"),
        include_str!("fixtures/ros_schema/jazzy/official/unique_identifier_msgs/msg/UUID.msg"),
    );
    assert_eq!(
        hash_action_text("tf2_msgs/action/LookupTransform", action, &references),
        "RIHS01_0b8adf6bc0b5958879e3265b41a457e03558fe523890a81252c70eba97a82c5d"
    );
}

#[test]
fn official_parser_hashes_match_across_jazzy_and_humble() {
    let jazzy_string = include_str!("fixtures/ros_schema/jazzy/official/std_msgs/msg/String.msg");
    let humble_string = include_str!("fixtures/ros_schema/humble/official/std_msgs/msg/String.msg");
    assert_eq!(
        msg_hash("std_msgs/msg/String", jazzy_string),
        msg_hash("std_msgs/msg/String", humble_string)
    );

    let jazzy_pose_refs = format!(
        "geometry_msgs/msg/Point\n{}\n===\ngeometry_msgs/msg/Quaternion\n{}",
        include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Point.msg"),
        include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Quaternion.msg"),
    );
    let humble_pose_refs = format!(
        "geometry_msgs/msg/Point\n{}\n===\ngeometry_msgs/msg/Quaternion\n{}",
        include_str!("fixtures/ros_schema/humble/official/geometry_msgs/msg/Point.msg"),
        include_str!("fixtures/ros_schema/humble/official/geometry_msgs/msg/Quaternion.msg"),
    );
    let jazzy_pose = include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Pose.msg");
    let humble_pose =
        include_str!("fixtures/ros_schema/humble/official/geometry_msgs/msg/Pose.msg");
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
        include_str!("fixtures/ros_schema/jazzy/official/builtin_interfaces/msg/Time.msg"),
        include_str!("fixtures/ros_schema/jazzy/official/unique_identifier_msgs/msg/UUID.msg"),
    );
    let humble_goal_refs = format!(
        "builtin_interfaces/msg/Time\n{}\n===\nunique_identifier_msgs/msg/UUID\n{}",
        include_str!("fixtures/ros_schema/humble/official/builtin_interfaces/msg/Time.msg"),
        include_str!("fixtures/ros_schema/humble/official/unique_identifier_msgs/msg/UUID.msg"),
    );
    assert_eq!(
        hash_msg_with_references_text(
            "action_msgs/msg/GoalInfo",
            include_str!("fixtures/ros_schema/jazzy/official/action_msgs/msg/GoalInfo.msg"),
            &jazzy_goal_refs
        ),
        "RIHS01_6398fe763154554353930716b225947f93b672f0fb2e49fdd01bb7a7e37933e9"
    );
    assert_eq!(
        hash_msg_with_references_text(
            "action_msgs/msg/GoalInfo",
            include_str!("fixtures/ros_schema/humble/official/action_msgs/msg/GoalInfo.msg"),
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
            "fixtures/ros_schema/jazzy/official/rcl_interfaces/msg/FloatingPointRange.msg"
        ),
        include_str!("fixtures/ros_schema/jazzy/official/rcl_interfaces/msg/IntegerRange.msg"),
    );
    let descriptor_hash = hash_msg_with_references_text(
        "rcl_interfaces/msg/ParameterDescriptor",
        include_str!(
            "fixtures/ros_schema/jazzy/official/rcl_interfaces/msg/ParameterDescriptor.msg"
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
                "fixtures/ros_schema/jazzy/official/rcl_interfaces/msg/ParameterDescriptor.msg"
            ),
            &descriptor_refs,
        ),
        include_str!("fixtures/ros_schema/jazzy/canonical/rcl_interfaces_ParameterDescriptor.json")
    );

    assert!(parse_srv_text(
        "std_srvs/srv/SetBool",
        include_str!("fixtures/ros_schema/jazzy/official/std_srvs/srv/SetBool.srv")
    ));
    assert!(parse_srv_text(
        "std_srvs/srv/SetBool",
        include_str!("fixtures/ros_schema/humble/official/std_srvs/srv/SetBool.srv")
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
    assert!(
        hash_idl_text(
            "example/msg/Point",
            "module example { struct Point { double x; double y; }; };",
            ""
        )
        .is_ok()
    );
    assert!(hash_idl_text(
        "example/msg/Idl",
        "// struct in a comment\nmodule example { struct Idl { unsigned long count; octet bytes[4]; sequence<double> values; sequence<unsigned long> more; }; };", ""
    ).is_ok());
    assert!(hash_idl_text(
        "example/msg/IdlBounded",
        "module example { struct IdlBounded { string<10> label; sequence<double, 4> values; geometry_msgs::msg::Point point; }; };", "geometry_msgs/msg/Point\nfloat64 x"
    ).is_ok());
    assert!(hash_idl_text(
        "sensor_msgs/msg/Image",
        "module sensor_msgs { module msg { typedef double double__36[36]; @verbatim(language=\"comment\") struct Image { sequence<uint8> data; sequence<string> labels; double__36 covariance; }; }; };", ""
    ).is_ok());
    assert!(hash_idl_text(
        "unique_identifier_msgs/msg/UUID",
        "// struct before the declaration\nmodule unique_identifier_msgs { module msg { typedef uint8 uint8__16[16]; struct UUID { uint8__16 uuid; }; }; };", ""
    ).is_ok());
    assert!(hash_idl_text(
        "example/msg/IdlExtra",
        "/* leading */ module example { typedef double Covariance[9]; @verbatim(language=\"comment;with:semicolon\") struct IdlExtra { @key boolean enabled; sequence<boolean> flags; Covariance covariance; // trailing\n }; };", ""
    ).is_ok());
    assert!(hash_idl_text(
        "example/msg/Commented",
        "module example { @verbatim(language=\"comment\", text=\"Mirrors struct Foo { int x; }\") struct Commented { int32 value; }; };", ""
    ).is_ok());
    assert!(hash_idl_text(
        "example/msg/CommentedAlias",
        "module example { @verbatim(language=\"comment\", text=\"construct a four-element alias\") typedef geometry_msgs::msg::Point geometry_msgs__msg__Point__4[4]; struct CommentedAlias { geometry_msgs__msg__Point__4 points; }; };", "geometry_msgs/msg/Point\nfloat64 x"
    ).is_ok());
    assert!(hash_idl_text(
        "example/msg/IdlExtra",
        "module example { typedef double Covariance[9]; struct IdlExtra { sequence<boolean> flags; Covariance covariance; }; };",
        ""
    )
    .is_ok());
    assert_eq!(
        hash_idl_text(
            "example/msg/Root",
            "module example { struct Root { geometry_msgs::msg::Point point; }; };",
            "geometry_msgs/msg/Point\nfloat64 x\nfloat64 y\nfloat64 z\n"
        )
        .unwrap(),
        "RIHS01_84ae195686f09abe8bd1c40370d6c2cd7ee72477ef84ea188b1b5305affb4fed"
    );
}

#[test]
fn official_sources_are_parsed_before_fixture_hashes() {
    let action =
        include_str!("fixtures/ros_schema/jazzy/official/tf2_msgs/action/LookupTransform.action");
    assert!(parse_action_text("tf2_msgs/action/LookupTransform", action));
    let time_idl =
        include_str!("fixtures/ros_schema/jazzy/official/builtin_interfaces/msg/Time.idl");
    assert_eq!(
        hash_idl_text("builtin_interfaces/msg/Time", time_idl, "").unwrap(),
        msg_hash(
            "builtin_interfaces/msg/Time",
            include_str!("fixtures/ros_schema/jazzy/official/builtin_interfaces/msg/Time.msg")
        )
    );
    let uuid_idl =
        include_str!("fixtures/ros_schema/jazzy/official/unique_identifier_msgs/msg/UUID.idl");
    assert_eq!(
        hash_idl_text("unique_identifier_msgs/msg/UUID", uuid_idl, "").unwrap(),
        msg_hash(
            "unique_identifier_msgs/msg/UUID",
            include_str!("fixtures/ros_schema/jazzy/official/unique_identifier_msgs/msg/UUID.msg")
        )
    );
}

#[test]
fn idl_typedef_handles_arbitrary_whitespace_and_bounded_strings() {
    assert_idl_matches_msg(
        "module example { typedef\tstring<10>\nAlias[4]; typedef\nwstring<6>\tWide[2]; typedef\tunsigned\nlong\tCounts[3]; struct Same { Alias names; Wide labels; Counts counts; }; };",
        "string<=10[4] names\nwstring<=6[2] labels\nuint32[3] counts\n",
    );
    assert_idl_matches_msg(
        "typedef string<8> Short; struct Same { Short label; Short list[3]; };",
        "string<=8 label\nstring<=8[3] list\n",
    );
    for invalid in [
        "typedef string<0> Bad[2]; struct Same { Bad a; };",
        "typedef string<8> Bad[0]; struct Same { Bad a; };",
        "typedef string<08> Bad[2]; struct Same { Bad a; };",
        "typedef string<8> Bad[2; struct Same { Bad a; };",
    ] {
        assert_eq!(
            hash_idl_text("example/msg/Same", invalid, ""),
            Err(IdlError::InvalidDefinition),
            "accepted {invalid:?}"
        );
    }
}

#[test]
fn idl_rejects_malformed_type_names_as_invalid_definition() {
    let valid_idl = "struct Valid { long value; };";
    for bad_name in [
        "",
        "Valid",
        "pkg/idl/Valid",
        "pkg/msg/9Valid",
        "pkg/msg/Valid/Extra",
        "a-b/msg/Valid",
    ] {
        assert_eq!(
            hash_idl_text(bad_name, valid_idl, ""),
            Err(IdlError::InvalidDefinition),
            "hash_idl_text {bad_name:?}"
        );
        assert_eq!(
            idl_dependencies_text(bad_name, valid_idl),
            Err(IdlError::InvalidDefinition),
            "idl_dependencies_text {bad_name:?}"
        );
        assert_eq!(
            idl_canonical_json_text(bad_name, valid_idl, ""),
            Err(IdlError::InvalidDefinition),
            "idl_canonical_json_text {bad_name:?}"
        );
    }
    assert_eq!(
        idl_canonical_json_text("pkg/srv/Missing", valid_idl, ""),
        Err(IdlError::NoMatchingStruct)
    );
}

#[test]
fn idl_canonical_json_and_tagged_idl_references_preserve_char_type_id() {
    let child_idl = "module example { struct Child { char code; char tag[4]; }; };";
    let parent_idl = "module example { struct Parent { example::msg::Child child; sequence<char, 3> letters; sequence<char> stream; }; };";
    let refs = format!("idl:example/msg/Child\n{child_idl}");
    let canonical = idl_canonical_json_text("example/msg/Parent", parent_idl, &refs).unwrap();
    let idl_hash = hash_idl_text("example/msg/Parent", parent_idl, &refs).unwrap();
    assert!(idl_hash.starts_with("RIHS01_"));
    assert!(canonical.contains("\"type_id\": 13,"), "{canonical}");
    assert!(canonical.contains("\"type_id\": 61,"), "{canonical}");
    assert!(canonical.contains("\"type_id\": 109,"), "{canonical}");
    assert!(canonical.contains("\"type_id\": 157,"), "{canonical}");

    // Must differ from `.msg` `char` (type_id 3/51/99/147).
    let msg_hash_val = hash_msg_with_references_text(
        "example/msg/Parent",
        "example/msg/Child child\nchar[<=3] letters\nchar[] stream\n",
        "example/msg/Child\nchar code\nchar[4] tag\n",
    );
    assert_ne!(idl_hash, msg_hash_val);
}

#[test]
fn msg_srv_and_action_dependency_and_part_exports_work() {
    assert_eq!(
        msg_dependencies_text(
            "geometry_msgs/msg/Pose",
            "Point position\nQuaternion orientation\n# comment\nuint8 FLAG=1\n"
        )
        .unwrap(),
        "geometry_msgs/msg/Point\ngeometry_msgs/msg/Quaternion\n"
    );
    assert_eq!(
        msg_dependencies_text("bad", "uint8 a\n"),
        Err(DescriptorError::Invalid)
    );
    let srv = "geometry_msgs/Point target\n---\nbool ok\n";
    let point_ref = "geometry_msgs/msg/Point\nfloat64 x\nfloat64 y\nfloat64 z\n";
    assert_eq!(
        srv_part_dependencies_text("example/srv/Move", srv, SrvPart::Request).unwrap(),
        "geometry_msgs/msg/Point\n"
    );
    assert_eq!(
        srv_part_dependencies_text("example/srv/Move", srv, SrvPart::Response).unwrap(),
        ""
    );
    assert_eq!(
        srv_part_hash_text("example/srv/Move", srv, point_ref, SrvPart::Request),
        hash_msg_with_references_text(
            "example/srv/Move_Request",
            "geometry_msgs/Point target\n",
            point_ref
        )
    );
    assert_eq!(
        srv_part_canonical_json_text("example/srv/Move", srv, "", SrvPart::Response),
        canonical_json_with_references_text("example/srv/Move_Response", "bool ok\n", "")
    );

    let action = "geometry_msgs/Point goal\n---\nint32 code\n---\nfloat32 progress\n";
    assert_eq!(
        action_part_dependencies_text("example/action/Go", action, ActionPart::Goal).unwrap(),
        "geometry_msgs/msg/Point\n"
    );
    assert_eq!(
        action_part_hash_text("example/action/Go", action, point_ref, ActionPart::Goal),
        hash_msg_with_references_text(
            "example/action/Go_Goal",
            "geometry_msgs/Point goal\n",
            point_ref
        )
    );
    assert_eq!(
        action_part_canonical_json_text("example/action/Go", action, "", ActionPart::Result),
        canonical_json_with_references_text("example/action/Go_Result", "int32 code\n", "")
    );
    let uuid_ref = "unique_identifier_msgs/msg/UUID\nuint8[16] uuid\n";
    assert_eq!(
        action_part_hash_text(
            "example/action/Go",
            action,
            uuid_ref,
            ActionPart::FeedbackMessage
        ),
        hash_msg_with_references_text(
            "example/action/Go_FeedbackMessage",
            "unique_identifier_msgs/UUID goal_id\nexample/action/Go_Feedback feedback\n",
            &format!("{uuid_ref}\n===\nexample/action/Go_Feedback\nfloat32 progress\n")
        )
    );
}
