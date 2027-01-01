use ros_schema::DescriptorError::{Invalid, OutOfMemory, TooLarge};
use ros_schema::{
    canonical_json_msg, canonical_json_with_references_text, decodes, encode_text,
    hash_action_text, hash_canonical_text, hash_idl_text, hash_msg_text,
    hash_msg_with_references_text, hash_srv_text, json_schema_text,
    json_schema_with_references_text, parse_action_text, parse_action_wrappers_text,
    parse_idl_text, parse_msg_text, parse_srv_text, parse_srv_wrappers_text, validate_bytes,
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
            "fixtures/ros_schema/jazzy/canonical/geometry_msgs_Pose.json"
        )),
        pose.2
    );
    let refs = format!(
        "geometry_msgs/msg/Point\n{}\n===\ngeometry_msgs/msg/Quaternion\n{}",
        include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Point.msg"),
        include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Quaternion.msg"),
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
fn hardened_bounds_and_field_text() {
    for source in [
        "uint8[0] value\n",
        "uint8[005] value\n",
        "uint8[<=0] value\n",
        "string<=0 value\n",
        "wstring<=005 value\n",
    ] {
        assert!(
            !parse_msg_text("example/msg/Bad", source),
            "accepted {source:?}"
        );
    }
    assert!(!parse_msg_text(
        "example/msg/Duplicate",
        "uint8 value\nuint16 value\n"
    ));
    assert!(!parse_msg_text(
        "example/msg/Long",
        &format!("uint8 {}\n", "x".repeat(4097))
    ));
    assert!(!parse_msg_text(
        "example/msg/LongDefault",
        &format!("string value {}\n", "x".repeat(4097))
    ));
}

/// The IDL must describe exactly what the `.msg` source does.
fn assert_idl_matches_msg(idl: &str, msg: &str) {
    let expected = hash_msg_text("example/msg/Same", msg);
    assert!(expected.starts_with("RIHS01_"), "bad oracle {msg:?}");
    assert_eq!(
        hash_idl_text("example/msg/Same", idl, ""),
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
        assert!(!parse_idl_text("example/msg/Bad", idl), "accepted {idl:?}");
    }
}

#[test]
fn idl_char_is_distinct_from_msg_char() {
    for (idl, msg, msg_id, idl_id) in [
        ("char value", "char value", 3, 13),
        ("char value[4]", "char[4] value", 51, 61),
        ("sequence<char, 4> value", "char[<=4] value", 99, 109),
        ("sequence<char> value", "char[] value", 147, 157),
    ] {
        let canonical = canonical_json_msg("example/msg/Char", &format!("{msg}\n"));
        let from = format!("\"type_id\": {msg_id},");
        assert!(canonical.contains(&from), "{canonical}");
        assert_eq!(
            hash_idl_text(
                "example/msg/Char",
                &format!("struct Char {{ {idl}; }};"),
                ""
            ),
            hash_canonical_text(&canonical.replace(&from, &format!("\"type_id\": {idl_id},"))),
        );
    }
    // The IDL character type has no spelling in `.msg` source.
    assert!(hash_msg_text("example/msg/Char", "idl_char value\n").is_empty());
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
        ),
        expected
    );
    for name in ["9pkg::msg::Point", "::::msg::Point", "a-b::msg::Point"] {
        assert!(!parse_idl_text(
            "example/msg/Root",
            &format!("struct Root {{ {name} point; }};")
        ));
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
        assert!(!parse_idl_text("example/msg/Bad", idl), "accepted {idl:?}");
    }
}

const TIME: &str = "builtin_interfaces/msg/Time\nint32 sec\nuint32 nanosec";
const HEADER: &str = "std_msgs/msg/Header\nbuiltin_interfaces/msg/Time stamp\nstring frame_id";

#[test]
fn json_schema_references_and_string_bounds() {
    let schema = json_schema_text(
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
    assert!(
        schema(&format!("{HEADER}\n===\n{TIME}")).contains("\"$defs\":{\"std_msgs/msg/Header\"")
    );
    assert!(!schema(&format!("{TIME}\n===\n{HEADER}")).is_empty());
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
                json_schema_text(name, source),
                expected_schema(name, EMPTY_OBJECT),
                "{name} {source:?}"
            );
        }
        let references = format!("std_msgs/msg/Empty\n{source}");
        let definitions = format!(r#""$defs":{{"std_msgs/msg/Empty":{{{EMPTY_OBJECT}}}}}"#);
        for (root, object) in [
            (
                "std_msgs/Empty trigger\n",
                r##""type":"object","properties":{"trigger":{"$ref":"#/$defs/std_msgs~1msg~1Empty"}},"additionalProperties":false"##,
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
        assert_eq!(
            json_schema_text(name, fields),
            expected_schema(
                name,
                &format!(
                    r#""type":"object","properties":{{{properties}}},"additionalProperties":false"#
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
            hash_msg_text("std_msgs/msg/Empty", source),
            "RIHS01_20b625256f32d5dbc0d04fee44f43c41e51c70d3502f84b4a08e7a9c26a96312"
        );
    }
    assert_eq!(
        hash_idl_text("example/msg/Empty", "struct Empty {};", ""),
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
    let fits: String = fields.lines().take(200).map(|l| format!("{l}\n")).collect();
    assert!(parse_msg_text("example/msg/Long", &fields));
    assert!(!json_schema_text("example/msg/Long", &fits).is_empty());
    assert!(json_schema_text("example/msg/Long", &fields).is_empty());
    assert!(canonical_json_msg("example/msg/Long", &fields).is_empty());
}

#[test]
fn descriptor_accepts_any_reference_order() {
    let encode = |references: &str| {
        encode_text(
            "sensor_msgs/msg/Range",
            "std_msgs/Header header\nfloat32 range\n",
            references,
        )
    };
    // The WASM test compares these exact bytes against its own encoding.
    let path = std::env::current_exe().unwrap().with_file_name("range.rsc");
    std::fs::write(path, encode(&format!("{HEADER}\n===\n{TIME}")).unwrap()).unwrap();
    for references in [
        format!("{HEADER}\n===\n{TIME}"),
        format!("{TIME}\n===\n{HEADER}"),
        format!("{HEADER}\n===\n{TIME}\n===\nexample/msg/Unused\nuint8 a"),
    ] {
        let bytes = encode(&references).unwrap();
        assert_eq!(decodes(&bytes), Ok(()));
        assert_eq!(validate_bytes(&bytes), Ok(()));
    }
    for references in [
        HEADER.to_owned(),
        format!("{HEADER}\n===\n{TIME}\n===\n{TIME}"),
        format!("{HEADER}\n===\nbuiltin_interfaces/msg/Time\nstd_msgs/msg/Header h"),
    ] {
        assert_eq!(encode(&references), Err(Invalid), "accepted {references:?}");
    }
    // Every accepted text length still encodes, even once `/msg/` is implied.
    let name = "x".repeat(4096 - "p/msg/".len());
    encode_text(&format!("p/{name}"), "uint8 a\n", "").unwrap();
    assert_eq!(
        encode_text(&format!("p/{name}x"), "uint8 a\n", ""),
        Err(TooLarge)
    );
    assert!(!parse_msg_text(&format!("p/{name}x"), "uint8 a\n"));
}

/// Hand-written descriptor field, so tests can state contradictions that the
/// encoder refuses to produce.
#[derive(Clone)]
struct RawField {
    name: &'static str,
    ty: &'static str,
    id: u16,
    capacity: u64,
    string_capacity: u64,
    capacity_text: &'static str,
    string_capacity_text: &'static str,
    nested: &'static str,
    shape: u8,
}

const SCALAR: RawField = RawField {
    name: "a",
    ty: "uint8",
    id: 3,
    capacity: 0,
    string_capacity: 0,
    capacity_text: "0",
    string_capacity_text: "0",
    nested: "",
    shape: 0,
};
const ARRAY: RawField = RawField {
    id: 51,
    capacity: 4,
    capacity_text: "4",
    shape: 1,
    ..SCALAR
};
const TEXT: RawField = RawField {
    ty: "string",
    id: 21,
    string_capacity: 8,
    string_capacity_text: "8",
    ..SCALAR
};
const NESTED: RawField = RawField {
    ty: "nested_type",
    id: 1,
    nested: "example/msg/B",
    ..SCALAR
};

fn raw_descriptor(messages: &[(&str, &[RawField])]) -> Vec<u8> {
    fn text(out: &mut Vec<u8>, value: &str) {
        out.extend((value.len() as u32).to_le_bytes());
        out.extend(value.as_bytes());
    }
    let mut out = b"RSC\x01".to_vec();
    out.extend((messages.len() as u32).to_le_bytes());
    for (type_name, fields) in messages {
        text(&mut out, type_name);
        out.extend((fields.len() as u32).to_le_bytes());
        for field in *fields {
            text(&mut out, field.name);
            text(&mut out, field.ty);
            out.extend(field.id.to_le_bytes());
            out.extend(field.capacity.to_le_bytes());
            out.extend(field.string_capacity.to_le_bytes());
            text(&mut out, field.capacity_text);
            text(&mut out, field.string_capacity_text);
            text(&mut out, field.nested);
            out.push(field.shape);
            text(&mut out, "");
        }
    }
    out
}

#[test]
fn descriptor_decode_rejects_contradictory_fields() {
    let decode = |field: RawField| decodes(&raw_descriptor(&[("example/msg/A", &[field])]));
    // The hand-written layout is the encoder's own.
    assert_eq!(
        raw_descriptor(&[("example/msg/A", &[ARRAY])]),
        encode_text("example/msg/A", "uint8[4] a\n", "").unwrap()
    );
    assert_eq!(
        raw_descriptor(&[("example/msg/A", &[TEXT])]),
        encode_text("example/msg/A", "string<=8 a\n", "").unwrap()
    );
    for field in [
        SCALAR,
        ARRAY,
        TEXT,
        NESTED,
        RawField {
            ty: "char",
            ..SCALAR
        },
        RawField {
            ty: "char",
            id: 13,
            ..SCALAR
        },
        RawField {
            ty: "char",
            id: 61,
            ..ARRAY
        },
        RawField {
            id: 99,
            shape: 2,
            ..ARRAY
        },
        RawField {
            id: 147,
            shape: 3,
            ..SCALAR
        },
        RawField {
            id: 49,
            ty: "nested_type",
            nested: "example/srv/B",
            ..ARRAY
        },
    ] {
        assert_eq!(
            decode(field.clone()),
            Ok(()),
            "rejected {} {}",
            field.ty,
            field.id
        );
    }
    for (reason, field) in [
        ("empty name", RawField { name: "", ..SCALAR }),
        (
            "bad name",
            RawField {
                name: "a b",
                ..SCALAR
            },
        ),
        (
            "unknown type",
            RawField {
                ty: "uint128",
                ..SCALAR
            },
        ),
        (
            "internal type name",
            RawField {
                ty: "idl_char",
                id: 13,
                ..SCALAR
            },
        ),
        ("wrong id", RawField { id: 4, ..SCALAR }),
        ("zero id", RawField { id: 0, ..SCALAR }),
        ("array id on a scalar", RawField { id: 51, ..SCALAR }),
        ("scalar id on an array", RawField { id: 3, ..ARRAY }),
        ("sequence id on an array", RawField { id: 99, ..ARRAY }),
        (
            "unknown shape",
            RawField {
                id: 195,
                shape: 4,
                ..SCALAR
            },
        ),
        (
            "zero array",
            RawField {
                capacity: 0,
                capacity_text: "0",
                ..ARRAY
            },
        ),
        (
            "zero bounded sequence",
            RawField {
                id: 99,
                shape: 2,
                ..SCALAR
            },
        ),
        (
            "scalar with capacity",
            RawField {
                shape: 0,
                id: 3,
                ..ARRAY
            },
        ),
        (
            "sequence with capacity",
            RawField {
                shape: 3,
                id: 147,
                ..ARRAY
            },
        ),
        (
            "mismatched capacity text",
            RawField {
                capacity_text: "5",
                ..ARRAY
            },
        ),
        (
            "leading zero",
            RawField {
                capacity_text: "04",
                ..ARRAY
            },
        ),
        (
            "signed text",
            RawField {
                capacity_text: "+4",
                ..ARRAY
            },
        ),
        (
            "empty text",
            RawField {
                capacity_text: "",
                ..SCALAR
            },
        ),
        (
            "JSON in text",
            RawField {
                capacity_text: "4,\"x\":1",
                ..ARRAY
            },
        ),
        (
            "mismatched string text",
            RawField {
                string_capacity_text: "9",
                ..TEXT
            },
        ),
        (
            "bounded string without bound id",
            RawField { id: 17, ..TEXT },
        ),
        (
            "bound id without bound",
            RawField {
                string_capacity: 0,
                string_capacity_text: "0",
                ..TEXT
            },
        ),
        (
            "string bound on an integer",
            RawField {
                ty: "uint8",
                id: 3,
                ..TEXT
            },
        ),
        (
            "string bound on a nested type",
            RawField {
                ty: "nested_type",
                id: 1,
                nested: "example/msg/B",
                ..TEXT
            },
        ),
        (
            "nested name on a primitive",
            RawField {
                nested: "example/msg/B",
                ..SCALAR
            },
        ),
        (
            "nested type without a name",
            RawField {
                nested: "",
                ..NESTED
            },
        ),
        (
            "nested type with a primitive id",
            RawField { id: 3, ..NESTED },
        ),
        (
            "short nested name",
            RawField {
                nested: "example/B",
                ..NESTED
            },
        ),
        (
            "long nested name",
            RawField {
                nested: "example/msg/B/C",
                ..NESTED
            },
        ),
        (
            "bad nested name",
            RawField {
                nested: "example/msg/9B",
                ..NESTED
            },
        ),
        (
            "bad nested kind",
            RawField {
                nested: "example/idl/B",
                ..NESTED
            },
        ),
    ] {
        assert_eq!(decode(field), Err(Invalid), "accepted {reason}");
    }
    for name in [
        "",
        "A",
        "example/A",
        "example/msg/A/B",
        "example/msg/",
        "a b/msg/A",
    ] {
        assert_eq!(
            decodes(&raw_descriptor(&[(name, &[SCALAR])])),
            Err(Invalid),
            "accepted {name:?}"
        );
        assert_eq!(
            decodes(&raw_descriptor(&[
                ("example/msg/A", &[SCALAR]),
                (name, &[SCALAR])
            ])),
            Err(Invalid)
        );
    }
}

#[test]
fn descriptor_graph_is_checked_at_setup_not_per_frame() {
    let to = |nested| RawField { nested, ..NESTED };
    let a = "example/msg/A";
    let b = "example/msg/B";
    assert_eq!(
        validate_bytes(&raw_descriptor(&[(a, &[to(b)]), (b, &[SCALAR])])),
        Ok(())
    );
    for (reason, bytes) in [
        ("self cycle", raw_descriptor(&[(a, &[to(a)])])),
        ("cycle", raw_descriptor(&[(a, &[to(b)]), (b, &[to(a)])])),
        ("unresolved", raw_descriptor(&[(a, &[to(b)])])),
        (
            "duplicate reference",
            raw_descriptor(&[(a, &[to(b)]), (b, &[SCALAR]), (b, &[SCALAR])]),
        ),
        (
            "duplicate root field",
            raw_descriptor(&[(a, &[SCALAR, ARRAY])]),
        ),
        (
            "duplicate field",
            raw_descriptor(&[(a, &[to(b)]), (b, &[SCALAR, SCALAR])]),
        ),
    ] {
        assert_eq!(decodes(&bytes), Ok(()), "{reason} is not a local invariant");
        assert_eq!(validate_bytes(&bytes), Err(Invalid), "accepted {reason}");
    }
}

#[test]
fn descriptor_truncation_and_mutation_never_panic() {
    let bytes = encode_text(
        "example/msg/Root",
        "std_msgs/Header header\nstring<=8[<=4] names\nuint8[3] raw 1\n",
        &format!("{HEADER}\n===\n{TIME}"),
    )
    .unwrap();
    assert_eq!(validate_bytes(&bytes), Ok(()));
    for end in 0..bytes.len() {
        assert_eq!(
            decodes(&bytes[..end]),
            Err(Invalid),
            "accepted a {end} byte prefix"
        );
    }
    let mut longer = bytes.clone();
    longer.push(0);
    assert_eq!(decodes(&longer), Err(Invalid));
    for index in 0..bytes.len() {
        for flip in [0x01, 0x20, 0x80, 0xff] {
            let mut mutated = bytes.clone();
            mutated[index] ^= flip;
            let _ = validate_bytes(&mutated);
        }
    }
}

#[test]
fn root_name_is_checked_before_allocating() {
    let implicit = format!("p/{}", "x".repeat(4091));
    for (name, error) in [
        ("pkg/msg/9Bad", Invalid),
        ("pkg/Type/extra", Invalid),
        ("pkg/msg/Type/extra", Invalid),
        (implicit.as_str(), TooLarge),
    ] {
        ALLOCATION_ATTEMPTS.set(0);
        let result = encode_text(name, "", "");
        assert_eq!(ALLOCATION_ATTEMPTS.get(), 0);
        assert_eq!(result, Err(error));
    }
}

#[test]
fn descriptor_limits_and_invalid_data_are_distinct() {
    let name = "example/msg/A";
    assert_eq!(encode_text(name, "bool", ""), Err(Invalid));
    assert_eq!(encode_text(name, "A a", ""), Err(Invalid));
    let fields: String = (0..513).map(|i| format!("bool f{i}\n")).collect();
    for input in [
        fields,
        " ".repeat(1024 * 1024 + 1),
        format!("bool {}", "a".repeat(4097)),
    ] {
        assert_eq!(encode_text(name, &input, ""), Err(TooLarge));
    }
    let refs = (0..513)
        .map(|i| format!("example/msg/B{i}\nbool b"))
        .collect::<Vec<_>>();
    assert_eq!(encode_text(name, "", &refs.join("\n===\n")), Err(TooLarge));

    // Two sets of 512 relative names expand to 4 MiB of type names alone.
    let package = "p".repeat(4090);
    let body: String = (0..512).map(|i| format!("C f{i}\n")).collect();
    let refs = format!("{package}/B\n{body}\n===\n{package}/C\nbool a");
    assert_eq!(
        encode_text(&format!("{package}/A"), &body, &refs),
        Err(TooLarge)
    );

    let bytes = encode_text(name, "bool a", "").unwrap();
    let changed = |offset: usize, value: u32| {
        let mut v = bytes.clone();
        v[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
        v
    };
    let mut invalid_utf8 = bytes.clone();
    invalid_utf8[12] = 0xff;
    for (bad, error) in [
        (changed(0, 0), Invalid),
        (changed(4, 0), Invalid),
        (invalid_utf8, Invalid),
        (changed(4, 514), TooLarge),
        (changed(8, 4097), TooLarge),
        (changed(12 + name.len(), 513), TooLarge),
        (vec![0; 4 * 1024 * 1024 + 1], TooLarge),
    ] {
        assert_eq!(decodes(&bad), Err(error));
        assert_eq!(validate_bytes(&bad), Err(error));
    }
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
fn descriptor_fails_closed_on_every_allocation_failure() {
    let references = format!("{HEADER}\n===\n{TIME}");
    let source = "std_msgs/Header header\nstring<=8 name\n";
    let bytes = sweep(
        || encode_text("example/Root", source, &references),
        Err(OutOfMemory),
    )
    .unwrap();
    assert_eq!(sweep(|| decodes(&bytes), Err(OutOfMemory)), Ok(()));
    assert_eq!(sweep(|| validate_bytes(&bytes), Err(OutOfMemory)), Ok(()));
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
    assert!(sweep(|| parse_idl_text(name, idl), false));
    assert_eq!(
        sweep(|| hash_idl_text(name, idl, refs), String::new()),
        expected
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
    ALLOCATION_ATTEMPTS.with(|value| value.set(0));
    FAIL_ALLOCATIONS.with(|value| value.set(0));
    let result = hash_msg_text("example/msg/Oom", "string data\n");
    FAIL_ALLOCATIONS.with(|value| value.set(usize::MAX));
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
fn comments_inside_quoted_defaults_and_constants_are_preserved() {
    assert!(parse_msg_text(
        "example/msg/Color",
        "string COLOR=\"#ff0000\"\nstring data \"a#b\" # trailing comment\n",
    ));
    assert_eq!(
        hash_msg_text(
            "example/msg/Color",
            "string COLOR=\"#ff0000\"\nstring data\n"
        ),
        hash_msg_text(
            "example/msg/Color",
            "string COLOR=\"#00ff00\"\nstring data\n"
        ),
    );
    assert_eq!(
        hash_msg_text("example/msg/Color", "string data \"a#b\" # trailing\n"),
        hash_msg_text("example/msg/Color", "string data\n"),
    );
    assert!(parse_msg_text(
        "example/msg/Color",
        "string data '#ff0000' # trailing\n"
    ));
    assert!(!parse_msg_text(
        "example/msg/Color",
        "string data=\"a#b\"\n"
    ));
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
            include_str!("fixtures/ros_schema/jazzy/canonical/std_msgs_String.json"),
        ),
        (
            "geometry_msgs/msg/Pose",
            "RIHS01_d501954e9476cea2996984e812054b68026ae0bfae789d9a10b23daf35cc90fa",
            include_str!("fixtures/ros_schema/jazzy/canonical/geometry_msgs_Pose.json"),
        ),
        (
            "sensor_msgs/msg/Image",
            "RIHS01_d31d41a9a4c4bc8eae9be757b0beed306564f7526c88ea6a4588fb9582527d47",
            include_str!("fixtures/ros_schema/jazzy/canonical/sensor_msgs_Image.json"),
        ),
        (
            "nav_msgs/msg/Odometry",
            "RIHS01_3cc97dc7fb7502f8714462c526d369e35b603cfc34d946e3f2eda2766dfec6e0",
            include_str!("fixtures/ros_schema/jazzy/canonical/nav_msgs_Odometry.json"),
        ),
        (
            "tf2_msgs/msg/TFMessage",
            "RIHS01_e369d0f05a23ae52508854b66f6aa0437f3449d652e8cbf22d5abe85d020f087",
            include_str!("fixtures/ros_schema/jazzy/canonical/tf2_msgs_TFMessage.json"),
        ),
        (
            "std_srvs/srv/SetBool",
            "RIHS01_abe9e4bb6b41b40e6789712c00ec8871923e089af3f667a79992a428cff2da0a",
            include_str!("fixtures/ros_schema/jazzy/canonical/std_srvs_SetBool.json"),
        ),
        (
            "rcl_interfaces/msg/Parameter",
            "RIHS01_ddfe6442cffc462317adb5c92536a7b6dd55858c5c3e1e328165a6b73c2831af",
            include_str!("fixtures/ros_schema/jazzy/canonical/rcl_interfaces_Parameter.json"),
        ),
        (
            "action_msgs/msg/GoalInfo",
            "RIHS01_6398fe763154554353930716b225947f93b672f0fb2e49fdd01bb7a7e37933e9",
            include_str!("fixtures/ros_schema/jazzy/canonical/action_msgs_GoalInfo.json"),
        ),
        (
            "rcl_interfaces/msg/ParameterDescriptor",
            "RIHS01_52175dbfda6c51153101d33d2a9da05743f66f02d5ab2ca9ec4709b46b73d704",
            include_str!(
                "fixtures/ros_schema/jazzy/canonical/rcl_interfaces_ParameterDescriptor.json"
            ),
        ),
    ];
    for (name, expected, canonical) in cases {
        assert_eq!(hash_canonical_text(canonical), expected, "{name}");
    }
    let jazzy = include_str!("fixtures/ros_schema/jazzy/canonical/sensor_msgs_Range.json");
    let humble = include_str!("fixtures/ros_schema/humble/canonical/sensor_msgs_Range.json");
    assert_ne!(hash_canonical_text(jazzy), hash_canonical_text(humble));
    assert!(parse_msg_text(
        "sensor_msgs/msg/Range",
        include_str!("fixtures/ros_schema/jazzy/official/sensor_msgs/msg/Range.msg")
    ));
    assert!(parse_msg_text(
        "sensor_msgs/msg/Range",
        include_str!("fixtures/ros_schema/humble/official/sensor_msgs/msg/Range.msg")
    ));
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
        hash_msg_text("std_msgs/msg/String", jazzy_string),
        hash_msg_text("std_msgs/msg/String", humble_string)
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
    let image = include_str!("fixtures/ros_schema/jazzy/official/sensor_msgs/msg/Image.msg");
    assert!(ros_schema::parse_msg_text("sensor_msgs/msg/Image", image));
    let tf = include_str!("fixtures/ros_schema/jazzy/official/tf2_msgs/msg/TFMessage.msg");
    assert!(ros_schema::parse_msg_text("tf2_msgs/msg/TFMessage", tf));
    let action =
        include_str!("fixtures/ros_schema/jazzy/official/tf2_msgs/action/LookupTransform.action");
    assert!(parse_action_text("tf2_msgs/action/LookupTransform", action));
    assert!(parse_action_wrappers_text(
        "tf2_msgs/action/LookupTransform",
        action
    ));
    let time_idl =
        include_str!("fixtures/ros_schema/jazzy/official/builtin_interfaces/msg/Time.idl");
    assert!(parse_idl_text("builtin_interfaces/msg/Time", time_idl));
    assert_eq!(
        ros_schema::hash_idl_text("builtin_interfaces/msg/Time", time_idl, ""),
        hash_msg_text(
            "builtin_interfaces/msg/Time",
            include_str!("fixtures/ros_schema/jazzy/official/builtin_interfaces/msg/Time.msg")
        )
    );
    let uuid_idl =
        include_str!("fixtures/ros_schema/jazzy/official/unique_identifier_msgs/msg/UUID.idl");
    assert!(parse_idl_text("unique_identifier_msgs/msg/UUID", uuid_idl));
    assert_eq!(
        ros_schema::hash_idl_text("unique_identifier_msgs/msg/UUID", uuid_idl, ""),
        hash_msg_text(
            "unique_identifier_msgs/msg/UUID",
            include_str!("fixtures/ros_schema/jazzy/official/unique_identifier_msgs/msg/UUID.msg")
        )
    );
}
