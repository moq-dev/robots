use moq_ros_rattle::{CdrError, CompiledSchema, ros_bridge, ros_schema};

#[test]
fn schema_binding_hashes_message_text() {
    let hash =
        ros_schema::hash_msg_with_references_text("std_msgs/msg/String", "string data\n", "");
    assert_eq!(
        hash,
        "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18"
    );
}

#[test]
fn bridge_binding_frames_operator_payloads() {
    let hash = format!("RIHS01_{}", "a".repeat(64));
    let key = ros_bridge::operator_key("alice");
    assert_eq!(key, 0x2bd806c97f0e00af);
    let bytes = ros_bridge::encode_frame(
        1,
        hash.as_bytes(),
        b"robot",
        u64::MAX,
        &key.to_be_bytes(),
        b"null",
        "",
    )
    .unwrap();
    let frame = ros_bridge::decode_frame(&bytes).unwrap();
    assert_eq!(frame.epoch, u64::MAX);
    assert_eq!(
        &bytes[frame.payload_start..frame.payload_end],
        &key.to_be_bytes()
    );
    assert!(ros_bridge::decode_status(frame.kind, frame.has_status, ""));
}

#[test]
fn bridge_binding_claims_empty_lease() {
    let result = ros_bridge::claim(ros_bridge::empty_lease(100), 7, 5, 5, None, Some(1), 10);
    assert!(result.accepted);
    assert_eq!(result.state.owner, 7);
    assert_eq!(result.state.grant_id, 1);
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
    let held = ros_bridge::claim(ros_bridge::empty_lease(100), 7, 5, 5, None, Some(1), 10).state;
    assert!(!ros_bridge::heartbeat(held, 7, None, Some(1), 9).accepted);
    assert!(!ros_bridge::admit_cmd_at(
        held,
        7,
        5,
        held.lease_epoch,
        1,
        9
    ));
    assert!(!ros_bridge::admit_cmd_at(
        held,
        7,
        5,
        held.lease_epoch,
        2,
        10
    ));
    assert!(!ros_bridge::admit_cmd_at(
        held,
        7,
        5,
        held.lease_epoch,
        0,
        10
    ));
    assert!(ros_bridge::admit_cmd_at(
        held,
        7,
        5,
        held.lease_epoch,
        1,
        10
    ));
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

    let idl = "module example { struct CharBox { char c; sequence<char> data; }; };";
    let canonical = ros_schema::idl_canonical_json_text("example/msg/CharBox", idl, "").unwrap();
    let hash = ros_schema::hash_idl_text("example/msg/CharBox", idl, "").unwrap();
    assert_eq!(
        moq_ros_rattle::ros_cdr::hash_type_description(&canonical).unwrap(),
        hash
    );
    assert_eq!(
        moq_ros_rattle::ros_cdr::ros2msg_from_type_description(&canonical).unwrap(),
        "char c\nchar[] data\n"
    );
    let from_idl = CompiledSchema::from_idl("example/msg/CharBox", idl, "").unwrap();
    let from_td = CompiledSchema::from_type_description(&canonical).unwrap();
    let payload = from_td.encode(r#"{"c":65,"data":[66,67]}"#).unwrap();
    assert_eq!(
        from_idl.decode(&payload).unwrap(),
        r#"{"c":65,"data":[66,67]}"#
    );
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

#[test]
fn fixed_and_bounded_byte_inputs_count_unescaped_base64() {
    for (field, fixed) in [("uint8[2]", true), ("int8[<=2]", false)] {
        let schema = CompiledSchema::new("example/msg/Data", &format!("{field} data"), "").unwrap();
        let json = r#"{"data":"AQI="}"#;
        let frame = schema.encode(r#"{"data":[1,2]}"#).unwrap();
        assert_eq!(
            schema
                .encode_base64(r#"{"data":"A\u0051I\u003d"}"#)
                .unwrap(),
            frame
        );
        assert_eq!(schema.decode_base64(&frame).unwrap(), json);
        let metadata = schema.decode_metadata(&frame).unwrap();
        assert_eq!(schema.encode_with_blobs(&metadata, &frame).unwrap(), frame);
        assert_eq!(
            schema.encode_base64(r#"{"data":"AQID"}"#),
            Err(CdrError::InvalidJson)
        );
        let short = schema.encode_base64(r#"{"data":"AQ=="}"#);
        if fixed {
            assert_eq!(short, Err(CdrError::InvalidJson));
        } else {
            assert_eq!(short, schema.encode(r#"{"data":[1]}"#));
        }
    }
}

mod allocation {
    use super::*;
    use std::alloc::{GlobalAlloc, Layout, System};
    use std::cell::Cell;

    struct Counter;

    thread_local! {
        static BYTES: Cell<usize> = const { Cell::new(0) };
    }

    #[global_allocator]
    static COUNTER: Counter = Counter;

    unsafe impl GlobalAlloc for Counter {
        unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
            BYTES.set(BYTES.get().saturating_add(layout.size()));
            unsafe { System.alloc(layout) }
        }

        unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
            unsafe { System.dealloc(ptr, layout) }
        }
    }

    #[test]
    fn rejected_base64_does_not_grow_the_frame() {
        let large = format!(r#"{{"data":"{}"}}"#, "AQID".repeat(65_536));
        for field in ["uint8[2]", "int8[<=2]"] {
            let schema = CompiledSchema::new("example/Data", &format!("{field} data"), "").unwrap();
            let allocated = |json| {
                BYTES.set(0);
                let result = schema.encode_base64(json);
                let bytes = BYTES.get();
                assert_eq!(result, Err(CdrError::InvalidJson));
                bytes
            };
            assert_eq!(allocated(&large), allocated(r#"{"data":"AQID"}"#));
        }
    }

    #[test]
    fn root_name_is_checked_before_allocating() {
        let longest = format!("p/{}", "x".repeat(4096 - "p/msg/".len()));
        CompiledSchema::new(&longest, "uint8 a", "").unwrap();
        let too_long = format!("{longest}x");
        for (name, error) in [
            ("pkg/msg/9Bad", CdrError::InvalidSchema),
            ("pkg/Type/extra", CdrError::InvalidSchema),
            ("pkg/msg/Type/extra", CdrError::InvalidSchema),
            (too_long.as_str(), CdrError::PayloadTooLarge),
        ] {
            BYTES.set(0);
            let result = CompiledSchema::new(name, "", "");
            assert_eq!(BYTES.get(), 0);
            assert_eq!(result.unwrap_err(), error);
        }
    }
}

mod descriptors {
    use moq_ros_rattle::{
        CdrError::{self, InvalidJson, InvalidSchema, PayloadTooLarge},
        ros_cdr::{compile_schema_text, json_to_cdr},
    };

    // A locally valid descriptor reaches the JSON parser, which rejects empty input.
    fn decode_descriptor(bytes: &[u8]) -> Result<Vec<u8>, CdrError> {
        json_to_cdr(bytes, "")
    }

    #[test]
    fn compilation_sorts_references_and_rejects_graph_errors() {
        let compile = |refs: &str| compile_schema_text("example/A", "B b", refs);
        let sorted = compile("example/B\nC c\n===\nexample/C\nuint8 a").unwrap();
        assert_eq!(
            compile("example/C\nuint8 a\n===\nexample/B\nC c").unwrap(),
            sorted
        );
        for invalid in [
            "example/B\nB b",
            "example/B\nA a",
            "example/B\nC c",
            "example/B\nuint8 a\n===\nexample/msg/B\nuint8 a",
            "example/B\nuint8 a\nuint8 a",
        ] {
            assert_eq!(compile(invalid), Err(InvalidSchema));
        }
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
        let decode =
            |field: RawField| decode_descriptor(&raw_descriptor(&[("example/msg/A", &[field])]));
        // The hand-written layout is the encoder's own.
        assert_eq!(
            raw_descriptor(&[("example/msg/A", &[ARRAY])]),
            compile_schema_text("example/msg/A", "uint8[4] a\n", "").unwrap()
        );
        assert_eq!(
            raw_descriptor(&[("example/msg/A", &[TEXT])]),
            compile_schema_text("example/msg/A", "string<=8 a\n", "").unwrap()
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
                Err(InvalidJson),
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
            assert_eq!(decode(field), Err(InvalidSchema), "accepted {reason}");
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
                decode_descriptor(&raw_descriptor(&[(name, &[SCALAR])])),
                Err(InvalidSchema),
                "accepted {name:?}"
            );
            assert_eq!(
                decode_descriptor(&raw_descriptor(&[
                    ("example/msg/A", &[SCALAR]),
                    (name, &[SCALAR])
                ])),
                Err(InvalidSchema)
            );
        }
    }

    #[test]
    fn descriptor_truncation_and_mutation_never_panic() {
        let bytes = compile_schema_text(
            "example/msg/Root",
            "std_msgs/Header header\nstring<=8[<=4] names\nuint8[3] raw 1\n",
            concat!(
                "std_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id\n===\n",
                "builtin_interfaces/Time\nint32 sec\nuint32 nanosec"
            ),
        )
        .unwrap();
        assert_eq!(decode_descriptor(&bytes), Err(InvalidJson));
        for end in 0..bytes.len() {
            assert_eq!(
                decode_descriptor(&bytes[..end]),
                Err(InvalidSchema),
                "accepted a {end} byte prefix"
            );
        }
        let mut longer = bytes.clone();
        longer.push(0);
        assert_eq!(decode_descriptor(&longer), Err(InvalidSchema));
        for index in 0..bytes.len() {
            for flip in [0x01, 0x20, 0x80, 0xff] {
                let mut mutated = bytes.clone();
                mutated[index] ^= flip;
                let _ = decode_descriptor(&mutated);
            }
        }
    }

    #[test]
    fn descriptor_limits_and_invalid_data_are_distinct() {
        let name = "example/msg/A";
        assert_eq!(compile_schema_text(name, "bool", ""), Err(InvalidSchema));
        assert_eq!(compile_schema_text(name, "A a", ""), Err(InvalidSchema));
        let fields: String = (0..513).map(|i| format!("bool f{i}\n")).collect();
        for input in [
            fields,
            " ".repeat(1024 * 1024 + 1),
            format!("bool {}", "a".repeat(4097)),
        ] {
            assert_eq!(compile_schema_text(name, &input, ""), Err(PayloadTooLarge));
        }
        let refs = (0..513)
            .map(|i| format!("example/msg/B{i}\nbool b"))
            .collect::<Vec<_>>();
        assert_eq!(
            compile_schema_text(name, "", &refs.join("\n===\n")),
            Err(PayloadTooLarge)
        );

        // Two sets of 512 relative names expand to 4 MiB of type names alone.
        let package = "p".repeat(4090);
        let body: String = (0..512).map(|i| format!("C f{i}\n")).collect();
        let refs = format!("{package}/B\n{body}\n===\n{package}/C\nbool a");
        assert_eq!(
            compile_schema_text(&format!("{package}/A"), &body, &refs),
            Err(PayloadTooLarge)
        );

        let bytes = compile_schema_text(name, "bool a", "").unwrap();
        let changed = |offset: usize, value: u32| {
            let mut v = bytes.clone();
            v[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
            v
        };
        let mut invalid_utf8 = bytes.clone();
        invalid_utf8[12] = 0xff;
        for (bad, error) in [
            (changed(0, 0), InvalidSchema),
            (changed(4, 0), InvalidSchema),
            (invalid_utf8, InvalidSchema),
            (changed(4, 514), PayloadTooLarge),
            (changed(8, 4097), PayloadTooLarge),
            (changed(12 + name.len(), 513), PayloadTooLarge),
            (vec![0; 4 * 1024 * 1024 + 1], PayloadTooLarge),
        ] {
            assert_eq!(decode_descriptor(&bad), Err(error));
        }
    }
}
