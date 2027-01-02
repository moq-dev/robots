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
    assert_eq!(key, 0x508b2abb65a03907);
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
        static ATTEMPTS: Cell<usize> = const { Cell::new(0) };
        static FAIL_AT: Cell<usize> = const { Cell::new(usize::MAX) };
        static BYTES: Cell<usize> = const { Cell::new(0) };
    }

    #[global_allocator]
    static COUNTER: Counter = Counter;

    unsafe impl GlobalAlloc for Counter {
        unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
            let attempt = ATTEMPTS.get();
            ATTEMPTS.set(attempt.saturating_add(1));
            if attempt == FAIL_AT.get() {
                return std::ptr::null_mut();
            }
            BYTES.set(BYTES.get().saturating_add(layout.size()));
            unsafe { System.alloc(layout) }
        }

        unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
            unsafe { System.dealloc(ptr, layout) }
        }
    }

    #[test]
    fn every_handle_allocation_is_fallible_and_cloning_is_free() {
        let compile =
            || CompiledSchema::new("example/Data", "Child child", "example/Child\nuint8[] data");
        ATTEMPTS.set(0);
        let handle = compile().unwrap();
        let allocations = ATTEMPTS.get();
        let shared = handle.clone();
        drop(handle);
        assert_eq!(ATTEMPTS.get(), allocations);
        let json = r#"{"child":{"data":[3,255]}}"#;
        let frame = shared.encode(json).unwrap();
        assert_eq!(shared.decode(&frame).unwrap(), json);
        for at in 0..allocations {
            ATTEMPTS.set(0);
            FAIL_AT.set(at);
            let result = compile();
            FAIL_AT.set(usize::MAX);
            assert_eq!(
                result.unwrap_err(),
                CdrError::OutOfMemory,
                "allocation {at}"
            );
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
        ros_cdr::{compile_schema_text, json_to_cdr, open_schema},
    };

    // A locally valid descriptor reaches the JSON parser, which rejects empty input.
    fn decode_descriptor(bytes: &[u8]) -> Result<Vec<u8>, CdrError> {
        json_to_cdr(&open_schema(bytes)?, "")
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

    #[test]
    fn descriptor_decode_rejects_contradictory_fields() {
        // One record followed by one 18-byte field, lookup and quoted key.
        let bytes = compile_schema_text("example/A", "uint8[4] a", "").unwrap();
        assert_eq!(&bytes[..4], b"RSC\x02");
        assert_eq!(&bytes[40..], br#""a":"#);
        assert_eq!(decode_descriptor(&bytes), Err(InvalidJson));
        for (at, byte) in [
            (3, 1),  // old version
            (12, 1), // non-contiguous field range
            (18, 1), // rank outside graph
            (20, 3), // scalar with capacity
            (20, 0), // invalid primitive
            (22, 1), // primitive with target
            (24, 0), // empty fixed array
            (28, 1), // string bound on integer
            (32, 1), // key gap
            (36, 0), // empty name
            (38, 1), // out of range permutation
            (40, b'!'),
            (41, b'0'),
            (41, 0xff),
            (42, b'!'),
            (43, b'!'),
        ] {
            let mut bad = bytes.clone();
            bad[at] = byte;
            assert_eq!(decode_descriptor(&bad), Err(InvalidSchema), "byte {at}");
        }
        let mut nested = compile_schema_text("example/A", "B b", "example/B\nuint8 x").unwrap();
        nested[26] = 0; // edge to equal rank
        assert_eq!(decode_descriptor(&nested), Err(InvalidSchema));
        let mut pair = compile_schema_text("example/A", "bool z\nbool a", "").unwrap();
        assert_eq!(&pair[56..60], &[1, 0, 0, 0]);
        pair[56] = 0;
        assert_eq!(decode_descriptor(&pair), Err(InvalidSchema));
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
        invalid_utf8[41] = 0xff;
        for (bad, error) in [
            (changed(0, 0), InvalidSchema),
            (changed(4, 0), InvalidSchema),
            (invalid_utf8, InvalidSchema),
            (changed(4, 514), PayloadTooLarge),
            (changed(8, u32::MAX), PayloadTooLarge),
            (changed(16, 513), PayloadTooLarge),
            (vec![0; 4 * 1024 * 1024 + 1], PayloadTooLarge),
        ] {
            assert_eq!(decode_descriptor(&bad), Err(error));
        }
    }
}
