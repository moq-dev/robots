use ros_cdr::{
    cdr_to_json_base64_text, cdr_to_json_compiled, cdr_to_json_compiled_base64,
    cdr_to_json_compiled_metadata, cdr_to_json_metadata_text, cdr_to_json_text,
    cdr_to_json_with_references_text, compile_schema_text, json_to_cdr_base64_text,
    json_to_cdr_compiled, json_to_cdr_compiled_base64, json_to_cdr_text,
    json_to_cdr_with_references_text,
};
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::ptr;

struct FailAlloc;

thread_local! {
    static FAIL_AT: Cell<usize> = const { Cell::new(usize::MAX) };
    static ATTEMPTS: Cell<usize> = const { Cell::new(0) };
}

unsafe impl GlobalAlloc for FailAlloc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let attempt = ATTEMPTS.with(|count| {
            let value = count.get();
            count.set(value.saturating_add(1));
            value
        });
        if attempt == FAIL_AT.with(Cell::get) {
            ptr::null_mut()
        } else {
            unsafe { System.alloc(layout) }
        }
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        unsafe { System.dealloc(pointer, layout) }
    }
}

#[global_allocator]
static ALLOCATOR: FailAlloc = FailAlloc;

fn references(records: &[(&str, &str)]) -> String {
    records
        .iter()
        .map(|(name, source)| format!("{name}\n{source}"))
        .collect::<Vec<_>>()
        .join("\n===\n")
}

fn capture(line: &str) -> (&str, &str) {
    let type_name = line
        .split("\"type\": \"")
        .nth(1)
        .unwrap()
        .split('"')
        .next()
        .unwrap();
    let hex = line
        .split("\"hex\": \"")
        .nth(1)
        .unwrap()
        .split('"')
        .next()
        .unwrap();
    (type_name, hex)
}

fn hex_bytes(value: &str) -> Vec<u8> {
    value
        .as_bytes()
        .chunks_exact(2)
        .map(|pair| {
            let digit = |byte: u8| match byte {
                b'0'..=b'9' => byte - b'0',
                b'a'..=b'f' => byte - b'a' + 10,
                b'A'..=b'F' => byte - b'A' + 10,
                _ => panic!("invalid test hex"),
            };
            (digit(pair[0]) << 4) | digit(pair[1])
        })
        .collect()
}

#[test]
fn official_little_endian_string_and_empty() {
    assert_eq!(
        cdr_to_json_text(
            "std_msgs/msg/String",
            "string data\n",
            "000100000600000068656c6c6f00",
        ),
        r#"{"data":"hello"}"#
    );
    assert_eq!(
        cdr_to_json_text("std_msgs/msg/Empty", "", "0001000000000000"),
        "{}"
    );
    assert_eq!(
        json_to_cdr_text("std_msgs/msg/Empty", "", "{}"),
        "0001000000000000"
    );
    assert_eq!(
        cdr_to_json_text("std_msgs/msg/Empty", "", "0001000000000000"),
        "{}"
    );
    assert!(cdr_to_json_text("std_msgs/msg/Empty", "", "0001000000").is_empty());

    let nested_definition = "std_msgs/msg/Empty trigger\nuint8 mode\n";
    let nested_frame = "000100000005";
    let empty_reference = "std_msgs/msg/Empty\n";
    assert_eq!(
        cdr_to_json_with_references_text(
            "example/msg/NestedEmpty",
            nested_definition,
            nested_frame,
            empty_reference,
        ),
        r#"{"trigger":{},"mode":5}"#
    );
    assert_eq!(
        json_to_cdr_with_references_text(
            "example/msg/NestedEmpty",
            nested_definition,
            r#"{"trigger":{},"mode":5}"#,
            empty_reference,
        ),
        nested_frame
    );
}

#[test]
fn delimited_xcdr2_frame_is_bounded() {
    assert_eq!(
        cdr_to_json_text(
            "std_msgs/msg/String",
            "string data\n",
            "000900000a0000000600000068656c6c6f00",
        ),
        r#"{"data":"hello"}"#
    );
    assert!(
        cdr_to_json_text(
            "std_msgs/msg/String",
            "string data\n",
            "000900000b0000000600000068656c6c6f00"
        )
        .is_empty()
    );
    assert!(
        cdr_to_json_text(
            "example/msg/Nested",
            "std_msgs/msg/String value\n",
            "000900000a0000000600000068656c6c6f00",
        )
        .is_empty()
    );
    assert!(
        cdr_to_json_text(
            "example/msg/Points",
            "geometry_msgs/msg/Point[2] points\n",
            "00070000",
        )
        .is_empty()
    );
    assert!(
        cdr_to_json_with_references_text(
            "example/msg/Points",
            "geometry_msgs/msg/Point[2] points\n",
            "000700000c000000000000000000000000000000000000000000000000000000",
            "geometry_msgs/msg/Point\nfloat64 x\nfloat64 y\nfloat64 z\n",
        )
        .is_empty()
    );
}

#[test]
fn strict_scalars_unicode_and_json_boundaries() {
    assert_eq!(
        json_to_cdr_text(
            "example/msg/Numbers",
            "int64 signed\nuint64 unsigned\n",
            r#"{"signed":"-9223372036854775808","unsigned":"18446744073709551615"}"#
        ),
        "000100000000000000000080ffffffffffffffff"
    );
    assert_eq!(
        cdr_to_json_text(
            "example/msg/Numbers",
            "int64 signed\nuint64 unsigned\n",
            "000100000000000000000080ffffffffffffffff",
        ),
        r#"{"signed":"-9223372036854775808","unsigned":"18446744073709551615"}"#
    );
    assert_eq!(
        json_to_cdr_text(
            "std_msgs/msg/String",
            "string data\n",
            r#"{"data":"héllo 😀"}"#,
        ),
        "000100000c00000068c3a96c6c6f20f09f988000"
    );
    assert_eq!(
        json_to_cdr_text(
            "std_msgs/msg/String",
            "string data\n",
            r#"{"data":"\uD83D\uDE00"}"#,
        ),
        "0001000005000000f09f988000"
    );
    assert!(
        json_to_cdr_text("std_msgs/msg/String", "string data\n", r#"{"data":"x",}"#).is_empty()
    );
    assert!(
        json_to_cdr_text(
            "std_msgs/msg/String",
            "string data\n",
            r#"{"data":"x"} trailing"#
        )
        .is_empty()
    );
    assert!(
        json_to_cdr_text("std_msgs/msg/String", "string data\n", "{\"data\":\"\n\"}").is_empty()
    );
    assert!(json_to_cdr_text("example/msg/Wide", "wstring data\n", r#"{"data":"x"}"#).is_empty());
}

#[test]
fn pretty_json_binary_modes_and_whole_object_validation() {
    let pretty = "{\n  \"data\": \"hello\"\n}";
    assert_eq!(
        json_to_cdr_text("std_msgs/msg/String", "string data\n", pretty),
        "000100000600000068656c6c6f00"
    );
    assert!(
        json_to_cdr_text(
            "std_msgs/msg/String",
            "string data\n",
            "{\"data\":\"x\"} {\"data\":\"y\"}"
        )
        .is_empty()
    );

    let definition = "uint8[] data\n";
    let frame = "0001000003000000010203";
    assert_eq!(
        cdr_to_json_base64_text("example/msg/Bytes", definition, frame, ""),
        r#"{"data":"AQID"}"#
    );
    assert_eq!(
        cdr_to_json_metadata_text("example/msg/Bytes", definition, frame, ""),
        r#"{"data":{"offset":8,"length":3}}"#
    );
    assert_eq!(
        json_to_cdr_base64_text("example/msg/Bytes", definition, r#"{"data":"AQID"}"#, ""),
        frame
    );
    assert!(json_to_cdr_text("example/msg/Bytes", definition, r#"{"data":"AQID"}"#).is_empty());
}

#[test]
fn special_float_json_is_valid_and_explicit() {
    assert_eq!(
        cdr_to_json_text("example/msg/Floats", "float32 value\n", "000100000000c07f"),
        r#"{"value":null}"#
    );
    assert_eq!(
        json_to_cdr_text("example/msg/Floats", "float32 value\n", r#"{"value":null}"#),
        "000100000000c07f"
    );
    assert_eq!(
        cdr_to_json_text(
            "example/msg/Floats64",
            "float64 value\n",
            "00010000000000000000f07f"
        ),
        r#"{"value":null}"#
    );
    assert_eq!(
        cdr_to_json_text("example/msg/Floats", "float32 value\n", "000100000000807f"),
        r#"{"value":null}"#
    );
}

#[test]
fn official_nested_twist() {
    let frame = "00010000000000000000f43f00000000000004c00000000000000e4000000000000012c000000000000015400000000000001bc0";
    let json = cdr_to_json_with_references_text(
        "geometry_msgs/msg/Twist",
        "Vector3 linear\nVector3 angular\n",
        frame,
        "geometry_msgs/msg/Vector3\nfloat64 x\nfloat64 y\nfloat64 z\n",
    );
    assert!(json.contains("\"linear\":{\"x\":1.25"));
    assert!(json.contains("\"z\":3.75"));
    assert!(
        !cdr_to_json_with_references_text(
            "geometry_msgs/msg/Twist",
            include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Twist.msg"),
            frame,
            &references(&[(
                "geometry_msgs/msg/Vector3",
                include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Vector3.msg")
            )]),
        )
        .is_empty()
    );
    assert_eq!(
        json_to_cdr_text(
            "std_msgs/msg/String",
            "string data\n",
            r#"{"data":"hello"}"#
        ),
        "000100000600000068656c6c6f00"
    );
    assert_eq!(
        json_to_cdr_with_references_text(
            "geometry_msgs/msg/Twist",
            "Vector3 linear\nVector3 angular\n",
            r#"{"linear":{"x":1.25,"y":-2.5,"z":3.75},"angular":{"x":-4.5,"y":5.25,"z":-6.75}}"#,
            "geometry_msgs/msg/Vector3\nfloat64 x\nfloat64 y\nfloat64 z\n",
        ),
        frame
    );
}

#[test]
fn compiled_schema_descriptor_reuses_parsed_schema() {
    let descriptor = compile_schema_text(
        "geometry_msgs/msg/Twist",
        "Vector3 linear\nVector3 angular\n",
        "geometry_msgs/msg/Vector3\nfloat64 x\nfloat64 y\nfloat64 z\n",
    );
    assert!(descriptor.starts_with(b"RSC\x01"));
    let frame = "00010000000000000000f43f00000000000004c00000000000000e4000000000000012c000000000000015400000000000001bc0";
    let json = cdr_to_json_compiled(&descriptor, &hex_bytes(frame));
    assert!(json.contains("\"linear\":{\"x\":1.25"));
    assert_eq!(
        json_to_cdr_compiled(
            &descriptor,
            r#"{"linear":{"x":1.25,"y":-2.5,"z":3.75},"angular":{"x":-4.5,"y":5.25,"z":-6.75}}"#,
        ),
        hex_bytes(frame)
    );

    let bytes_descriptor = compile_schema_text("example/msg/Bytes", "uint8[] data\n", "");
    let bytes = hex_bytes("0001000003000000010203");
    assert_eq!(
        cdr_to_json_compiled_base64(&bytes_descriptor, &bytes),
        r#"{"data":"AQID"}"#
    );
    assert_eq!(
        cdr_to_json_compiled_metadata(&bytes_descriptor, &bytes),
        r#"{"data":{"offset":8,"length":3}}"#
    );
    assert_eq!(
        json_to_cdr_compiled_base64(&bytes_descriptor, r#"{"data":"AQID"}"#),
        bytes
    );
    assert!(cdr_to_json_compiled(&descriptor[..4], &bytes).is_empty());
}

#[test]
fn large_float_array_round_trips_with_work_budget() {
    let values = (0..300)
        .map(|index| format!("{}", index as f64 + 0.5))
        .collect::<Vec<_>>()
        .join(",");
    let value = format!("{{\"data\":[{values}]}}");
    let frame = json_to_cdr_text("example/msg/Floats", "float64[] data\n", &value);
    assert!(!frame.is_empty());
    let decoded = cdr_to_json_text("example/msg/Floats", "float64[] data\n", &frame);
    assert!(decoded.contains("0.5"));
    assert_eq!(
        json_to_cdr_text("example/msg/Floats", "float64[] data\n", &decoded),
        frame
    );

    let ordinary_values = std::iter::repeat("0.5")
        .take(40_000)
        .collect::<Vec<_>>()
        .join(",");
    let ordinary = format!("{{\"data\":[{ordinary_values}]}}");
    let ordinary_frame = json_to_cdr_text("example/msg/Floats", "float64[] data\n", &ordinary);
    assert!(!ordinary_frame.is_empty());
    assert!(
        !cdr_to_json_text("example/msg/Floats", "float64[] data\n", &ordinary_frame).is_empty()
    );

    let subnormals = std::iter::repeat("5e-324")
        .take(300)
        .collect::<Vec<_>>()
        .join(",");
    let hostile = format!("{{\"data\":[{subnormals}]}}");
    let hostile_frame = json_to_cdr_text("example/msg/Floats", "float64[] data\n", &hostile);
    assert!(!hostile_frame.is_empty());
    assert!(cdr_to_json_text("example/msg/Floats", "float64[] data\n", &hostile_frame).is_empty());

    let points = std::iter::repeat("{\"x\":5e-324,\"y\":5e-324,\"z\":5e-324}")
        .take(300)
        .collect::<Vec<_>>()
        .join(",");
    let nested = format!("{{\"points\":[{points}]}}");
    let point_definition = "geometry_msgs/msg/Point[] points\n";
    let point_reference = "geometry_msgs/msg/Point\nfloat64 x\nfloat64 y\nfloat64 z\n";
    let nested_frame = json_to_cdr_with_references_text(
        "example/msg/Points",
        point_definition,
        &nested,
        point_reference,
    );
    assert!(!nested_frame.is_empty());
    assert!(
        cdr_to_json_with_references_text(
            "example/msg/Points",
            point_definition,
            &nested_frame,
            point_reference,
        )
        .is_empty()
    );
}

#[test]
fn malformed_frames_fail_closed() {
    for end in 0..=16 {
        let frame = "000100000600000068656c6c6f00";
        let _ = cdr_to_json_text(
            "std_msgs/msg/String",
            "string data\n",
            &frame[..end.min(frame.len())],
        );
    }
    assert!(cdr_to_json_text("std_msgs/msg/String", "string data\n", "000500000000").is_empty());
    assert!(json_to_cdr_text("std_msgs/msg/String", "string data\n", "{}").is_empty());
}

#[test]
fn official_jazzy_capture_corpus_decodes() {
    let header = (
        "std_msgs/msg/Header",
        include_str!("fixtures/ros_schema/jazzy/official/std_msgs/msg/Header.msg"),
    );
    let time = (
        "builtin_interfaces/msg/Time",
        include_str!("fixtures/ros_schema/jazzy/official/builtin_interfaces/msg/Time.msg"),
    );
    let vector3 = (
        "geometry_msgs/msg/Vector3",
        include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Vector3.msg"),
    );
    let quaternion = (
        "geometry_msgs/msg/Quaternion",
        include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Quaternion.msg"),
    );
    let point = (
        "geometry_msgs/msg/Point",
        include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Point.msg"),
    );
    let pose = (
        "geometry_msgs/msg/Pose",
        include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Pose.msg"),
    );
    let pose_covariance = (
        "geometry_msgs/msg/PoseWithCovariance",
        include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/PoseWithCovariance.msg"),
    );
    let twist = (
        "geometry_msgs/msg/Twist",
        include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Twist.msg"),
    );
    let twist_covariance = (
        "geometry_msgs/msg/TwistWithCovariance",
        include_str!(
            "fixtures/ros_schema/jazzy/official/geometry_msgs/msg/TwistWithCovariance.msg"
        ),
    );
    let transform = (
        "geometry_msgs/msg/Transform",
        include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Transform.msg"),
    );
    let transform_stamped = (
        "geometry_msgs/msg/TransformStamped",
        include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/TransformStamped.msg"),
    );
    let point_field = (
        "sensor_msgs/msg/PointField",
        include_str!("fixtures/ros_schema/jazzy/official/sensor_msgs/msg/PointField.msg"),
    );
    let map_meta = (
        "nav_msgs/msg/MapMetaData",
        include_str!("fixtures/ros_schema/jazzy/official/nav_msgs/msg/MapMetaData.msg"),
    );
    let cases = [
        (
            "std_msgs/msg/String",
            include_str!("fixtures/ros_schema/jazzy/official/std_msgs/msg/String.msg"),
            String::new(),
        ),
        (
            "std_msgs/msg/Empty",
            include_str!("fixtures/ros_schema/jazzy/official/std_msgs/msg/Empty.msg"),
            String::new(),
        ),
        (
            "geometry_msgs/msg/Twist",
            include_str!("fixtures/ros_schema/jazzy/official/geometry_msgs/msg/Twist.msg"),
            references(&[vector3]),
        ),
        (
            "sensor_msgs/msg/Imu",
            include_str!("fixtures/ros_schema/jazzy/official/sensor_msgs/msg/Imu.msg"),
            references(&[header, time, quaternion, vector3]),
        ),
        (
            "sensor_msgs/msg/LaserScan",
            include_str!("fixtures/ros_schema/jazzy/official/sensor_msgs/msg/LaserScan.msg"),
            references(&[header, time]),
        ),
        (
            "nav_msgs/msg/Odometry",
            include_str!("fixtures/ros_schema/jazzy/official/nav_msgs/msg/Odometry.msg"),
            references(&[
                header,
                time,
                pose_covariance,
                pose,
                point,
                quaternion,
                twist_covariance,
                twist,
                vector3,
            ]),
        ),
        (
            "tf2_msgs/msg/TFMessage",
            include_str!("fixtures/ros_schema/jazzy/official/tf2_msgs/msg/TFMessage.msg"),
            references(&[
                transform_stamped,
                header,
                time,
                transform,
                vector3,
                quaternion,
            ]),
        ),
        (
            "sensor_msgs/msg/PointCloud2",
            include_str!("fixtures/ros_schema/jazzy/official/sensor_msgs/msg/PointCloud2.msg"),
            references(&[header, time, point_field]),
        ),
        (
            "nav_msgs/msg/OccupancyGrid",
            include_str!("fixtures/ros_schema/jazzy/official/nav_msgs/msg/OccupancyGrid.msg"),
            references(&[header, time, map_meta, pose, point, quaternion]),
        ),
        (
            "std_msgs/msg/String",
            include_str!("fixtures/ros_schema/jazzy/official/std_msgs/msg/String.msg"),
            String::new(),
        ),
    ];
    let lines = include_str!("fixtures/ros_cdr/jazzy/official/captures.jsonl").lines();
    for (line, (expected_type, definition, refs)) in lines.zip(cases) {
        let (type_name, hex) = capture(line);
        assert_eq!(type_name, expected_type);
        let json = cdr_to_json_with_references_text(type_name, definition, hex, &refs);
        assert!(
            !json.is_empty(),
            "failed to decode official {type_name} capture refs={refs:?} hex={hex} definition={definition:?}"
        );
    }
}

#[test]
fn byte_mutation_truncation_and_budget_fail_closed() {
    let frame = "00010000000000000000f43f00000000000004c00000000000000e4000000000000012c000000000000015400000000000001bc0";
    let references = "geometry_msgs/msg/Vector3\nfloat64 x\nfloat64 y\nfloat64 z\n";
    for end in 0..=frame.len() {
        let result = cdr_to_json_with_references_text(
            "geometry_msgs/msg/Twist",
            "Vector3 linear\nVector3 angular\n",
            &frame[..end],
            references,
        );
        assert!(result.len() <= 16 * 1024 * 1024);
    }
    let bytes = frame.as_bytes();
    for index in 0..bytes.len() {
        for mask in [1u8, 0x80] {
            let mut mutated = bytes.to_vec();
            mutated[index] ^= mask;
            if let Ok(value) = core::str::from_utf8(&mutated) {
                let _ = cdr_to_json_with_references_text(
                    "geometry_msgs/msg/Twist",
                    "Vector3 linear\nVector3 angular\n",
                    value,
                    references,
                );
            }
        }
    }
    assert!(
        cdr_to_json_text(
            "sensor_msgs/msg/LaserScan",
            "float32[] ranges\n",
            "00010000ffffffff"
        )
        .is_empty()
    );
    assert!(
        cdr_to_json_text("std_msgs/msg/String", "string data\n", "00010000ffffffff").is_empty()
    );
}

#[test]
fn allocation_failures_fail_closed() {
    FAIL_AT.with(|value| value.set(usize::MAX));
    ATTEMPTS.with(|value| value.set(0));
    let baseline = cdr_to_json_text(
        "std_msgs/msg/String",
        "string data\n",
        "000100000600000068656c6c6f00",
    );
    let attempts = ATTEMPTS.with(Cell::get);
    assert!(!baseline.is_empty());
    assert!(attempts > 0);

    for fail_at in 0..attempts {
        FAIL_AT.with(|value| value.set(fail_at));
        ATTEMPTS.with(|value| value.set(0));
        let result = cdr_to_json_text(
            "std_msgs/msg/String",
            "string data\n",
            "000100000600000068656c6c6f00",
        );
        FAIL_AT.with(|value| value.set(usize::MAX));
        assert!(result.is_empty());
    }
}
