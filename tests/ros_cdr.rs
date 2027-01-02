//! Tests of the Rust that `snek rs emit` writes. Every call that `Schema` makes also goes to `parity.tsv`
//! beside the test's binary, which `ros_cdr.mjs` replays to check that WASM gives the same results.

use ros_cdr::CdrError::{self, *};
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::collections::HashSet;
use std::fmt::Write as _;
use std::fs::{self, File};
use std::io::Write as _;
use std::sync::{LazyLock, Mutex};

struct TestAlloc;

thread_local! {
    static FAIL_AT: Cell<usize> = const { Cell::new(usize::MAX) };
    static ATTEMPTS: Cell<usize> = const { Cell::new(0) };
    static LIVE: Cell<isize> = const { Cell::new(0) };
    static PEAK: Cell<isize> = const { Cell::new(0) };
}

unsafe impl GlobalAlloc for TestAlloc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let attempt = ATTEMPTS.get();
        ATTEMPTS.set(attempt.saturating_add(1));
        if attempt == FAIL_AT.get() {
            return std::ptr::null_mut();
        }
        LIVE.set(LIVE.get() + layout.size() as isize);
        PEAK.set(PEAK.get().max(LIVE.get()));
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        LIVE.set(LIVE.get() - layout.size() as isize);
        unsafe { System.dealloc(pointer, layout) }
    }
}

#[global_allocator]
static ALLOCATOR: TestAlloc = TestAlloc;

/// Larger calls aren't replayed, to keep the file small.
const MAX_REPLAYED: usize = 16 * 1024;

static PARITY: LazyLock<Mutex<File>> = LazyLock::new(|| {
    let path = std::env::current_exe().unwrap();
    Mutex::new(File::create(path.with_file_name("parity.tsv")).unwrap())
});

fn hex(bytes: &[u8]) -> String {
    let mut text = String::with_capacity(bytes.len() * 2);
    for byte in bytes {
        write!(text, "{byte:02x}").unwrap();
    }
    text
}

fn unhex(text: &str) -> Vec<u8> {
    let digits = text.as_bytes().chunks_exact(2);
    assert!(digits.remainder().is_empty());
    digits
        .map(|pair| u8::from_str_radix(std::str::from_utf8(pair).unwrap(), 16).unwrap())
        .collect()
}

fn record(operation: &str, inputs: &[&[u8]], result: Result<&[u8], CdrError>) {
    if inputs.iter().map(|input| input.len()).sum::<usize>() > MAX_REPLAYED {
        return;
    }
    let inputs: Vec<String> = inputs.iter().map(|input| hex(input)).collect();
    let (tag, output) = match result {
        Ok(output) => ("Ok".to_string(), hex(output)),
        Err(error) => (format!("{error:?}"), String::new()),
    };
    let line = format!("{operation}\t{}\t{tag}\t{output}\n", inputs.join("\t"));
    PARITY.lock().unwrap().write_all(line.as_bytes()).unwrap();
}

fn hash_type_description(definition_json: &str) -> Result<String, CdrError> {
    let result = ros_cdr::hash_type_description(definition_json);
    record(
        "hash_type_description",
        &[definition_json.as_bytes()],
        result.as_deref().map(str::as_bytes).map_err(|error| *error),
    );
    result
}

fn ros2msg_from_type_description(definition_json: &str) -> Result<String, CdrError> {
    let result = ros_cdr::ros2msg_from_type_description(definition_json);
    record(
        "ros2msg_from_type_description",
        &[definition_json.as_bytes()],
        result.as_deref().map(str::as_bytes).map_err(|error| *error),
    );
    result
}

fn json_schema_from_type_description(definition_json: &str) -> Result<String, CdrError> {
    let result = ros_cdr::json_schema_from_type_description(definition_json);
    record(
        "json_schema_from_type_description",
        &[definition_json.as_bytes()],
        result.as_deref().map(str::as_bytes).map_err(|error| *error),
    );
    result
}

struct Schema(Vec<u8>, ros_cdr::CompiledSchema);

impl std::fmt::Debug for Schema {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_tuple("Schema").field(&self.0).finish()
    }
}

impl Schema {
    fn new(type_name: &str, definition: &str, references: &str) -> Result<Self, CdrError> {
        let result = ros_cdr::compile_schema_text(type_name, definition, references);
        let inputs = [type_name, definition, references].map(str::as_bytes);
        record(
            "compile_schema_text",
            &inputs,
            result.as_deref().map_err(|error| *error),
        );
        result.and_then(|bytes| {
            let schema = ros_cdr::open_schema(&bytes)?;
            Ok(Self(bytes, schema))
        })
    }

    fn from_idl(type_name: &str, definition: &str, references: &str) -> Result<Self, CdrError> {
        let result = ros_cdr::compile_idl_text(type_name, definition, references);
        let inputs = [type_name, definition, references].map(str::as_bytes);
        record(
            "compile_idl_text",
            &inputs,
            result.as_deref().map_err(|error| *error),
        );
        result.and_then(|bytes| {
            let schema = ros_cdr::open_schema(&bytes)?;
            Ok(Self(bytes, schema))
        })
    }

    fn from_type_description(definition_json: &str) -> Result<Self, CdrError> {
        let result = ros_cdr::compile_type_description(definition_json);
        let inputs = [definition_json.as_bytes()];
        record(
            "compile_type_description",
            &inputs,
            result.as_deref().map_err(|error| *error),
        );
        result.and_then(|bytes| {
            let schema = ros_cdr::open_schema(&bytes)?;
            Ok(Self(bytes, schema))
        })
    }

    fn of(definition: &str) -> Self {
        Self::new("example/msg/Test", definition, "").unwrap()
    }

    fn call<T: AsRef<[u8]>>(
        &self,
        operation: &str,
        input: &[u8],
        result: Result<T, CdrError>,
    ) -> Result<T, CdrError> {
        let output = result.as_ref().map(AsRef::as_ref).map_err(|error| *error);
        record(operation, &[&self.0, input], output);
        result
    }

    fn decode(&self, frame: &[u8]) -> Result<String, CdrError> {
        self.call("cdr_to_json", frame, ros_cdr::cdr_to_json(&self.1, frame))
    }

    fn decode_base64(&self, frame: &[u8]) -> Result<String, CdrError> {
        let result = ros_cdr::cdr_to_json_base64(&self.1, frame);
        self.call("cdr_to_json_base64", frame, result)
    }

    fn decode_metadata(&self, frame: &[u8]) -> Result<String, CdrError> {
        let result = ros_cdr::cdr_to_json_metadata(&self.1, frame);
        self.call("cdr_to_json_metadata", frame, result)
    }

    fn encode(&self, json: &str) -> Result<Vec<u8>, CdrError> {
        let result = ros_cdr::json_to_cdr(&self.1, json);
        self.call("json_to_cdr", json.as_bytes(), result)
    }

    fn encode_base64(&self, json: &str) -> Result<Vec<u8>, CdrError> {
        let result = ros_cdr::json_to_cdr_base64(&self.1, json);
        self.call("json_to_cdr_base64", json.as_bytes(), result)
    }

    fn encode_with_blobs(&self, json: &str, blobs: &[u8]) -> Result<Vec<u8>, CdrError> {
        let result = ros_cdr::json_to_cdr_with_blobs(&self.1, json, blobs);
        let output = result.as_deref().map_err(|error| *error);
        let inputs = [&self.0, json.as_bytes(), blobs];
        record("json_to_cdr_with_blobs", &inputs, output);
        result
    }

    /// Check both directions of a value whose frame has no padding that isn't zero.
    #[track_caller]
    fn check(&self, json: &str, frame: &str) {
        assert_eq!(hex(&self.encode(json).unwrap()), frame, "{json}");
        assert_eq!(self.decode(&unhex(frame)).unwrap(), json, "{frame}");
    }
}

/// SplitMix64, so that every run tests the same values.
struct Random(u64);

impl Random {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut value = self.0;
        value = (value ^ (value >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        value = (value ^ (value >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        value ^ (value >> 31)
    }

    fn below(&mut self, limit: usize) -> usize {
        (self.next() % limit as u64) as usize
    }

    fn shuffle<T>(&mut self, items: &mut [T]) {
        for end in (1..items.len()).rev() {
            items.swap(end, self.below(end + 1));
        }
    }
}

fn definition(type_name: &str) -> String {
    let path = match type_name {
        "example/msg/Everything" => "tests/fixtures/ros_cdr/jazzy/xcdr2/Everything.msg".to_string(),
        _ => format!("tests/fixtures/ros_schema/jazzy/official/{type_name}.msg"),
    };
    fs::read_to_string(&path).unwrap_or_else(|error| panic!("{path}: {error}"))
}

/// The messages that a type refers to, each before those that it refers to itself: `Header` before `Time`.
fn dependencies(type_name: &str, found: &mut Vec<(String, String)>) {
    let package = type_name.split('/').next().unwrap();
    for line in definition(type_name).lines() {
        let field = line.split('#').next().unwrap().split_whitespace().next();
        let Some(ty) = field.map(|ty| ty.split('[').next().unwrap()) else {
            continue;
        };
        let name = match ty.split_once('/') {
            Some((package, name)) => format!("{package}/msg/{}", name.trim_start_matches("msg/")),
            None if ty == "Header" => "std_msgs/msg/Header".to_string(),
            None if ty.starts_with(char::is_uppercase) => format!("{package}/msg/{ty}"),
            None => continue,
        };
        if !found.iter().any(|(other, _)| *other == name) {
            found.push((name.clone(), definition(&name)));
            dependencies(&name, found);
        }
    }
}

fn join(references: &[(String, String)]) -> String {
    let records: Vec<_> = references
        .iter()
        .map(|(name, text)| format!("{name}\n{text}"))
        .collect();
    records.join("\n===\n")
}

fn official(type_name: &str) -> Schema {
    let mut references = Vec::new();
    dependencies(type_name, &mut references);
    Schema::new(type_name, &definition(type_name), &join(&references)).unwrap()
}

struct Capture {
    type_name: String,
    frame: Vec<u8>,
    json: String,
}

fn captures(directory: &str) -> Vec<Capture> {
    let path = format!("tests/fixtures/ros_cdr/jazzy/{directory}/captures.jsonl");
    let text = fs::read_to_string(path).unwrap();
    let parse = |line: &str| {
        let (_, rest) = line.split_once("\"type\": \"").unwrap();
        let (type_name, rest) = rest.split_once("\", \"hex\": \"").unwrap();
        let (frame, rest) = rest.split_once("\", \"json\": ").unwrap();
        let json = rest.strip_suffix('}').unwrap().to_string();
        Capture {
            type_name: type_name.to_string(),
            frame: unhex(frame),
            json,
        }
    };
    text.lines().map(parse).collect()
}

#[test]
fn official_captures_round_trip() {
    let captures = captures("official");
    assert_eq!(captures.len(), 10);
    for Capture {
        type_name,
        frame,
        json,
    } in captures
    {
        let schema = official(&type_name);
        assert_eq!(schema.decode(&frame).unwrap(), json, "{type_name}");
        let encoded = schema.encode(&json).unwrap();
        assert_eq!(schema.decode(&encoded).unwrap(), json, "{type_name}");
        assert_eq!(encoded.len(), frame.len(), "{type_name}");
        if frame[1] == 0 {
            continue;
        }
        // Some writers leave garbage in the padding, where we write zeros. Nothing else may differ.
        for index in 0..frame.len() {
            if encoded[index] != frame[index] {
                assert_eq!(encoded[index], 0, "{type_name} at {index}");
                let mut cleared = frame.clone();
                cleared[index] = 0;
                assert_eq!(
                    schema.decode(&cleared).unwrap(),
                    json,
                    "{type_name} at {index}"
                );
            }
        }
    }
}

#[test]
fn xcdr2_captures_round_trip() {
    let captures = captures("xcdr2");
    let kinds: HashSet<_> = captures
        .iter()
        .map(|capture| (capture.type_name.as_str(), capture.frame[1]))
        .collect();
    for type_name in [
        "std_msgs/msg/String",
        "std_msgs/msg/Empty",
        "geometry_msgs/msg/Twist",
        "tf2_msgs/msg/TFMessage",
        "sensor_msgs/msg/PointCloud2",
        "example/msg/Everything",
    ] {
        assert!(
            kinds.contains(&(type_name, 7)) && kinds.contains(&(type_name, 9)),
            "{type_name}"
        );
    }
    assert!(
        kinds.contains(&("example/msg/Everything", 6))
            && kinds.contains(&("example/msg/Everything", 8))
    );
    for Capture {
        type_name,
        frame,
        json,
    } in captures
    {
        let schema = official(&type_name);
        assert_eq!(
            schema.decode(&frame).unwrap(),
            json,
            "{type_name} {}",
            hex(&frame)
        );
        let encoded = schema.encode(&json).unwrap();
        assert_eq!(schema.decode(&encoded).unwrap(), json, "{type_name}");
        // The representation has to be the one that the header names.
        for other in [1, 7, 9] {
            let mut changed = frame.clone();
            changed[1] = other;
            let same = other == frame[1]
                || matches!(
                    type_name.as_str(),
                    "std_msgs/msg/String" | "std_msgs/msg/Empty"
                ) && other + frame[1] == 8;
            if frame[1] % 2 == 1 && !same && type_name != "geometry_msgs/msg/Twist" {
                assert_ne!(
                    schema.decode(&changed),
                    Ok(json.clone()),
                    "{type_name} {other}"
                );
            }
        }
    }
}

#[test]
fn metadata_of_a_capture_points_at_its_bytes() {
    for Capture {
        type_name, frame, ..
    } in captures("xcdr2")
    {
        if type_name != "sensor_msgs/msg/PointCloud2" {
            continue;
        }
        let json = official(&type_name).decode_metadata(&frame).unwrap();
        let (_, rest) = json.split_once("\"data\":{\"offset\":").unwrap();
        let (offset, rest) = rest.split_once(",\"length\":").unwrap();
        let length: usize = rest.split_once('}').unwrap().0.parse().unwrap();
        let offset: usize = offset.parse().unwrap();
        assert_eq!(
            frame[offset..offset + length],
            [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]
        );
    }
}

#[test]
fn empty_messages_are_one_byte() {
    let schema = Schema::new("std_msgs/msg/Empty", "", "").unwrap();
    schema.check("{}", "0001000000000000");
    for (frame, expected) in [
        ("0001000000", Ok("{}")),
        ("0001000300", Ok("{}")),
        ("000100000000", Err(InvalidFrame)),
        ("00010000000000", Err(InvalidFrame)),
        ("000100000000000000", Err(InvalidFrame)),
        ("00010000", Err(InvalidFrame)),
        ("0007000000", Ok("{}")),
        ("00090000010000000", Err(InvalidFrame)),
    ] {
        let frame = unhex(&frame[..frame.len() / 2 * 2]);
        assert_eq!(
            schema.decode(&frame).as_deref(),
            expected.as_ref().map(|json| *json),
            "{}",
            hex(&frame)
        );
    }
    assert_eq!(
        schema.encode("{\"structure_needs_at_least_one_member\":0}"),
        Err(UnknownField)
    );
    let nested = Schema::new(
        "example/msg/Nested",
        "std_msgs/Empty trigger\nuint8 mode\n",
        "std_msgs/msg/Empty\n",
    );
    nested
        .unwrap()
        .check(r#"{"trigger":{},"mode":5}"#, "000100000005");
    // ROS IDL declares the placeholder as an octet.
    Schema::new(
        "std_msgs/msg/Empty",
        "byte structure_needs_at_least_one_member\n",
        "",
    )
    .unwrap()
    .check("{}", "0001000000000000");
    // Only the type that ROS gives the placeholder makes a message empty.
    Schema::new(
        "example/msg/Named",
        "string structure_needs_at_least_one_member\n",
        "",
    )
    .unwrap()
    .check(
        r#"{"structure_needs_at_least_one_member":"a"}"#,
        "00010000020000006100",
    );
}

#[test]
fn scalars_have_exact_ranges() {
    let cases: &[(&str, &[(&str, &str)], &[&str])] = &[
        (
            "bool",
            &[("true", "01"), ("false", "00")],
            &["1", "0", "\"true\"", "True", "null", "tru", "truee"],
        ),
        (
            "int8",
            &[("-128", "80"), ("127", "7f")],
            &["-129", "128", "\"1\""],
        ),
        (
            "uint8",
            &[("0", "00"), ("255", "ff")],
            &["-1", "256", "\"1\""],
        ),
        ("byte", &[("255", "ff")], &["256"]),
        ("char", &[("255", "ff")], &["256", "\"a\""]),
        (
            "int16",
            &[("-32768", "0080"), ("32767", "ff7f")],
            &["-32769", "32768", "\"1\""],
        ),
        ("uint16", &[("65535", "ffff")], &["-1", "65536", "\"1\""]),
        (
            "wchar",
            &[("4660", "3412"), ("65535", "ffff")],
            &["65536", "\"a\""],
        ),
        (
            "int32",
            &[("-2147483648", "00000080"), ("2147483647", "ffffff7f")],
            &["-2147483649", "2147483648", "\"1\""],
        ),
        (
            "uint32",
            &[("4294967295", "ffffffff")],
            &[
                "-1",
                "4294967296",
                "\"7\"",
                "007",
                "1.0",
                "1e2",
                "+1",
                "0x1",
                "-",
                "",
            ],
        ),
        (
            "int64",
            &[
                ("\"-9223372036854775808\"", "0000000000000080"),
                ("\"9223372036854775807\"", "ffffffffffffff7f"),
            ],
            &[
                "\"-9223372036854775809\"",
                "9223372036854775808",
                "\"1",
                "\" 1\"",
                "\"1 \"",
                "\"\"",
                "\"01\"",
                "\"1.0\"",
            ],
        ),
        (
            "uint64",
            &[("\"18446744073709551615\"", "ffffffffffffffff")],
            &[
                "\"18446744073709551616\"",
                "-1",
                "\"-1\"",
                "99999999999999999999999999",
            ],
        ),
        (
            "float32",
            &[("1.25", "0000a03f"), ("-0.0", "00000080")],
            &[
                "\"1\"", "1e39", "-1e39", "NaN", "Infinity", "+1.0", ".5", "1.", "01.5", "1e",
                "1e+", "-", "--1", "1.5.5", "0x1p3",
            ],
        ),
        (
            "float64",
            &[("1.25", "000000000000f43f")],
            &["\"1\"", "1e309", "nul", "inf", "1_0", "+1.0", ".5", "1."],
        ),
        (
            "string",
            &[
                ("\"\"", "0100000000"),
                ("\"hello\"", "0600000068656c6c6f00"),
            ],
            &["hello", "1", "null", "\"a", "[]"],
        ),
    ];
    for (ty, valid, invalid) in cases {
        let schema = Schema::of(&format!("{ty} value\n"));
        for (json, body) in *valid {
            schema.check(&format!("{{\"value\":{json}}}"), &format!("00010000{body}"));
        }
        for json in *invalid {
            let json = format!("{{\"value\":{json}}}");
            assert_eq!(schema.encode(&json), Err(InvalidJson), "{ty} {json}");
        }
    }
    // A 64-bit integer may also be a number.
    let schema = Schema::of("int64 signed\nuint64 unsigned\n");
    let frame = schema.encode(r#"{"signed":-9223372036854775808,"unsigned":18446744073709551615}"#);
    assert_eq!(
        hex(&frame.unwrap()),
        "000100000000000000000080ffffffffffffffff"
    );
    assert_eq!(
        Schema::of("bool value\n").decode(&[0, 1, 0, 0, 2]),
        Err(InvalidFrame)
    );
}

#[test]
fn objects_are_strict_and_may_be_in_any_order() {
    let schema = Schema::of("float64 linear\nfloat64 angular\n");
    let frame = "00010000000000000000f43f00000000000004c0";
    schema.check(r#"{"linear":1.25,"angular":-2.5}"#, frame);
    for json in [
        r#"{"angular":-2.5,"linear":1.25}"#,
        "\r\n\t { \"angular\" : -2.5 , \"linear\" : 125e-2 } \n",
        r#"{"\u0061ngular":-25E-1,"line\u0061r":1.25}"#,
    ] {
        assert_eq!(hex(&schema.encode(json).unwrap()), frame, "{json}");
    }
    for (json, error) in [
        (r#"{"linear":1.25,"angular":-2.5,"extra":0}"#, UnknownField),
        (r#"{"extra":0,"linear":1.25,"angular":-2.5}"#, UnknownField),
        (r#"{"linear ":1.25,"angular":-2.5}"#, UnknownField),
        (
            r#"{"linear":1.25,"linear":1.25,"angular":-2.5}"#,
            DuplicateField,
        ),
        (
            r#"{"linear":1.25,"angular":-2.5,"linear":1.25}"#,
            DuplicateField,
        ),
        (r#"{"angular":1.25,"\u0061ngular":-2.5}"#, DuplicateField),
        (r#"{"linear":1.25}"#, MissingField),
        (r#"{"angular":1.25}"#, MissingField),
        ("{}", MissingField),
        (r#"{"linear":1.25,"angular":-2.5,}"#, InvalidJson),
        (r#"{,"linear":1.25,"angular":-2.5}"#, InvalidJson),
        (r#"{"linear":1.25 "angular":-2.5}"#, InvalidJson),
        (r#"{"linear" 1.25,"angular":-2.5}"#, InvalidJson),
        (r#"{"linear":1.25,"angular":-2.5"#, InvalidJson),
        (r#"{"linear":1.25,"angular":-2.5]"#, InvalidJson),
        (r#"{"linear":1.25,"angular":-2.5} x"#, InvalidJson),
        (r#"{"linear":1.25,"angular":-2.5}{}"#, InvalidJson),
        (r#"{"linear":[1.25},"angular":-2.5}"#, InvalidJson),
        (r#"{"linear":{"a":1],"angular":-2.5}"#, InvalidJson),
        (r#"{"linear":,"angular":-2.5}"#, InvalidJson),
        (r#"{linear:1.25,"angular":-2.5}"#, InvalidJson),
        (r#"[1.25,-2.5]"#, InvalidJson),
        ("", InvalidJson),
        ("null", InvalidJson),
        ("{", InvalidJson),
    ] {
        assert_eq!(schema.encode(json), Err(error), "{json}");
    }
}

#[test]
fn shuffled_objects_encode_as_ordered_ones() {
    let mut random = Random(1);
    let definition: String = (0..200)
        .map(|index| format!("uint32 field_{index}\n"))
        .collect();
    let schema = Schema::of(&definition);
    let mut members: Vec<_> = (0..200)
        .map(|index| format!("\"field_{index}\":{index}"))
        .collect();
    let frame = schema
        .encode(&format!("{{{}}}", members.join(",")))
        .unwrap();
    let expected: Vec<u8> = (0..200u32).flat_map(u32::to_le_bytes).collect();
    assert_eq!(frame[4..], expected);
    for _ in 0..20 {
        random.shuffle(&mut members);
        assert_eq!(
            schema
                .encode(&format!("{{{}}}", members.join(",")))
                .unwrap(),
            frame
        );
        let doubled = format!("{{{},{}}}", members.join(","), members[random.below(200)]);
        assert_eq!(schema.encode(&doubled), Err(DuplicateField));
        assert_eq!(
            schema.encode(&format!("{{{}}}", members[1..].join(","))),
            Err(MissingField)
        );
    }
    // Reordering has to work at every level.
    let twist = official("geometry_msgs/msg/Twist");
    assert_eq!(
        twist.encode(r#"{"angular":{"z":6,"x":4,"y":5},"linear":{"y":2,"z":3,"x":1}}"#),
        twist.encode(r#"{"linear":{"x":1,"y":2,"z":3},"angular":{"x":4,"y":5,"z":6}}"#)
    );
}

#[test]
fn strings_are_bounded_unicode_without_nul() {
    let schema = Schema::of("string data\n");
    schema.check(
        "{\"data\":\"h\u{e9}llo \u{1f600}\"}",
        "000100000c00000068c3a96c6c6f20f09f988000",
    );
    schema.check(
        r#"{"data":"\"\\\u0008\u000c\n\r\t\u0001/"}"#,
        "000100000a000000225c080c0a0d09012f00",
    );
    for (json, text) in [
        (r#""\uD83D\uDE00""#, "\u{1f600}"),
        (r#""\ud83d\ude00\u00e9\/""#, "\u{1f600}\u{e9}/"),
        (r#""\uffff""#, "\u{ffff}"),
        (r#""\b\f""#, "\u{8}\u{c}"),
    ] {
        let frame = schema.encode(&format!("{{\"data\":{json}}}")).unwrap();
        assert_eq!(&frame[8..frame.len() - 1], text.as_bytes());
    }
    for json in [
        r"\uD83D",
        r"\uD83Dx",
        r"\uD83D\u0041",
        r"\uDE00",
        r"\u12",
        r"\u12g4",
        r"\x41",
        r"\",
        r"\u0000",
        "a\nb",
        "a\u{0}b",
        "a\u{1f}",
    ] {
        let json = format!("{{\"data\":\"{json}\"}}");
        assert_eq!(schema.encode(&json), Err(InvalidJson), "{json:?}");
    }
    for (body, why) in [
        ("00000000", "no terminator"),
        ("0200000061", "truncated"),
        ("020000006162", "unterminated"),
        ("0400000061006200", "interior NUL"),
        ("0200000000 00", "only NULs"),
        ("03000000c32800", "invalid UTF-8"),
        ("04000000eda08000", "surrogate"),
        ("ffffffff", "huge"),
    ] {
        let frame = unhex(&format!("00010000{}", body.replace(' ', "")));
        assert_eq!(schema.decode(&frame), Err(InvalidFrame), "{why}");
    }

    let bounded = Schema::of("string<=3 value\n");
    bounded.check(r#"{"value":"abc"}"#, "000100000400000061626300");
    assert_eq!(bounded.encode(r#"{"value":"four"}"#), Err(InvalidJson));
    assert_eq!(
        bounded.encode("{\"value\":\"\u{e9}\u{e9}\"}"),
        Err(InvalidJson)
    );
    assert_eq!(bounded.encode(r#"{"value":"a\u0000b"}"#), Err(InvalidJson));
    assert_eq!(
        bounded.decode(&unhex("0001000005000000666f757200")),
        Err(InvalidFrame)
    );
    let elements = Schema::of("string<=1[] values\n");
    assert_eq!(
        elements.encode(r#"{"values":["a","ab"]}"#),
        Err(InvalidJson)
    );
}

#[test]
fn arrays_and_sequences_are_bounded() {
    let schema = Schema::of("uint8 first\nuint16[2] fixed\nuint32[<=2] bounded\nfloat64[] free\n");
    schema.check(
        r#"{"first":1,"fixed":[2,3],"bounded":[4],"free":[5.0]}"#,
        "000100000100020003000000010000000400000001000000000000000000000000001440",
    );
    for json in [
        r#"{"first":1,"fixed":[2],"bounded":[],"free":[]}"#,
        r#"{"first":1,"fixed":[2,3,4],"bounded":[],"free":[]}"#,
        r#"{"first":1,"fixed":[],"bounded":[],"free":[]}"#,
        r#"{"first":1,"fixed":[2,3],"bounded":[1,2,3],"free":[]}"#,
        r#"{"first":1,"fixed":[2,3],"bounded":[1,],"free":[]}"#,
        r#"{"first":1,"fixed":[2,3],"bounded":[,1],"free":[]}"#,
        r#"{"first":1,"fixed":[2,3],"bounded":[1 2],"free":[]}"#,
        r#"{"first":1,"fixed":[2,3],"bounded":[1},"free":[]}"#,
        r#"{"first":1,"fixed":[2,3],"bounded":1,"free":[]}"#,
        r#"{"first":1,"fixed":[2,3],"bounded":{},"free":[]}"#,
    ] {
        assert_eq!(schema.encode(json), Err(InvalidJson), "{json}");
    }
    let bounded = Schema::of("uint8[<=2] value\n");
    assert_eq!(
        bounded.decode(&unhex("0001000003000000010203")),
        Err(InvalidFrame)
    );
    let free = Schema::of("uint32[] value\n");
    assert_eq!(
        free.decode(&unhex("00010000ffffffff")),
        Err(PayloadTooLarge)
    );
    assert_eq!(
        free.decode(&unhex("0001000001001000")),
        Err(PayloadTooLarge)
    );
    assert_eq!(free.decode(&unhex("0001000000001000")), Err(InvalidFrame));
}

#[test]
fn base64_is_strict() {
    let schema = Schema::of("uint8[] data\n");
    for (text, body) in [
        ("", ""),
        ("AQ==", "01"),
        ("AQI=", "0102"),
        ("AQID", "010203"),
        ("/+8A", "ffef00"),
    ] {
        let json = format!("{{\"data\":\"{text}\"}}");
        let frame = format!("00010000{:02x}000000{body}", body.len() / 2);
        assert_eq!(hex(&schema.encode_base64(&json).unwrap()), frame);
        assert_eq!(schema.decode_base64(&unhex(&frame)).unwrap(), json);
    }
    for text in [
        "A", "AQ", "AQI", "AQ=", "AQ===", "====", "A===", "AQ==AQ==", "AQ=D", "A=ID", "AR==",
        "AQJ=", "AQ I", "AQ\\nID", "AQ-_", "AQID=", "=",
    ] {
        let json = format!("{{\"data\":\"{text}\"}}");
        assert_eq!(schema.encode_base64(&json), Err(InvalidJson), "{text}");
    }
    // Escapes may spell any character of a JSON string.
    let escaped = schema.encode_base64(r#"{"data":"\/+8\u0041"}"#).unwrap();
    assert_eq!(hex(&escaped), "0001000003000000ffef00");
    assert_eq!(schema.encode_base64(r#"{"data":"AQID}"#), Err(InvalidJson));
    assert_eq!(
        schema.encode_base64(r#"{"data":[1,2,3]}"#),
        Err(InvalidJson)
    );
    assert_eq!(schema.encode(r#"{"data":"AQID"}"#), Err(InvalidJson));
    let fixed = Schema::of("uint8[2] data\n");
    assert_eq!(
        hex(&fixed.encode_base64(r#"{"data":"AQI="}"#).unwrap()),
        "000100000102"
    );
    assert_eq!(fixed.encode_base64(r#"{"data":"AQID"}"#), Err(InvalidJson));
    let bounded = Schema::of("uint8[<=2] data\n");
    assert_eq!(
        bounded.encode_base64(r#"{"data":"AQID"}"#),
        Err(InvalidJson)
    );

    let mut random = Random(2);
    let bytes: Vec<u8> = (0..1_500_000).map(|_| random.next() as u8).collect();
    let mut frame = vec![0, 1, 0, 0];
    frame.extend((bytes.len() as u32).to_le_bytes());
    frame.extend(&bytes);
    let json = schema.decode_base64(&frame).unwrap();
    assert_eq!(json.len(), bytes.len() / 3 * 4 + r#"{"data":""}"#.len());
    assert!(schema.encode_base64(&json).unwrap() == frame);
    let numbers = schema.decode(&frame).unwrap();
    assert!(schema.encode(&numbers).unwrap() == frame);
}

/// The frame of `uint8[] data`, which `{"data":{"offset":8,"length":..}}` describes.
fn bytes_frame(length: usize) -> Vec<u8> {
    let mut frame = vec![0, 1, 0, 0];
    frame.extend((length as u32).to_le_bytes());
    frame.extend((0..length).map(|index| (index * 31 >> 3) as u8));
    frame
}

#[test]
fn blobs_fill_every_byte_field() {
    let schema = Schema::new(
        "example/msg/Root",
        "uint8[] first\nuint8[3] fixed\nint8[<=4] bounded\nChild[] children\nstring name\nfloat64 last\n",
        "example/msg/Child\nuint8 id\nbyte[] data\n",
    )
    .unwrap();
    let blobs: Vec<u8> = (100..120).collect();
    let json = concat!(
        r#"{"first":{"offset":0,"length":5},"fixed":{"offset":17,"length":3},"bounded":{"offset":20,"length":0},"#,
        r#""children":[{"id":7,"data":{"offset":4,"length":2}},{"id":8,"data":{"offset":0,"length":1}}],"#,
        r#""name":"end","last":1.0}"#,
    );
    let frame = schema.encode_with_blobs(json, &blobs).unwrap();
    assert_eq!(
        hex(&frame),
        concat!(
            "00010000",
            // Alignment counts from here: `first` ends at 9, `fixed` at 12.
            "050000006465666768",
            "757677",
            "00000000",
            "02000000",
            // The children start at 20 and 30, and their lengths stand at 24 and 32.
            "07000000020000006869",
            "08000100000064",
            // `name` starts at 40, and `last` at 48.
            "00000004000000656e6400",
            "000000000000f03f",
        )
    );
    // The spans of a decoded frame are of the frame, so the frame is its own blobs.
    let spans = schema.decode_metadata(&frame).unwrap();
    assert_eq!(schema.encode_with_blobs(&spans, &frame).unwrap(), frame);
    let numbers = schema.decode(&frame).unwrap();
    assert_eq!(schema.encode(&numbers).unwrap(), frame);
    for Capture {
        type_name, frame, ..
    } in captures("xcdr2").into_iter().chain(captures("official"))
    {
        let schema = official(&type_name);
        let expected = schema.encode(&schema.decode(&frame).unwrap()).unwrap();
        let spans = schema.decode_metadata(&frame).unwrap();
        assert_eq!(
            schema.encode_with_blobs(&spans, &frame).unwrap(),
            expected,
            "{type_name}"
        );
    }
}

#[test]
fn blob_spans_are_strict() {
    let schema = Schema::of("uint8[] data\n");
    let blobs = [1, 2, 3, 4];
    let encode = |schema: &Schema, span: &str| {
        schema.encode_with_blobs(&format!("{{\"data\":{span}}}"), &blobs)
    };
    for (span, body) in [
        (r#"{"offset":1,"length":2}"#, "020000000203"),
        (r#"{"length":2,"offset":1}"#, "020000000203"),
        (" {\t\"offset\" :\n1 , \r\"length\": 2 } ", "020000000203"),
        (r#"{"offset":0,"length":4}"#, "0400000001020304"),
        (r#"{"offset":4,"length":0}"#, "00000000"),
    ] {
        let frame = encode(&schema, span).unwrap();
        assert_eq!(hex(&frame), format!("00010000{body}"), "{span}");
    }
    for span in [
        // Not the two members.
        r#"{}"#,
        r#"{"offset":1}"#,
        r#"{"length":1}"#,
        r#"{"offset":1,"offset":1}"#,
        r#"{"length":1,"length":1}"#,
        r#"{"offset":1,"length":1,"offset":1}"#,
        r#"{"offset":1,"length":1,"more":1}"#,
        r#"{"more":1,"offset":1,"length":1}"#,
        r#"{"offset":1,"size":1}"#,
        r#"{"Offset":1,"length":1}"#,
        // Not unsigned integers.
        r#"{"offset":-1,"length":1}"#,
        r#"{"offset":-0,"length":1}"#,
        r#"{"offset":1,"length":-1}"#,
        r#"{"offset":1.0,"length":1}"#,
        r#"{"offset":1e0,"length":1}"#,
        r#"{"offset":01,"length":1}"#,
        r#"{"offset":+1,"length":1}"#,
        r#"{"offset":"1","length":1}"#,
        r#"{"offset":1,"length":"1"}"#,
        r#"{"offset":null,"length":1}"#,
        r#"{"offset":true,"length":1}"#,
        r#"{"offset":[1],"length":1}"#,
        r#"{"offset":,"length":1}"#,
        // Not the grammar of an object.
        r#"{"offset":1,"length":1,}"#,
        r#"{,"offset":1,"length":1}"#,
        r#"{"offset":1 "length":1}"#,
        r#"{"offset" 1,"length":1}"#,
        r#"{"offset":1,"length":1]"#,
        r#"{"offset":1,"length":1"#,
        r#"{"offset":1,"length":1}}"#,
        r#"{"offset":1,"length":1} 1"#,
        r#"{offset:1,length:1}"#,
        // Not a span.
        r#"[1,2]"#,
        r#""AQI=""#,
        r#"1"#,
        r#"null"#,
        // Out of bounds, or too large to add or to count.
        r#"{"offset":0,"length":5}"#,
        r#"{"offset":4,"length":1}"#,
        r#"{"offset":5,"length":0}"#,
        r#"{"offset":4294967295,"length":1}"#,
        r#"{"offset":1,"length":4294967295}"#,
        r#"{"offset":18446744073709551615,"length":1}"#,
        r#"{"offset":1,"length":18446744073709551615}"#,
        r#"{"offset":18446744073709551616,"length":1}"#,
    ] {
        assert_eq!(encode(&schema, span), Err(InvalidJson), "{span}");
    }
    for definition in ["uint8[2] data\n", "uint8[<=2] data\n"] {
        let schema = Schema::of(definition);
        let encode = |length: usize| {
            let span = format!("{{\"offset\":0,\"length\":{length}}}");
            encode(&schema, &span).map(|frame| frame.len())
        };
        let (header, fixed) = if definition.contains('<') {
            (8, false)
        } else {
            (4, true)
        };
        assert_eq!(encode(2), Ok(header + 2), "{definition}");
        assert_eq!(encode(3), Err(InvalidJson), "{definition}");
        let short = if fixed {
            Err(InvalidJson)
        } else {
            Ok(header + 1)
        };
        assert_eq!(encode(1), short, "{definition}");
    }
    // Spans and the other spellings of bytes don't mix.
    let span = r#"{"data":{"offset":0,"length":1}}"#;
    assert_eq!(schema.encode(span), Err(InvalidJson));
    assert_eq!(schema.encode_base64(span), Err(InvalidJson));
    // Anything but bytes stays an array, and a byte on its own a number.
    let other = Schema::of("uint16[] data\n");
    assert_eq!(
        encode(&other, r#"{"offset":0,"length":1}"#),
        Err(InvalidJson)
    );
    assert!(encode(&other, "[1]").is_ok());
    assert!(encode(&Schema::of("uint8 data\n"), "1").is_ok());
}

#[test]
fn bulk_frames_have_up_to_64_mib() {
    const JSON_LIMIT: usize = 16 * 1024 * 1024;
    const LIMIT: usize = 64 * 1024 * 1024;
    let bytes = Schema::of("uint8[] data\n");
    for length in [JSON_LIMIT - 7, LIMIT - 8] {
        let frame = bytes_frame(length);
        let spans = bytes.decode_metadata(&frame).unwrap();
        assert_eq!(
            spans,
            format!("{{\"data\":{{\"offset\":8,\"length\":{length}}}}}")
        );
        let (encoded, used) =
            peak(|| ros_cdr::json_to_cdr_with_blobs(&bytes.1, &spans, &frame).unwrap());
        assert!(encoded == frame, "{length}");
        assert!(used <= frame.len() + 4096, "{used}");
        // Neither JSON of the bytes themselves takes more than it did.
        assert_eq!(bytes.decode(&frame), Err(PayloadTooLarge));
        assert_eq!(bytes.decode_base64(&frame), Err(PayloadTooLarge));
    }
    let frame = bytes_frame(LIMIT - 7);
    assert_eq!(bytes.decode_metadata(&frame), Err(PayloadTooLarge));
    let span = |length: usize| format!("{{\"data\":{{\"offset\":0,\"length\":{length}}}}}");
    let (result, used) =
        peak(|| ros_cdr::json_to_cdr_with_blobs(&bytes.1, &span(LIMIT - 7), &frame));
    assert_eq!(result, Err(PayloadTooLarge));
    assert!(used < 4096, "{used}");
    // The blobs themselves may be larger than what the frame takes of them.
    let few = bytes.encode_with_blobs(&span(2), &frame).unwrap();
    assert_eq!(hex(&few), "00010000020000000001");

    // Fields behind the bytes have the same limit, as do their padding and their text.
    let video =
        Schema::of("uint8[] data\nstring format\nuint8[2] tag\nuint64[] times\nuint8 end\n");
    let length = JSON_LIMIT + 1;
    let blobs = bytes_frame(length);
    let json = format!(
        r#"{{"data":{{"offset":8,"length":{length}}},"format":"h\u0032\n","tag":{{"offset":9,"length":2}},"times":["1","2"],"end":3}}"#
    );
    let frame = video.encode_with_blobs(&json, &blobs).unwrap();
    assert!(frame[8..8 + length] == blobs[8..]);
    let tail = &frame[8 + length..];
    assert_eq!(
        hex(tail),
        format!(
            // The data ends 5 past a multiple of 8, so `times` counts at 20 and has its first value at 24.
            "00000004000000{}{}0000020000000100000000000000020000000000000003",
            "68320a00",
            hex(&blobs[9..11])
        )
    );
    let spans = video.decode_metadata(&frame).unwrap();
    assert!(video.encode_with_blobs(&spans, &frame).unwrap() == frame);

    // Fixed arrays may be as large, and a frame may end exactly at the limit but for one byte.
    let fixed = Schema::of(&format!("uint8[{length}] data\nuint8 end\n"));
    let json = format!(r#"{{"data":{{"offset":8,"length":{length}}},"end":5}}"#);
    let frame = fixed.encode_with_blobs(&json, &blobs).unwrap();
    assert!(frame[4..4 + length] == blobs[8..] && frame[4 + length..] == [5]);
    assert_eq!(
        fixed.decode_metadata(&frame).unwrap(),
        format!(r#"{{"data":{{"offset":4,"length":{length}}},"end":5}}"#)
    );
    let ends = Schema::of("uint8[] data\nuint8 end\n");
    let blobs = bytes_frame(LIMIT);
    for (length, fits) in [(LIMIT - 9, true), (LIMIT - 8, false)] {
        let json = format!(r#"{{"data":{{"offset":0,"length":{length}}},"end":5}}"#);
        let result = ends.encode_with_blobs(&json, &blobs);
        assert_eq!(
            result.map(|frame| frame.len()),
            if fits {
                Ok(LIMIT)
            } else {
                Err(PayloadTooLarge)
            }
        );
    }

    // Sequences of anything else keep their own limit.
    let words = Schema::of("uint16[] data\n");
    let mut frame = vec![0u8; 8 + 2 * 1_048_577];
    frame[1] = 1;
    frame[4..8].copy_from_slice(&1_048_577u32.to_le_bytes());
    assert_eq!(words.decode_metadata(&frame), Err(PayloadTooLarge));
    let json = format!("{{\"data\":[{}0]}}", "0,".repeat(1_048_576));
    assert_eq!(words.encode_with_blobs(&json, &[]), Err(PayloadTooLarge));
    let json = " ".repeat(JSON_LIMIT + 1);
    assert_eq!(words.encode_with_blobs(&json, &[]), Err(PayloadTooLarge));
}

#[test]
fn json_only_frames_keep_16_mib() {
    const LIMIT: usize = 16 * 1024 * 1024;
    // Half of the limit goes to zeros that few characters spell, so the frame is what grows too large.
    let schema = Schema::of("float64[] first\nfloat64[] second\nuint8[] data\n");
    let numbers = format!("[{}0]", "0,".repeat(1_048_575));
    let json = |data: &str| format!("{{\"first\":{numbers},\"second\":{numbers},\"data\":{data}}}");
    assert_eq!(schema.encode(&json("[]")), Err(PayloadTooLarge));
    assert_eq!(schema.encode_base64(&json("\"\"")), Err(PayloadTooLarge));
    let spans = json(r#"{"offset":0,"length":0}"#);
    let frame = schema.encode_with_blobs(&spans, &[]).unwrap();
    assert_eq!(frame.len(), 4 + 2 * 8 + 2 * 8 * 1_048_576 + 4);
    assert!(frame.len() > LIMIT);
    assert_eq!(schema.decode(&frame), Err(PayloadTooLarge));
    assert_eq!(schema.decode_base64(&frame), Err(PayloadTooLarge));
}

#[test]
fn reused_blobs_cannot_amplify() {
    const LIMIT: usize = 64 * 1024 * 1024;
    let schema = Schema::new(
        "example/msg/Root",
        "Part[] parts\n",
        "example/msg/Part\nuint8[] data\n",
    )
    .unwrap();
    let blob = vec![7u8; 1024 * 1024 - 4];
    let json = |count: usize| {
        let part = format!("{{\"data\":{{\"offset\":0,\"length\":{}}}}}", blob.len());
        format!("{{\"parts\":[{}]}}", vec![part; count].join(","))
    };
    let frame = schema.encode_with_blobs(&json(63), &blob).unwrap();
    assert_eq!(frame.len(), 8 + 63 * 1024 * 1024);
    for count in [64, 50_000] {
        let text = json(count);
        let (result, used) = peak(|| ros_cdr::json_to_cdr_with_blobs(&schema.1, &text, &blob));
        assert_eq!(result, Err(PayloadTooLarge), "{count}");
        // The output doubles as it grows, and is copied as it does.
        assert!(used <= 3 * LIMIT, "{count}: {used}");
    }
}

#[test]
fn unsupported_and_malformed_frames_fail() {
    let schema = Schema::of("string data\n");
    for representation in 0..=255u8 {
        let expected = match representation {
            0 | 1 | 6..=9 => InvalidFrame,
            _ => UnsupportedEncoding,
        };
        assert_eq!(
            schema.decode(&[0, representation, 0, 0]),
            Err(expected),
            "{representation}"
        );
        if representation != 0 {
            assert_eq!(
                schema.decode(&[representation, 1, 0, 0]),
                Err(UnsupportedEncoding)
            );
        }
    }
    assert_eq!(schema.decode(&[]), Err(InvalidFrame));
    assert_eq!(
        schema.decode(&vec![0; 16 * 1024 * 1024 + 1]),
        Err(PayloadTooLarge)
    );
    for (frame, expected) in [
        (
            "000900000a0000000600000068656c6c6f00",
            Ok(r#"{"data":"hello"}"#),
        ),
        ("000900000b0000000600000068656c6c6f00", Err(InvalidFrame)),
        ("00090000090000000600000068656c6c6f00", Err(InvalidFrame)),
        (
            "000900000a0000000600000068656c6c6f000000",
            Ok(r#"{"data":"hello"}"#),
        ),
        (
            "000900000a0000000600000068656c6c6f00deadbeef",
            Err(InvalidFrame),
        ),
        ("000100000600000068656c6c6f0000", Err(InvalidFrame)),
        ("000100000600000068656c6c6f0000000000", Err(InvalidFrame)),
        ("0009000004000000", Err(InvalidFrame)),
    ] {
        let decoded = schema.decode(&unhex(frame));
        assert_eq!(
            decoded.as_deref(),
            expected.as_ref().map(|json| *json),
            "{frame}"
        );
    }
    // A collection's DHEADER has to match what is in it too.
    let strings = Schema::of("string[] data\n");
    let plain = "000700000a00000001000000020000006100";
    assert_eq!(strings.decode(&unhex(plain)).unwrap(), r#"{"data":["a"]}"#);
    for length in ["09", "0b", "00"] {
        let frame = unhex(&plain.replacen("0a", length, 1));
        assert_eq!(strings.decode(&frame), Err(InvalidFrame));
    }
}

#[test]
fn schemas_are_checked_once() {
    let mut references = Vec::new();
    dependencies("nav_msgs/msg/Odometry", &mut references);
    let names: Vec<_> = references.iter().map(|(name, _)| name.as_str()).collect();
    assert_eq!(
        names[..2],
        ["std_msgs/msg/Header", "builtin_interfaces/msg/Time"]
    );
    let compile = |references: &[(String, String)]| {
        Schema::new(
            "nav_msgs/msg/Odometry",
            &definition("nav_msgs/msg/Odometry"),
            &join(references),
        )
    };
    let expected = compile(&references).unwrap().0;
    let mut random = Random(3);
    for _ in 0..10 {
        random.shuffle(&mut references);
        assert_eq!(compile(&references).unwrap().0, expected);
    }
    assert_eq!(compile(&references[1..]).unwrap_err(), InvalidSchema);
    references.push(references[0].clone());
    assert_eq!(compile(&references).unwrap_err(), InvalidSchema);

    let compile = |definition: &str, references: &str| {
        Schema::new("example/msg/Root", definition, references).map(|_| ())
    };
    for (definition, references, expected) in [
        ("Missing value\n", "", Err(InvalidSchema)),
        ("Child value\n", "example/msg/Child\nuint32 value\n", Ok(())),
        (
            "Child value\n",
            "example/msg/Child\nMissing value\n",
            Err(InvalidSchema),
        ),
        (
            "Child value\n",
            "example/msg/Child\nRoot value\n",
            Err(InvalidSchema),
        ),
        (
            "Child value\n",
            "example/msg/Child\nChild value\n",
            Err(InvalidSchema),
        ),
        ("Root value\n", "", Err(InvalidSchema)),
        (
            "uint32 value\n",
            "example/msg/Root\nuint32 value\n",
            Err(InvalidSchema),
        ),
        ("uint32 value\n", "example/msg/Child", Err(InvalidSchema)),
        ("wstring value\n", "", Err(UnsupportedEncoding)),
        ("wstring[] value\n", "", Err(UnsupportedEncoding)),
        (
            "Child value\n",
            "example/msg/Child\nwstring<=4 value\n",
            Err(UnsupportedEncoding),
        ),
        ("string wstring\n", "", Ok(())),
        ("uint32\n", "", Err(InvalidSchema)),
    ] {
        assert_eq!(
            compile(definition, references),
            expected,
            "{definition:?} {references:?}"
        );
    }
    let many = |count| {
        let record = |index| {
            (
                format!("example/msg/Child{index}"),
                "uint32 value\n".to_string(),
            )
        };
        join(&(0..count).map(record).collect::<Vec<_>>())
    };
    assert_eq!(compile("Child511 value\n", &many(512)), Ok(()));
    assert_eq!(
        compile("Child512 value\n", &many(513)),
        Err(PayloadTooLarge)
    );

    // A descriptor that isn't one, or that is cut short, fails too.
    for end in 0..expected.len() {
        assert_eq!(
            ros_cdr::open_schema(&expected[..end]).map(|_| ()),
            Err(InvalidSchema)
        );
    }
}

#[test]
fn schema_size_limits_are_payload_errors() {
    let name = "example/msg/Root";
    let fields: String = (0..513).map(|i| format!("bool f{i}\n")).collect();
    for definition in [
        " ".repeat(1024 * 1024 + 1),
        fields,
        format!("bool {}", "x".repeat(4097)),
    ] {
        assert_eq!(
            Schema::new(name, &definition, "").unwrap_err(),
            PayloadTooLarge
        );
        let reference = format!("example/msg/Child\n{definition}");
        assert_eq!(
            Schema::new(name, "Child c", &reference).unwrap_err(),
            PayloadTooLarge
        );
    }
    let implicit = format!("p/{}", "x".repeat(4091));
    assert_eq!(Schema::new(&implicit, "", "").unwrap_err(), PayloadTooLarge);

    // Each relative name expands to 4096 bytes. Two messages of 512
    // fields fill the descriptor cap before any field metadata.
    let package = "p".repeat(4090);
    let body: String = (0..512).map(|i| format!("C f{i}\n")).collect();
    let refs = format!("{package}/B\n{body}\n===\n{package}/C\nbool a");
    assert_eq!(
        Schema::new(&format!("{package}/A"), &body, &refs).unwrap_err(),
        PayloadTooLarge
    );
    assert_eq!(
        ros_cdr::open_schema(&vec![0; 4 * 1024 * 1024 + 1]).map(|_| ()),
        Err(PayloadTooLarge)
    );
}

/// The digits and the exponent of the shortest decimal that std's independent formatter finds.
fn shortest(scientific: String) -> (String, i32) {
    let (digits, exponent) = scientific.split_once('e').unwrap();
    (digits.replace('.', ""), exponent.parse().unwrap())
}

/// The same of the text that the codec wrote.
fn written(text: &str) -> (String, i32) {
    let (number, exponent) = text.split_once('e').unwrap_or((text, "0"));
    let (sign, number) = number
        .strip_prefix('-')
        .map_or(("", number), |number| ("-", number));
    let (whole, fraction) = number.split_once('.').unwrap_or((number, ""));
    let digits = format!("{whole}{fraction}");
    let significant = digits.trim_start_matches('0');
    let leading = (digits.len() - significant.len()) as i32;
    let exponent = exponent.parse::<i32>().unwrap() + whole.len() as i32 - 1 - leading;
    let significant = significant.trim_end_matches('0');
    if significant.is_empty() {
        (format!("{sign}0"), 0)
    } else {
        (format!("{sign}{significant}"), exponent)
    }
}

fn frame_of(body: Vec<u8>, count: usize, padding: usize) -> Vec<u8> {
    let mut frame = vec![0, 1, 0, 0];
    frame.extend((count as u32).to_le_bytes());
    frame.extend(vec![0; padding]);
    frame.extend(body);
    frame
}

/// Decode the values, check each number, and encode the JSON back to the same bits.
fn check_f64(schema: &Schema, bits: &[u64]) {
    let frame = frame_of(
        bits.iter().flat_map(|bits| bits.to_le_bytes()).collect(),
        bits.len(),
        4,
    );
    let json = schema.decode(&frame).unwrap();
    let numbers = json
        .strip_prefix("{\"data\":[")
        .unwrap()
        .strip_suffix("]}")
        .unwrap();
    let mut count = 0;
    for (text, bits) in numbers.split(',').zip(bits) {
        let value = f64::from_bits(*bits);
        assert!(text.len() <= 24, "{text}");
        assert_eq!(text.parse::<f64>().unwrap().to_bits(), *bits, "{text}");
        assert_eq!(written(text), shortest(format!("{value:e}")), "{text}");
        count += 1;
    }
    assert_eq!(count, bits.len());
    assert!(schema.encode(&json).unwrap() == frame);
}

fn check_f32(schema: &Schema, bits: &[u32]) {
    let frame = frame_of(
        bits.iter().flat_map(|bits| bits.to_le_bytes()).collect(),
        bits.len(),
        0,
    );
    let json = schema.decode(&frame).unwrap();
    let numbers = json
        .strip_prefix("{\"data\":[")
        .unwrap()
        .strip_suffix("]}")
        .unwrap();
    let mut count = 0;
    for (text, bits) in numbers.split(',').zip(bits) {
        let value = f32::from_bits(*bits);
        assert!(text.len() <= 24, "{text}");
        assert_eq!(text.parse::<f32>().unwrap().to_bits(), *bits, "{text}");
        assert_eq!(written(text), shortest(format!("{value:e}")), "{text}");
        count += 1;
    }
    assert_eq!(count, bits.len());
    assert!(schema.encode(&json).unwrap() == frame);
}

#[test]
fn f64_round_trips_at_every_exponent() {
    let schema = Schema::of("float64[] data\n");
    let mut random = Random(4);
    let mut bits = Vec::new();
    for exponent in 0..2047u64 {
        for mantissa in [
            0,
            1,
            (1 << 52) - 1,
            1 << 51,
            random.next() >> 12,
            random.next() >> 12,
        ] {
            bits.push((random.next() & (1 << 63)) | (exponent << 52) | mantissa);
        }
    }
    bits.extend((0..52).map(|shift| 1u64 << shift));
    check_f64(&schema, &bits);
}

#[test]
fn f32_round_trips_at_every_exponent() {
    let schema = Schema::of("float32[] data\n");
    let mut random = Random(5);
    let mut bits = Vec::new();
    for exponent in 0..255u32 {
        for mantissa in [0, 1, (1 << 23) - 1, 1 << 22] {
            bits.push((exponent << 23) | mantissa);
        }
        for _ in 0..40 {
            bits.push((random.next() as u32 & 0x807f_ffff) | (exponent << 23));
        }
    }
    bits.extend((0..23).map(|shift| 1u32 << shift));
    check_f32(&schema, &bits);
}

/// As many floats as a 640x480 depth image has, of random bits.
#[test]
fn large_f64_arrays_round_trip() {
    let mut random = Random(6);
    let finite =
        std::iter::repeat_with(|| random.next()).filter(|bits| f64::from_bits(*bits).is_finite());
    check_f64(
        &Schema::of("float64[] data\n"),
        &finite.take(307_200).collect::<Vec<_>>(),
    );
}

#[test]
fn large_f32_arrays_round_trip() {
    let mut random = Random(7);
    let finite = std::iter::repeat_with(|| random.next() as u32)
        .filter(|bits| f32::from_bits(*bits).is_finite());
    check_f32(
        &Schema::of("float32[] data\n"),
        &finite.take(400_000).collect::<Vec<_>>(),
    );
}

#[test]
fn large_subnormal_arrays_round_trip() {
    let mut random = Random(8);
    let bits: Vec<u64> = (0..307_200).map(|_| random.next() >> 12 | 1).collect();
    check_f64(&Schema::of("float64[] data\n"), &bits);
}

#[test]
fn floats_have_the_shortest_text() {
    let schema = Schema::of("float64 value\n");
    for (value, text) in [
        (0.0, "0.0"),
        (-0.0, "-0.0"),
        (1.0, "1.0"),
        (1.25, "1.25"),
        (0.1, "0.1"),
        (0.3, "0.3"),
        (9.8, "9.8"),
        (100.0, "100.0"),
        (1e-5, "0.00001"),
        (1e16, "10000000000000000.0"),
        (1e17, "1e17"),
        (1e300, "1e300"),
        (123456789012345680.0, "1.2345678901234568e17"),
        (5e-324, "5e-324"),
        (f64::MIN_POSITIVE, "2.2250738585072014e-308"),
        (f64::MAX, "1.7976931348623157e308"),
        (-f64::MAX, "-1.7976931348623157e308"),
        (f64::NAN, "null"),
        (f64::INFINITY, "null"),
        (f64::NEG_INFINITY, "null"),
    ] {
        let mut frame = vec![0, 1, 0, 0];
        frame.extend(value.to_le_bytes());
        assert_eq!(
            schema.decode(&frame).unwrap(),
            format!("{{\"value\":{text}}}")
        );
    }
    assert_eq!(
        hex(&schema.encode("{\"value\":null}").unwrap()),
        "00010000000000000000f87f"
    );
    let single = Schema::of("float32 value\n");
    for (value, text) in [
        (0.1, "0.1"),
        (16777216.0, "16777216.0"),
        (1e-45, "1e-45"),
        (f32::MAX, "3.4028235e38"),
        (f32::NAN, "null"),
    ] {
        let mut frame = vec![0, 1, 0, 0];
        frame.extend(value.to_le_bytes());
        assert_eq!(
            single.decode(&frame).unwrap(),
            format!("{{\"value\":{text}}}")
        );
    }
    assert_eq!(
        hex(&single.encode("{\"value\":null}").unwrap()),
        "000100000000c07f"
    );
}

/// What a call allocates at most, on top of what was there.
fn peak<T>(call: impl FnOnce() -> T) -> (T, usize) {
    let before = LIVE.get();
    PEAK.set(before);
    let result = call();
    (result, (PEAK.get() - before) as usize)
}

#[test]
fn hostile_sizes_are_bounded_before_they_allocate() {
    let schema = Schema::of("uint32[] data\n");
    let most = 1_048_576;
    let json = |count: usize| format!("{{\"data\":[{}0]}}", "0,".repeat(count - 1));
    let text = json(most);
    let (frame, used) = peak(|| ros_cdr::json_to_cdr(&schema.1, &text));
    let frame = frame.unwrap();
    assert_eq!(frame.len(), 8 + 4 * most);
    // Only an output that doubles as it grows. A table of spans would take 16 MiB more.
    assert!(used < 3 * frame.len() + 4096, "{used}");
    assert_eq!(schema.encode(&json(most + 1)), Err(PayloadTooLarge));

    let structs = Schema::new(
        "example/msg/Root",
        "Child[] data\n",
        "example/msg/Child\nuint8 a\n",
    )
    .unwrap();
    let elements = |count: usize| {
        format!(
            "{{\"data\":[{}{{\"a\":1}}]}}",
            "{\"a\":1},".repeat(count - 1)
        )
    };
    let text = elements(300_000);
    let (frame, used) = peak(|| ros_cdr::json_to_cdr(&structs.1, &text));
    assert_eq!(frame.unwrap().len(), 8 + 300_000);
    assert!(used < 1024 * 1024, "{used}");

    let bytes = Schema::of("uint8[] data\n");
    let claim = unhex("0001000000000001");
    let (result, used) = peak(|| ros_cdr::cdr_to_json(&bytes.1, &claim));
    assert!(result.is_err() && used < 4096, "{used}");
    let mut large = vec![0u8; 16 * 1024 * 1024];
    large[1] = 1;
    large[4..8].copy_from_slice(&(16 * 1024 * 1024 - 8u32).to_le_bytes());
    // Its JSON would be over 32 MiB as numbers, and over 21 MiB as base64.
    for (result, used) in [
        peak(|| ros_cdr::cdr_to_json(&bytes.1, &large)),
        peak(|| ros_cdr::cdr_to_json_base64(&bytes.1, &large)),
    ] {
        assert_eq!(result, Err(PayloadTooLarge));
        assert!(used <= 48 * 1024 * 1024, "{used}");
    }
    assert!(bytes.decode_metadata(&large).is_ok());
    let long = " ".repeat(16 * 1024 * 1024 + 1);
    assert_eq!(bytes.encode(&long), Err(PayloadTooLarge));

    // Values nested deeper than any schema can be fail, however long they are.
    for value in ["[", "{\"a\":", "[{\"a\":"] {
        let json = format!("{{\"data\":{}", value.repeat(100_000));
        assert_eq!(schema.encode(&json), Err(InvalidJson));
    }
}

#[test]
fn nesting_is_bounded() {
    let chain = |depth: usize| {
        let record = |index: usize| {
            let text = if index + 1 == depth {
                "uint8 a\n".to_string()
            } else {
                format!("Link{} a\n", index + 1)
            };
            (format!("example/msg/Link{index}"), text)
        };
        let references: Vec<_> = (0..depth).map(record).collect();
        let json = format!("{}7{}", "{\"a\":".repeat(depth + 1), "}".repeat(depth + 1));
        (
            Schema::new("example/msg/Root", "Link0 a\n", &join(&references)),
            json,
        )
    };
    let (schema, json) = chain(30);
    schema.unwrap().check(&json, "0001000007");
    let (schema, json) = chain(80);
    if let Ok(schema) = schema {
        assert_eq!(schema.encode(&json), Err(InvalidSchema));
        assert_eq!(schema.decode(&[0, 1, 0, 0, 7]), Err(InvalidSchema));
    }
}

#[test]
fn mutated_frames_never_panic_and_stay_consistent() {
    let mut random = Random(9);
    let mut captures = captures("xcdr2");
    captures.extend(self::captures("official"));
    for Capture {
        type_name, frame, ..
    } in captures
    {
        let schema = official(&type_name);
        let check = |frame: &[u8]| {
            if let Ok(json) = schema.decode(frame) {
                let encoded = schema.encode(&json).unwrap();
                assert_eq!(
                    schema.decode(&encoded).unwrap(),
                    json,
                    "{type_name} {}",
                    hex(frame)
                );
            }
        };
        for end in (0..frame.len()).step_by(1 + frame.len() / 64) {
            assert!(
                schema.decode(&frame[..end]).is_err() || frame.len() - end < 4,
                "{type_name} {end}"
            );
        }
        for _ in 0..150 {
            let mut mutated = frame.clone();
            for _ in 0..=random.below(2) {
                let index = random.below(frame.len());
                mutated[index] = if random.below(2) == 0 {
                    random.next() as u8
                } else {
                    mutated[index] ^ (1 << random.below(8))
                };
            }
            check(&mutated);
        }
    }
}

#[test]
fn mutated_json_never_panics_and_stays_strict() {
    let mut random = Random(10);
    let alphabet = b"{}[]:,\"\\0123456789-+.eEutfn \n";
    for Capture {
        type_name, json, ..
    } in captures("xcdr2").into_iter().take(6)
    {
        let schema = official(&type_name);
        for end in (0..json.len()).step_by(1 + json.len() / 64) {
            if json.is_char_boundary(end) {
                assert_eq!(
                    schema.encode(&json[..end]),
                    Err(InvalidJson),
                    "{}",
                    &json[..end]
                );
            }
        }
        for _ in 0..300 {
            let mut mutated = json.clone().into_bytes();
            let index = random.below(mutated.len());
            let byte = alphabet[random.below(alphabet.len())];
            match random.below(3) {
                0 => mutated[index] = byte,
                1 => mutated.insert(index, byte),
                _ => drop(mutated.remove(index)),
            }
            let Ok(mutated) = String::from_utf8(mutated) else {
                continue;
            };
            if let Ok(frame) = schema.encode(&mutated) {
                let decoded = schema.decode(&frame).unwrap();
                assert_eq!(schema.encode(&decoded).unwrap(), frame, "{mutated}");
            }
        }
    }
}

/// Fail each allocation of a call in turn. None may panic, abort or give a wrong result.
fn sweep<T: PartialEq + std::fmt::Debug>(name: &str, call: impl Fn() -> Result<T, CdrError>) {
    ATTEMPTS.set(0);
    let expected = call();
    let attempts = ATTEMPTS.get();
    assert!(expected.is_ok() && attempts > 0, "{name}");
    let live = LIVE.get();
    for fail_at in 0..attempts {
        ATTEMPTS.set(0);
        FAIL_AT.set(fail_at);
        let result = call();
        FAIL_AT.set(usize::MAX);
        assert_eq!(result, Err(OutOfMemory), "{name} allocation {fail_at}");
        assert_eq!(LIVE.get(), live, "{name} leaked at allocation {fail_at}");
    }
}

#[test]
fn exhausted_memory_is_an_error_at_every_allocation() {
    let live = LIVE.get();
    for type_name in [
        "example/msg/Everything",
        "sensor_msgs/msg/PointCloud2",
        "std_msgs/msg/String",
    ] {
        let mut references = Vec::new();
        dependencies(type_name, &mut references);
        let (text, references) = (definition(type_name), join(&references));
        let schema = ros_cdr::compile_schema_text(type_name, &text, &references).unwrap();
        sweep("compile", || {
            ros_cdr::compile_schema_text(type_name, &text, &references)
        });
        let captures = captures("xcdr2");
        let Capture { frame, json, .. } = captures
            .iter()
            .find(|capture| capture.type_name == type_name)
            .unwrap();
        sweep("open_schema", || ros_cdr::open_schema(&schema).map(|_| ()));
        let schema = ros_cdr::open_schema(&schema).unwrap();
        let base64 = ros_cdr::cdr_to_json_base64(&schema, frame).unwrap();
        // Members out of order use the compiled permutation.
        let (first, rest) =
            json[1..json.len() - 1].split_at(json.find(",\"").unwrap_or(json.len() - 1) - 1);
        let reordered = match rest.strip_prefix(',') {
            Some(rest) if type_name == "example/msg/Everything" => format!("{{{rest},{first}}}"),
            _ => json.clone(),
        };
        sweep("decode", || ros_cdr::cdr_to_json(&schema, frame));
        sweep("decode_base64", || {
            ros_cdr::cdr_to_json_base64(&schema, frame)
        });
        sweep("decode_metadata", || {
            ros_cdr::cdr_to_json_metadata(&schema, frame)
        });
        sweep("encode", || ros_cdr::json_to_cdr(&schema, &reordered));
        sweep("encode_base64", || {
            ros_cdr::json_to_cdr_base64(&schema, &base64)
        });
        let spans = ros_cdr::cdr_to_json_metadata(&schema, frame).unwrap();
        sweep("encode_with_blobs", || {
            ros_cdr::json_to_cdr_with_blobs(&schema, &spans, frame)
        });
    }
    let pose_td = include_str!("fixtures/ros_schema/jazzy/canonical/geometry_msgs_Pose.json");
    sweep("compile_type_description", || {
        ros_cdr::compile_type_description(pose_td)
    });
    sweep("hash_type_description", || {
        ros_cdr::hash_type_description(pose_td)
    });
    sweep("ros2msg_from_type_description", || {
        ros_cdr::ros2msg_from_type_description(pose_td)
    });
    sweep("json_schema_from_type_description", || {
        ros_cdr::json_schema_from_type_description(pose_td)
    });
    sweep("compile_idl_text", || {
        ros_cdr::compile_idl_text(
            "example/msg/CharIdl",
            "typedef string<8> Tag[2]; struct CharIdl { char c; Tag tags; };",
            "",
        )
    });
    assert_eq!(LIVE.get(), live, "a failed call leaked");
}

#[test]
fn compile_type_description_and_idl_support_idl_char_and_reject_bad_inputs() {
    let pose_td = include_str!("fixtures/ros_schema/jazzy/canonical/geometry_msgs_Pose.json");
    let pose = Schema::from_type_description(pose_td).unwrap();
    let pose_json =
        r#"{"position":{"x":1.0,"y":2.0,"z":3.0},"orientation":{"x":0.0,"y":0.0,"z":0.0,"w":1.0}}"#;
    let pose_frame = pose.encode(pose_json).unwrap();
    assert_eq!(pose.decode(&pose_frame).unwrap(), pose_json);

    // IDL char (type_id 13, 61, 109, 157) compiles identically from IDL and TypeDescription JSON.
    let idl = "typedef\tstring<6>\nLabel[2]; struct CharMsg { char single; char fixed[3]; sequence<char, 4> bounded; sequence<char> free; Label labels; };";
    let from_idl = Schema::from_idl("example/msg/CharMsg", idl, "").unwrap();
    let td = r#"{"type_description":{"type_name":"example/msg/CharMsg","fields":[{"name":"single","type":{"type_id":13,"capacity":0,"string_capacity":0,"nested_type_name":""}},{"name":"fixed","type":{"type_id":61,"capacity":3,"string_capacity":0,"nested_type_name":""}},{"name":"bounded","type":{"type_id":109,"capacity":4,"string_capacity":0,"nested_type_name":""}},{"name":"free","type":{"type_id":157,"capacity":0,"string_capacity":0,"nested_type_name":""}},{"name":"labels","type":{"type_id":69,"capacity":2,"string_capacity":6,"nested_type_name":""}}]},"referenced_type_descriptions":[]}"#;
    let from_td = Schema::from_type_description(td).unwrap();
    assert_eq!(from_idl.0, from_td.0);

    let json = r#"{"single":65,"fixed":[66,67,68],"bounded":[69,70],"free":[71,72,73],"labels":["hi","ok"]}"#;
    let frame = from_td.encode(json).unwrap();
    assert_eq!(from_idl.decode(&frame).unwrap(), json);
    assert_eq!(from_td.decode(&frame).unwrap(), json);
    let b64 = from_td.decode_base64(&frame).unwrap();
    assert_eq!(from_td.encode_base64(&b64).unwrap(), frame);
    let meta = from_td.decode_metadata(&frame).unwrap();
    assert_eq!(from_td.encode_with_blobs(&meta, &frame).unwrap(), frame);

    // Nested IDL char preserves its IDL RIHS01 hash, renders ros2msg, and emits JSON Schema.
    let nested_idl_td = r#"{"type_description":{"type_name":"example/msg/Parent","fields":[{"name":"child","type":{"type_id":1,"capacity":0,"string_capacity":0,"nested_type_name":"example/msg/Child"}},{"name":"letters","type":{"type_id":109,"capacity":3,"string_capacity":0,"nested_type_name":""}},{"name":"stream","type":{"type_id":157,"capacity":0,"string_capacity":0,"nested_type_name":""}}]},"referenced_type_descriptions":[{"type_name":"example/msg/Child","fields":[{"name":"code","type":{"type_id":13,"capacity":0,"string_capacity":0,"nested_type_name":""}},{"name":"tag","type":{"type_id":61,"capacity":4,"string_capacity":0,"nested_type_name":""}}]}]}"#;
    let nested_msg_td = nested_idl_td
        .replace("\"type_id\":13", "\"type_id\":3")
        .replace("\"type_id\":61", "\"type_id\":51")
        .replace("\"type_id\":109", "\"type_id\":99")
        .replace("\"type_id\":157", "\"type_id\":147");
    let idl_hash = hash_type_description(nested_idl_td).unwrap();
    let msg_hash = hash_type_description(&nested_msg_td).unwrap();
    assert!(idl_hash.starts_with("RIHS01_"));
    assert_ne!(idl_hash, msg_hash);
    assert_eq!(
        ros2msg_from_type_description(nested_idl_td).unwrap(),
        concat!(
            "example/Child child\n",
            "char[<=3] letters\n",
            "char[] stream\n",
            "\n================================================================================\n",
            "MSG: example/msg/Child\n",
            "char code\n",
            "char[4] tag\n",
        )
    );
    let schema_doc = json_schema_from_type_description(nested_idl_td).unwrap();
    assert!(
        schema_doc.contains("\"code\":{\"type\":\"integer\"}"),
        "{schema_doc}"
    );
    assert!(
        schema_doc.contains("\"tag\":{\"type\":\"array\""),
        "{schema_doc}"
    );

    // Official Jazzy canonical TypeDescriptions hash, render, emit JSON Schema, and compile.
    for (expected_hash, doc) in [
        (
            "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18",
            include_str!("fixtures/ros_schema/jazzy/canonical/std_msgs_String.json"),
        ),
        (
            "RIHS01_d501954e9476cea2996984e812054b68026ae0bfae789d9a10b23daf35cc90fa",
            include_str!("fixtures/ros_schema/jazzy/canonical/geometry_msgs_Pose.json"),
        ),
        (
            "RIHS01_d31d41a9a4c4bc8eae9be757b0beed306564f7526c88ea6a4588fb9582527d47",
            include_str!("fixtures/ros_schema/jazzy/canonical/sensor_msgs_Image.json"),
        ),
        (
            "RIHS01_e369d0f05a23ae52508854b66f6aa0437f3449d652e8cbf22d5abe85d020f087",
            include_str!("fixtures/ros_schema/jazzy/canonical/tf2_msgs_TFMessage.json"),
        ),
        (
            "RIHS01_6398fe763154554353930716b225947f93b672f0fb2e49fdd01bb7a7e37933e9",
            include_str!("fixtures/ros_schema/jazzy/canonical/action_msgs_GoalInfo.json"),
        ),
        (
            "RIHS01_52175dbfda6c51153101d33d2a9da05743f66f02d5ab2ca9ec4709b46b73d704",
            include_str!(
                "fixtures/ros_schema/jazzy/canonical/rcl_interfaces_ParameterDescriptor.json"
            ),
        ),
    ] {
        assert_eq!(hash_type_description(doc).unwrap(), expected_hash);
        assert!(!ros2msg_from_type_description(doc).unwrap().is_empty());
        assert!(!json_schema_from_type_description(doc).unwrap().is_empty());
        assert!(Schema::from_type_description(doc).is_ok());
    }

    // Unsorted referenced_type_descriptions & reordered JSON keys hash identically and render sorted.
    let reversed_pose = r#"{"referenced_type_descriptions":[{"fields":[{"type":{"nested_type_name":"","string_capacity":0,"capacity":0,"type_id":11},"name":"x"},{"name":"y","type":{"type_id":11,"capacity":0,"string_capacity":0,"nested_type_name":""}},{"name":"z","type":{"type_id":11,"capacity":0,"string_capacity":0,"nested_type_name":""}},{"name":"w","type":{"type_id":11,"capacity":0,"string_capacity":0,"nested_type_name":""}}],"type_name":"geometry_msgs/msg/Quaternion"},{"type_name":"geometry_msgs/msg/Point","fields":[{"name":"x","type":{"type_id":11,"capacity":0,"string_capacity":0,"nested_type_name":""}},{"name":"y","type":{"type_id":11,"capacity":0,"string_capacity":0,"nested_type_name":""}},{"name":"z","type":{"type_id":11,"capacity":0,"string_capacity":0,"nested_type_name":""}}]}],"type_description":{"type_name":"geometry_msgs/msg/Pose","fields":[{"name":"position","type":{"type_id":1,"capacity":0,"string_capacity":0,"nested_type_name":"geometry_msgs/msg/Point"}},{"name":"orientation","type":{"type_id":1,"capacity":0,"string_capacity":0,"nested_type_name":"geometry_msgs/msg/Quaternion"}}]}}"#;
    assert_eq!(
        hash_type_description(reversed_pose).unwrap(),
        "RIHS01_d501954e9476cea2996984e812054b68026ae0bfae789d9a10b23daf35cc90fa"
    );
    assert_eq!(
        ros2msg_from_type_description(reversed_pose).unwrap(),
        ros2msg_from_type_description(pose_td).unwrap()
    );
    assert_eq!(
        json_schema_from_type_description(reversed_pose).unwrap(),
        json_schema_from_type_description(pose_td).unwrap()
    );

    // wstring is valid TypeDescription (hashing & JSON Schema work) but unsupported by CDR.
    let wide = r#"{"type_description":{"type_name":"example/msg/Wide","fields":[{"name":"text","type":{"type_id":18,"capacity":0,"string_capacity":0,"nested_type_name":""}}]},"referenced_type_descriptions":[]}"#;
    assert!(hash_type_description(wide).unwrap().starts_with("RIHS01_"));
    assert_eq!(
        ros2msg_from_type_description(wide).unwrap(),
        "wstring text\n"
    );
    assert!(
        json_schema_from_type_description(wide)
            .unwrap()
            .contains("\"type\":\"string\"")
    );
    assert_eq!(
        Schema::from_type_description(wide).unwrap_err(),
        UnsupportedEncoding
    );

    // Malformed / cyclic / unused / out-of-bounds TypeDescription inputs fail closed with exact errors.
    for (bad, expected) in [
        ("", InvalidJson),
        ("{}", InvalidJson),
        (
            r#"{"type_description":{"type_name":"std_msgs/msg/String","fields":[{"name":"data","type":{"type_id":17,"capacity":-1,"string_capacity":0,"nested_type_name":""}}]},"referenced_type_descriptions":[]}"#,
            InvalidJson,
        ),
        (
            r#"{"type_description":{"type_name":"std_msgs/msg/String","fields":[{"name":"data","type":{"type_id":17,"capacity":0,"string_capacity":0,"nested_type_name":""}}]},"referenced_type_descriptions":[],"extra":1}"#,
            UnknownField,
        ),
        (
            r#"{"type_description":{"type_name":"std_msgs/msg/String","fields":[{"name":"data","type":{"type_id":17,"capacity":0,"string_capacity":0,"nested_type_name":""}}]}}"#,
            MissingField,
        ),
        (
            r#"{"type_description":{"type_name":"std_msgs/msg/String","fields":[{"name":"data","type":{"type_id":17,"capacity":0,"string_capacity":0,"nested_type_name":""}}]},"referenced_type_descriptions":[],"referenced_type_descriptions":[]}"#,
            DuplicateField,
        ),
        (
            r#"{"type_description":{"type_name":"std_msgs/msg/Empty","fields":[]},"referenced_type_descriptions":[]}"#,
            InvalidSchema,
        ),
        (
            r#"{"type_description":{"type_name":"std_msgs/String","fields":[{"name":"data","type":{"type_id":17,"capacity":0,"string_capacity":0,"nested_type_name":""}}]},"referenced_type_descriptions":[]}"#,
            InvalidSchema,
        ),
        (
            r#"{"type_description":{"type_name":"std_msgs/msg/String","fields":[{"name":"data","type":{"type_id":250,"capacity":0,"string_capacity":0,"nested_type_name":""}}]},"referenced_type_descriptions":[]}"#,
            InvalidSchema,
        ),
        (
            r#"{"type_description":{"type_name":"std_msgs/msg/String","fields":[{"name":"data","type":{"type_id":21,"capacity":0,"string_capacity":0,"nested_type_name":""}}]},"referenced_type_descriptions":[]}"#,
            InvalidSchema,
        ),
        (
            r#"{"type_description":{"type_name":"std_msgs/msg/String","fields":[{"name":"data","type":{"type_id":17,"capacity":0,"string_capacity":5,"nested_type_name":""}}]},"referenced_type_descriptions":[]}"#,
            InvalidSchema,
        ),
        (
            r#"{"type_description":{"type_name":"std_msgs/msg/String","fields":[{"name":"data","type":{"type_id":51,"capacity":0,"string_capacity":0,"nested_type_name":""}}]},"referenced_type_descriptions":[]}"#,
            InvalidSchema,
        ),
        (
            r#"{"type_description":{"type_name":"std_msgs/msg/String","fields":[{"name":"data","type":{"type_id":3,"capacity":5,"string_capacity":0,"nested_type_name":""}}]},"referenced_type_descriptions":[]}"#,
            InvalidSchema,
        ),
        (
            r#"{"type_description":{"type_name":"std_msgs/msg/String","fields":[{"name":"data","type":{"type_id":51,"capacity":4294967296,"string_capacity":0,"nested_type_name":""}}]},"referenced_type_descriptions":[]}"#,
            InvalidSchema,
        ),
        (
            r#"{"type_description":{"type_name":"example/msg/Bad","fields":[{"name":"x","type":{"type_id":1,"capacity":0,"string_capacity":0,"nested_type_name":"example/msg/Missing"}}]},"referenced_type_descriptions":[]}"#,
            InvalidSchema,
        ),
        (
            r#"{"type_description":{"type_name":"std_msgs/msg/String","fields":[{"name":"data","type":{"type_id":17,"capacity":0,"string_capacity":0,"nested_type_name":""}}]},"referenced_type_descriptions":[{"type_name":"std_msgs/msg/Unused","fields":[{"name":"x","type":{"type_id":3,"capacity":0,"string_capacity":0,"nested_type_name":""}}]}]}"#,
            InvalidSchema,
        ),
        (
            r#"{"type_description":{"type_name":"example/msg/A","fields":[{"name":"b","type":{"type_id":1,"capacity":0,"string_capacity":0,"nested_type_name":"example/msg/B"}}]},"referenced_type_descriptions":[{"type_name":"example/msg/B","fields":[{"name":"a","type":{"type_id":1,"capacity":0,"string_capacity":0,"nested_type_name":"example/msg/A"}}]}]}"#,
            InvalidSchema,
        ),
    ] {
        assert_eq!(hash_type_description(bad).unwrap_err(), expected, "{bad}");
        assert_eq!(
            ros2msg_from_type_description(bad).unwrap_err(),
            expected,
            "{bad}"
        );
        assert_eq!(
            json_schema_from_type_description(bad).unwrap_err(),
            expected,
            "{bad}"
        );
        assert_eq!(
            Schema::from_type_description(bad).unwrap_err(),
            expected,
            "{bad}"
        );
    }

    assert_eq!(
        hash_type_description(&" ".repeat(1024 * 1024 + 1)).unwrap_err(),
        PayloadTooLarge
    );
    let long_name = format!(
        r#"{{"type_description":{{"type_name":"std_msgs/msg/String","fields":[{{"name":"{}","type":{{"type_id":17,"capacity":0,"string_capacity":0,"nested_type_name":""}}}}]}},"referenced_type_descriptions":[]}}"#,
        "a".repeat(4097)
    );
    assert_eq!(
        hash_type_description(&long_name).unwrap_err(),
        PayloadTooLarge
    );
    assert_eq!(
        Schema::from_idl("pkg/idl/Bad", "struct Bad { long x; };", "").unwrap_err(),
        InvalidSchema
    );
}

#[test]
fn direct_twist_matches_jazzy_and_rejects_non_finite() {
    let capture = captures("official")
        .into_iter()
        .find(|c| c.type_name == "geometry_msgs/msg/Twist")
        .unwrap();
    let encode = |x| ros_cdr::encode_twist_cdr(x, -2.5, 0.0, 0.0, 0.0, 3.75);
    assert_eq!(encode(1.25).unwrap(), capture.frame);
    for invalid in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(encode(invalid), Err(InvalidJson));
    }
    sweep("encode_twist_cdr", || encode(1.25));
}

#[test]
fn result_repacking_matches_the_schema_in_both_directions() {
    for (definition, refs, value) in [
        ("uint16 x\nstring name", "", r#"{"x":512,"name":"ros"}"#),
        ("int32 x\nfloat64 y", "", r#"{"x":-77,"y":1.125}"#),
        (
            "int32 x\nChild y",
            "example/Child\nfloat64 value",
            r#"{"x":-77,"y":{"value":1.125}}"#,
        ),
        ("float64 x\nuint16 y", "", r#"{"x":2.0,"y":42}"#),
        ("uint8[] data", "", r#"{"data":[1,2,3]}"#),
        ("", "", "{}"),
    ] {
        let result = Schema::new("example/Result", definition, refs).unwrap();
        let mut all = format!("example/Result\n{definition}");
        if !refs.is_empty() {
            all.push_str("\n===\n");
            all.push_str(refs);
        }
        let full = Schema::new(
            "example/GetResult_Response",
            "int8 status\nResult result",
            &all,
        )
        .unwrap();
        let payload = result.encode(value).unwrap();
        let response = full
            .encode(&format!(r#"{{"status":-6,"result":{value}}}"#))
            .unwrap();
        let wrap = || ros_cdr::wrap_result(&result.1, &payload, -6);
        assert_eq!(wrap().unwrap(), response);
        let unwrap = || ros_cdr::unwrap_result(&result.1, &response).map(|r| (r.status, r.data));
        assert_eq!(unwrap().unwrap(), (-6, payload.clone()));
        for i in 0..response.len() {
            assert!(ros_cdr::unwrap_result(&result.1, &response[..i]).is_err());
        }
        sweep("wrap_result", wrap);
        sweep("unwrap_result", unwrap);
    }
}

#[test]
fn media_spans_match_schema_encoded_fields_without_allocating() {
    let time = "builtin_interfaces/Time\nint32 sec\nuint32 nanosec";
    let header =
        format!("{time}\n===\nstd_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id");
    for (kind, definition, tail) in [
        (
            "sensor_msgs/msg/Image",
            "uint32 height\nuint32 width\nstring encoding\nuint8 is_bigendian\nuint32 step\nuint8[] data",
            r#""height":1,"width":2,"encoding":"y8","is_bigendian":0,"step":2"#,
        ),
        (
            "sensor_msgs/msg/CompressedImage",
            "string format\nuint8[] data",
            r#""format":"jpeg""#,
        ),
        (
            "ffmpeg_image_transport_msgs/msg/FFMPEGPacket",
            "int32 width\nint32 height\nstring encoding\nuint64 pts\nuint8 flags\nbool is_bigendian\nuint8[] data",
            r#""width":2,"height":1,"encoding":"h264","pts":"9999","flags":1,"is_bigendian":false"#,
        ),
        (
            "foxglove_msgs/msg/CompressedVideo",
            "string frame_id\nuint8[] data\nstring format",
            r#""frame_id":"cam","format":"h264""#,
        ),
        (
            "foxglove_msgs/msg/RawAudio",
            "uint8[] data\nstring format\nuint32 sample_rate\nuint32 number_of_channels",
            r#""format":"pcm","sample_rate":48000,"number_of_channels":2"#,
        ),
    ] {
        let fox = kind.starts_with("foxglove");
        let prefix = if fox {
            "builtin_interfaces/Time timestamp"
        } else {
            "std_msgs/Header header"
        };
        let schema = Schema::new(
            kind,
            &format!("{prefix}\n{definition}"),
            if fox { time } else { &header },
        )
        .unwrap();
        let stamp = if fox {
            r#""timestamp":{"sec":-1,"nanosec":43}"#
        } else {
            r#""header":{"stamp":{"sec":-1,"nanosec":43},"frame_id":"cam"}"#
        };
        let frame = schema
            .encode(&format!(r#"{{{stamp},{tail},"data":[3,255]}}"#))
            .unwrap();
        ATTEMPTS.set(0);
        let info = ros_cdr::media_header(kind, &frame).unwrap();
        assert_eq!(ATTEMPTS.get(), 0);
        assert_eq!((info.sec, info.nanosec), (-1, 43));
        assert_eq!(
            &frame[info.payload.offset..][..info.payload.length],
            &[3, 255]
        );
        let id = &frame[info.frame_id.offset..][..info.frame_id.length];
        assert_eq!(
            id,
            if kind.ends_with("RawAudio") {
                &b""[..]
            } else {
                &b"cam"[..]
            }
        );
        let format =
            std::str::from_utf8(&frame[info.format.offset..][..info.format.length]).unwrap();
        match kind {
            "sensor_msgs/msg/Image" => assert_eq!(
                (format, info.width, info.height, info.step),
                ("y8", 2, 1, 2)
            ),
            "sensor_msgs/msg/CompressedImage" => assert_eq!(format, "jpeg"),
            "foxglove_msgs/msg/RawAudio" => {
                assert_eq!((format, info.sample_rate, info.channels), ("pcm", 48000, 2))
            }
            "ffmpeg_image_transport_msgs/msg/FFMPEGPacket" => {
                assert_eq!((format, info.pts, info.flags), ("h264", 9999, 1))
            }
            _ => {
                let encode = || ros_cdr::encode_compressed_video(-1, 43, "cam", "h264", &[3, 255]);
                assert_eq!(encode().unwrap(), frame);
                sweep("compressed video", encode);
            }
        }
        for i in 0..frame.len() {
            assert_eq!(
                ros_cdr::media_header(kind, &frame[..i]).map(|_| ()),
                Err(InvalidFrame)
            );
        }
    }
}

#[test]
fn bulk_base64_preserves_escaped_and_invalid_quartets_at_block_edges() {
    let bytes = Schema::of("uint8[] data");
    let json = |s: &str| format!(r#"{{"data":"{s}"}}"#);
    let clear = "AQID".repeat(49);
    let frame = bytes.encode_base64(&json(&clear)).unwrap();
    for i in 0..clear.len() {
        let mut text = clear.clone();
        text.replace_range(i..=i, &format!("\\u{:04x}", clear.as_bytes()[i]));
        assert_eq!(bytes.encode_base64(&json(&text)).unwrap(), frame);
        let mut bad = clear.clone();
        bad.replace_range(i..=i, "~");
        assert_eq!(bytes.encode_base64(&json(&bad)), Err(InvalidJson));
    }
}

#[test]
fn byte_runs_match_scalar_integers_at_every_boundary() {
    for ty in ["uint8", "int8"] {
        let scalar = Schema::of(&format!("{ty} value"));
        let array = Schema::of(&format!("{ty}[] value"));
        let values = (-130..=257).map(|v| v.to_string()).chain(
            [
                "-0", "01", "-03", "1e0", "-1.0", "1.0", "1000", "+1", "1a", "null", "  6 ",
            ]
            .map(str::to_string),
        );
        for token in values {
            let one = scalar.encode(&format!(r#"{{"value":{token}}}"#));
            let run = array.encode(&format!(r#"{{"value":[0, {token} ,1]}}"#));
            assert_eq!(
                run.map(|frame| frame[8..].to_vec()),
                one.map(|frame| vec![0, frame[4], 1]),
                "{ty} {token}"
            );
        }
    }
}

#[test]
fn graph_rank_certificate_agrees_with_transitive_closure() {
    // All directed graphs on three names, including disconnected components.
    for graph in 0..512 {
        let mut paths = [[false; 3]; 3];
        let mut messages = [String::new(), String::new(), String::new()];
        for (i, row) in paths.iter_mut().enumerate() {
            messages[i].push_str("bool value\n");
            for (j, edge) in row.iter_mut().enumerate() {
                *edge = graph & (1 << (3 * i + j)) != 0;
                if *edge {
                    writeln!(messages[i], "N{j} n{j}").unwrap();
                }
            }
        }
        for k in 0..3 {
            for i in 0..3 {
                for j in 0..3 {
                    paths[i][j] |= paths[i][k] && paths[k][j];
                }
            }
        }
        let refs = format!(
            "example/N2\n{}\n===\nexample/N1\n{}",
            messages[2], messages[1]
        );
        let actual = Schema::new("example/N0", &messages[0], &refs).map(|_| ());
        let expected = if (0..3).any(|i| paths[i][i]) {
            Err(InvalidSchema)
        } else {
            Ok(())
        };
        assert_eq!(actual, expected, "graph {graph}");
    }
}

#[test]
fn action_results_realign_real_xcdr2_and_big_endian_samples() {
    for Capture {
        type_name,
        frame,
        json,
    } in captures("xcdr2").into_iter().chain(captures("official"))
    {
        let result = official(&type_name);
        let mut refs = vec![(type_name.clone(), definition(&type_name))];
        dependencies(&type_name, &mut refs);
        let full = Schema::new(
            "example/GetResult_Response",
            &format!("int8 status\n{type_name} result"),
            &join(&refs),
        )
        .unwrap();
        let response = ros_cdr::wrap_result(&result.1, &frame, 4).unwrap();
        assert_eq!(
            full.decode(&response).unwrap(),
            format!(r#"{{"status":4,"result":{json}}}"#),
            "{type_name}"
        );
        let extracted = ros_cdr::unwrap_result(&result.1, &response).unwrap();
        assert_eq!(extracted.status, 4);
        assert_eq!(result.decode(&extracted.data).unwrap(), json, "{type_name}");
    }
}

#[test]
fn numeric_runs_preserve_all_bytes_and_empty_sequence_alignment() {
    for (ty, min) in [("int8", -128), ("uint8", 0)] {
        let schema = Schema::of(&format!("{ty}[] data"));
        let digits = (min..min + 256)
            .map(|n| n.to_string())
            .collect::<Vec<_>>()
            .join(",");
        let json = format!(r#"{{"data":[{digits}]}}"#);
        assert_eq!(schema.decode(&schema.encode(&json).unwrap()).unwrap(), json);
    }
    let schema = Schema::of("float64[] samples\nuint8 tail");
    for numbers in ["", "1.25", "-2.5,3.75,null,0.125"] {
        let json = format!(r#"{{"samples":[{numbers}],"tail":9}}"#);
        let frame = schema.encode(&json).unwrap();
        assert_eq!(schema.decode(&frame).unwrap(), json);
        for end in 0..frame.len() {
            assert_eq!(schema.decode(&frame[..end]), Err(InvalidFrame));
        }
    }
}
