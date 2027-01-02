import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { load } from "../.tmp/crates/ros_cdr/wasm32/index.mjs";

const api = await load();
const codec = api.ros_cdr;
const utf8 = new TextEncoder();
const results = {
	compile_schema_text: "Result_Vec_u8_ros_cdr_error_CdrError",
	compile_idl_text: "Result_Vec_u8_ros_cdr_error_CdrError",
	compile_type_description: "Result_Vec_u8_ros_cdr_error_CdrError",
	hash_type_description: "Result_String_ros_cdr_error_CdrError",
	ros2msg_from_type_description: "Result_String_ros_cdr_error_CdrError",
	json_schema_from_type_description: "Result_String_ros_cdr_error_CdrError",
	cdr_to_json: "Result_String_ros_cdr_error_CdrError",
	cdr_to_json_base64: "Result_String_ros_cdr_error_CdrError",
	cdr_to_json_metadata: "Result_String_ros_cdr_error_CdrError",
	json_to_cdr: "Result_Vec_u8_ros_cdr_error_CdrError",
	json_to_cdr_base64: "Result_Vec_u8_ros_cdr_error_CdrError",
	json_to_cdr_with_blobs: "Result_Vec_u8_ros_cdr_error_CdrError",
};

/** Call an export with strings or bytes. Returns the bytes of its output, or the name of its `CdrError`. */
function call(operation, ...inputs) {
	return api.arena(() => {
		const regions = inputs.map((input) => {
			const bytes = typeof input === "string" ? utf8.encode(input) : input;
			const region = api.reserve(bytes.byteLength);
			region.write(bytes);
			return region;
		});
		if (operation.startsWith("cdr_to_") || operation.startsWith("json_to_cdr")) {
			const opened = api.types.Result_ros_cdr_schema_CompiledSchema_ros_cdr_error_CdrError.split(
				codec.open_schema(regions[0]),
			);
			if (opened.tag === "Err") return codec.CdrError.split(opened.fields._0).tag;
			regions[0] = opened.fields._0;
		}
		const { tag, fields } = api.types[results[operation]].split(codec[operation](...regions));
		if (tag === "Err") return codec.CdrError.split(fields._0).tag;
		const text = results[operation].startsWith("Result_String");
		return text ? utf8.encode(api.copyText(fields._0)) : api.copyBytes(fields._0);
	});
}

function ok(...args) {
	const output = call(...args);
	assert.notEqual(typeof output, "string", `${args[0]}: ${output}`);
	return output;
}

const text = (bytes) => new TextDecoder().decode(bytes);

// Every call of the Rust tests has to have the same result here.
const parity = readFileSync(new URL("../.tmp/crates/ros_cdr/parity.tsv", import.meta.url), "utf8");
const lines = parity.split("\n").slice(0, -1);
const seen = new Set();
for (const line of lines) {
	const [operation, ...rest] = line.split("\t");
	const output = rest.pop();
	const tag = rest.pop();
	const actual = call(operation, ...rest.map((input) => Buffer.from(input, "hex")));
	const expected = tag === "Ok" ? output : tag;
	assert.equal(typeof actual === "string" ? actual : Buffer.from(actual).toString("hex"), expected, line);
	seen.add(operation).add(tag);
}
for (const name of [
	...Object.keys(results),
	"Ok",
	"InvalidSchema",
	"UnsupportedEncoding",
	"InvalidFrame",
	"InvalidJson",
	"UnknownField",
	"DuplicateField",
	"MissingField",
	"PayloadTooLarge",
]) {
	assert(seen.has(name), `the Rust tests have no case of ${name}`);
}

// Inputs beyond the Rust replay file's size limit.
const oversized = new Uint8Array(4 * 1024 * 1024 + 1);
assert.equal(call("json_to_cdr", oversized, "{}"), "PayloadTooLarge");
assert.equal(call("cdr_to_json", oversized, Uint8Array.of(0, 1, 0, 0)), "PayloadTooLarge");
const long = " ".repeat(1024 * 1024 + 1);
assert.equal(call("compile_schema_text", "example/msg/Root", long, ""), "PayloadTooLarge");
assert.equal(call("compile_idl_text", "example/msg/Root", long, ""), "PayloadTooLarge");
assert.equal(call("compile_type_description", long), "PayloadTooLarge");
assert.equal(call("hash_type_description", long), "PayloadTooLarge");
assert.equal(call("ros2msg_from_type_description", long), "PayloadTooLarge");
assert.equal(call("json_schema_from_type_description", long), "PayloadTooLarge");
assert.equal(
	call("compile_schema_text", "example/msg/Root", "Child c", `example/msg/Child\n${long}`),
	"PayloadTooLarge",
);
const pkg = "p".repeat(4090);
const body = Array.from({ length: 512 }, (_, i) => `C f${i}\n`).join("");
assert.equal(
	call("compile_schema_text", `${pkg}/A`, body, `${pkg}/B\n${body}\n===\n${pkg}/C\nbool a`),
	"PayloadTooLarge",
);

// JavaScript's own parser agrees with the JSON of large arrays of random floats.
let seed = 1;
const random = () => {
	seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0;
	return seed;
};
for (const [type, Floats, count] of [
	["float64", Float64Array, 307_200],
	["float32", Float32Array, 400_000],
]) {
	const schema = ok("compile_schema_text", "example/msg/Floats", `${type}[] data\n`, "");
	const words = Uint32Array.from({ length: (count * Floats.BYTES_PER_ELEMENT) / 4 }, random);
	const values = new Floats(words.buffer);
	for (let index = 0; index < count; index++) {
		if (!Number.isFinite(values[index])) values[index] = index;
	}
	const start = type === "float64" ? 12 : 8;
	const frame = new Uint8Array(start + words.byteLength);
	frame[1] = 1;
	new DataView(frame.buffer).setUint32(4, count, true);
	frame.set(new Uint8Array(words.buffer), start);
	const json = ok("cdr_to_json", schema, frame);
	const parsed = Floats.from(JSON.parse(text(json)).data);
	assert.equal(Buffer.compare(new Uint8Array(parsed.buffer), new Uint8Array(words.buffer)), 0, type);
	assert.equal(Buffer.compare(ok("json_to_cdr", schema, json), frame), 0, type);
}

// Frames up to 64 MiB, which are too large to replay, go through WASM's 32-bit memory too.
const video = ok("compile_schema_text", "example/msg/Video", "uint8[] data\nstring format\nuint8 end\n", "");
const bulk = (length) => `{"data":{"offset":1,"length":${length}},"format":"h264","end":9}`;
const LIMIT = 64 * 1024 * 1024;
for (const length of [3840 * 2160 * 3, LIMIT - 24]) {
	const blobs = new Uint8Array(length + 1);
	for (let index = 0; index < blobs.length; index += 4093) blobs[index] = random();
	const frame = ok("json_to_cdr_with_blobs", video, bulk(length), blobs);
	assert.equal(Buffer.compare(frame.subarray(8, 8 + length), blobs.subarray(1)), 0);
	assert.equal(Buffer.from(frame.subarray(8 + length)).toString("hex"), "05000000683236340009");
	const json = text(ok("cdr_to_json_metadata", video, frame));
	assert.equal(json, `{"data":{"offset":8,"length":${length}},"format":"h264","end":9}`);
	assert.equal(Buffer.compare(ok("json_to_cdr_with_blobs", video, json, frame), frame), 0);
	assert.equal(call("cdr_to_json", video, frame), "PayloadTooLarge");
	assert.equal(call("cdr_to_json_base64", video, frame), "PayloadTooLarge");
}
const blobs = new Uint8Array(LIMIT + 1);
assert.equal(call("json_to_cdr_with_blobs", video, bulk(LIMIT - 12), blobs), "PayloadTooLarge");
assert.equal(call("json_to_cdr_with_blobs", video, bulk(LIMIT + 1), blobs), "InvalidJson");
assert.equal(call("cdr_to_json_metadata", video, blobs), "PayloadTooLarge");

// Use the schema codec as the oracle for layouts whose padding changes
// when a status byte is inserted. The direct paths never see the JSON.
const region = (s) => api.copy(typeof s === "string" ? utf8.encode(s) : s);
function success(split) {
	assert.equal(split.tag, "Ok");
	return split.fields._0;
}
const vec = (result) => api.copyBytes(success(api.types.Result_Vec_u8_ros_cdr_error_CdrError.split(result)));
const open = (bytes) =>
	success(
		api.types.Result_ros_cdr_schema_CompiledSchema_ros_cdr_error_CdrError.split(codec.open_schema(region(bytes))),
	);
for (const [definition, value] of [
	["uint16 x\nstring name", { x: 512, name: "ros" }],
	["int32 x\nfloat64 y", { x: -77, y: 1.125 }],
	["float64 x\nuint16 y", { x: 2, y: 42 }],
]) {
	const result = ok("compile_schema_text", "example/Result", definition, "");
	const full = ok(
		"compile_schema_text",
		"example/GetResult_Response",
		"int8 status\nResult result",
		`example/Result\n${definition}`,
	);
	const payload = ok("json_to_cdr", result, JSON.stringify(value));
	const response = ok("json_to_cdr", full, JSON.stringify({ status: -6, result: value }));
	api.arena(() => {
		const schema = open(result);
		assert.deepEqual(vec(codec.wrap_result(schema, region(payload), -6)), response);
		const decoded = success(
			api.types.Result_ros_cdr_action_ActionResult_ros_cdr_error_CdrError.split(
				codec.unwrap_result(schema, region(response)),
			),
		);
		const { status, data } = codec.ActionResult.split(decoded).fields;
		assert.equal(status, -6);
		assert.deepEqual(api.copyBytes(data), payload);
	});
}
const dynamicVideo = ok(
	"compile_schema_text",
	"foxglove_msgs/CompressedVideo",
	"builtin_interfaces/Time timestamp\nstring frame_id\nuint8[] data\nstring format",
	"builtin_interfaces/Time\nint32 sec\nuint32 nanosec",
);
const encodedVideo = ok(
	"json_to_cdr",
	dynamicVideo,
	JSON.stringify({
		timestamp: { sec: -1, nanosec: 43 },
		frame_id: "cam",
		data: [3, 255],
		format: "h264",
	}),
);
api.arena(() => {
	const frame = vec(
		codec.encode_compressed_video(-1, 43, region("cam"), region("h264"), region(Uint8Array.of(3, 255))),
	);
	assert.deepEqual(frame, encodedVideo);
	const header = success(
		api.types.Result_ros_cdr_direct_MediaHeader_ros_cdr_error_CdrError.split(
			codec.media_header(region("foxglove_msgs/msg/CompressedVideo"), region(frame)),
		),
	);
	const info = codec.MediaHeader.split(header).fields;
	assert.equal(info.sec, -1);
	assert.equal(info.nanosec, 43);
	const span = (s) => {
		const { offset, length } = codec.Span.split(s).fields;
		return frame.subarray(Number(offset), Number(offset + length));
	};
	assert.deepEqual(span(info.payload), Uint8Array.of(3, 255));
	assert.equal(text(span(info.frame_id)), "cam");
	assert.equal(text(span(info.format)), "h264");
});
const twist = ok(
	"compile_schema_text",
	"geometry_msgs/Twist",
	"Vector3 linear\nVector3 angular",
	"geometry_msgs/Vector3\nfloat64 x\nfloat64 y\nfloat64 z",
);
const twistFrame = ok(
	"json_to_cdr",
	twist,
	JSON.stringify({ linear: { x: 1.25, y: -2.5, z: 0 }, angular: { x: 0, y: 0, z: 3.75 } }),
);
api.arena(() => assert.deepEqual(vec(codec.encode_twist_cdr(1.25, -2.5, 0, 0, 0, 3.75)), twistFrame));
console.log(`ros_cdr wasm32 parity passed (${lines.length} calls)`);
