import assert from "node:assert/strict";
import { load } from "../.tmp/crates/ros_cdr/wasm32/index.mjs";

const api = await load();
api.arena(() => {
	const r = api.ros_cdr;
	const encode = (value) => {
		const bytes = new TextEncoder().encode(value);
		const region = api.reserve(bytes.byteLength);
		region.write(bytes);
		return region;
	};
	const text = (region) => api.copyText(region);
	assert.equal(
		text(
			r.cdr_to_json_text(
				encode("std_msgs/msg/String"),
				encode("string data\n"),
				encode("000100000600000068656c6c6f00"),
			),
		),
		'{"data":"hello"}',
	);
	assert.equal(
		text(r.json_to_cdr_text(encode("std_msgs/msg/String"), encode("string data\n"), encode('{"data":"hello"}'))),
		"000100000600000068656c6c6f00",
	);
	assert.equal(text(r.cdr_to_json_text(encode("std_msgs/msg/Empty"), encode(""), encode("0001000000000000"))), "{}");
	assert.equal(text(r.json_to_cdr_text(encode("std_msgs/msg/Empty"), encode(""), encode("{}"))), "0001000000000000");
	assert.equal(
		text(
			r.cdr_to_json_base64_text(
				encode("example/msg/Bytes"),
				encode("uint8[] data\n"),
				encode("0001000003000000010203"),
				encode(""),
			),
		),
		'{"data":"AQID"}',
	);
	assert.equal(
		text(
			r.cdr_to_json_metadata_text(
				encode("example/msg/Bytes"),
				encode("uint8[] data\n"),
				encode("0001000003000000010203"),
				encode(""),
			),
		),
		'{"data":{"offset":8,"length":3}}',
	);
	const bytesFrame = new Uint8Array([0, 1, 0, 0, 3, 0, 0, 0, 1, 2, 3]);
	assert.equal(
		text(
			r.cdr_to_json_bytes_base64_with_references(
				encode("example/msg/Bytes"),
				encode("uint8[] data\n"),
				api.copy(bytesFrame),
				encode(""),
			),
		),
		'{"data":"AQID"}',
	);
	assert.equal(
		text(
			r.cdr_to_json_bytes_metadata_with_references(
				encode("example/msg/Bytes"),
				encode("uint8[] data\n"),
				api.copy(bytesFrame),
				encode(""),
			),
		),
		'{"data":{"offset":8,"length":3}}',
	);
	assert.equal(
		text(
			r.json_to_cdr_base64_text(
				encode("example/msg/Bytes"),
				encode("uint8[] data\n"),
				encode('{"data":"AQID"}'),
				encode(""),
			),
		),
		"0001000003000000010203",
	);
	assert.deepEqual(
		api.copyBytes(
			r.json_to_cdr_bytes_base64_with_references(
				encode("example/msg/Bytes"),
				encode("uint8[] data\n"),
				encode('{"data":"AQID"}'),
				encode(""),
			),
		),
		bytesFrame,
	);
	const descriptorHandle = r.compile_schema_text(encode("std_msgs/msg/String"), encode("string data\n"), encode(""));
	const descriptor = api.copyBytes(descriptorHandle);
	const frame = new Uint8Array([0, 1, 0, 0, 6, 0, 0, 0, 104, 101, 108, 108, 111, 0]);
	assert.equal(text(r.cdr_to_json_compiled(api.copy(descriptor), api.copy(frame))), '{"data":"hello"}');
	const encoded = r.json_to_cdr_compiled(api.copy(descriptor), encode('{"data":"hello"}'));
	assert.deepEqual(api.copyBytes(encoded), frame);
});
console.log("ros_cdr wasm32 parity passed");
