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
});
console.log("ros_cdr wasm32 parity passed");
