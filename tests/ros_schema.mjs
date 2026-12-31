import assert from "node:assert/strict";
import { load } from "../.tmp/crates/ros_schema/wasm32/index.mjs";

const api = await load();
api.arena(() => {
	const { ros_schema: ros } = api;
	const encode = (text) => {
		const bytes = new TextEncoder().encode(text);
		const region = api.reserve(bytes.byteLength);
		region.write(bytes);
		return region;
	};
	const text = (region) => api.copyText(region);
	const name = "std_msgs/msg/String";
	const source = "string data\n";
	const expected = "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18";
	assert.equal(text(ros.hash_msg_text(encode(name), encode(source))), expected);
	assert.equal(text(ros.hash_msg_text(encode(name), encode("# comment\n string   data # trailing\n"))), expected);
	assert.equal(ros.parse_msg_text(encode(name), encode('string COLOR="#ff0000"\nstring data "a#b"\n')), true);
	for (const invalid of ["uint8[0] value\n", "uint8[005] value\n", "uint8[<=0] value\n", "string<=0 value\n"]) {
		assert.equal(ros.parse_msg_text(encode(name), encode(invalid)), false);
	}
	assert.equal(ros.parse_msg_text(encode(name), encode("uint8 value\nuint16 value\n")), false);
	assert.equal(
		ros.parse_srv_text(encode("std_srvs/srv/SetBool"), encode("bool data\n---\nbool success\nstring message\n")),
		true,
	);
	assert.equal(
		ros.parse_action_text(
			encode("example/action/DoThing"),
			encode("int32 goal\n---\nbool result\n---\nstring feedback\n"),
		),
		true,
	);
	assert.equal(
		ros.parse_idl_text(
			encode("example/msg/Idl"),
			encode("module example { struct Idl { sequence<unsigned long> values; }; };"),
		),
		true,
	);
	assert.equal(ros.parse_idl_text(encode("example/msg/Empty"), encode("struct Empty {};")), true);
	assert.equal(
		ros.parse_idl_text(
			encode("example/msg/Wide"),
			encode("struct Wide { sequence<char> c; sequence<wchar> w; sequence<string<8>, 4> s; };"),
		),
		true,
	);
	const idlReferences = "geometry_msgs/msg/Point\nfloat64 x\nfloat64 y\nfloat64 z\n";
	assert.equal(
		text(
			ros.hash_idl_text(
				encode("example/msg/Root"),
				encode("module example { struct Root { geometry_msgs::msg::Point point; }; };"),
				encode(idlReferences),
			),
		),
		"RIHS01_84ae195686f09abe8bd1c40370d6c2cd7ee72477ef84ea188b1b5305affb4fed",
	);
	const poseReferences =
		"geometry_msgs/msg/Point\nfloat64 x\nfloat64 y\nfloat64 z\n===\ngeometry_msgs/msg/Quaternion\nfloat64 x 0\nfloat64 y 0\nfloat64 z 0\nfloat64 w 1\n";
	const poseHash = text(
		ros.hash_msg_with_references_text(
			encode("geometry_msgs/msg/Pose"),
			encode("Point position\nQuaternion orientation\n"),
			encode(poseReferences),
		),
	);
	assert.equal(poseHash, "RIHS01_d501954e9476cea2996984e812054b68026ae0bfae789d9a10b23daf35cc90fa");
	const schema = text(ros.json_schema_text(encode(name), encode(source)));
	assert.ok(schema.includes('"additionalProperties":false'));
});
console.log("ros_schema wasm32 parity passed");
