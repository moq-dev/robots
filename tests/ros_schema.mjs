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
	const msgHash = (msg) => text(ros.hash_msg_text(encode("example/msg/Same"), encode(msg)));
	const idlHash = (idl) => text(ros.hash_idl_text(encode("example/msg/Same"), encode(idl), encode("")));
	for (const [idl, msg] of [
		["struct Same {};", ""],
		["struct Same { sequence<wchar> a; sequence<wstring> b; };", "wchar[] a\nwstring[] b\n"],
		["struct Same { sequence<string<8>> a; sequence<string<8>, 4> b; };", "string<=8[] a\nstring<=8[<=4] b\n"],
		['struct Same { @verbatim(text="(a) b)") @key\tunsigned long id; };', "uint32 id\n"],
	]) {
		assert.match(msgHash(msg), /^RIHS01_/);
		assert.equal(idlHash(idl), msgHash(msg), idl);
	}
	const charJson = text(ros.canonical_json_msg(encode("example/msg/Same"), encode("char value\n")));
	assert.ok(charJson.includes('"type_id": 3,'));
	assert.equal(
		idlHash("struct Same { char value; };"),
		text(ros.hash_canonical_text(encode(charJson.replace('"type_id": 3,', '"type_id": 13,')))),
	);
	for (const invalid of [`uint8 ${"x".repeat(4097)}\n`, `string value ${"x".repeat(4097)}\n`, "wstring<=05 value\n"]) {
		assert.equal(ros.parse_msg_text(encode(name), encode(invalid)), false);
	}
	const longFields = Array.from({ length: 261 }, (_, index) => `bool f${index}${"x".repeat(4000)}\n`).join("");
	assert.equal(ros.parse_msg_text(encode(name), encode(longFields)), true);
	assert.equal(text(ros.canonical_json_msg(encode(name), encode(longFields))), "");
	assert.equal(text(ros.json_schema_text(encode(name), encode(longFields))), "");

	const time = "builtin_interfaces/msg/Time\nint32 sec\nuint32 nanosec";
	const header = "std_msgs/msg/Header\nbuiltin_interfaces/msg/Time stamp\nstring frame_id";
	const cyclicTime = "builtin_interfaces/msg/Time\nstd_msgs/msg/Header header";
	const unused = "example/msg/Unused\nuint8 a";
	const root = [encode("example/msg/Root"), encode("std_msgs/Header header\n")];
	const jsonSchema = (...refs) => text(ros.json_schema_with_references_text(...root, encode(refs.join("\n===\n"))));
	const descriptor = (...refs) => api.copyBytes(ros.encode_text(...root, encode(refs.join("\n===\n"))));
	const region = (bytes) => {
		const value = api.reserve(bytes.byteLength);
		value.write(bytes);
		return value;
	};
	for (const refs of [
		[header, time],
		[time, header],
		[header, time, unused],
	]) {
		assert.ok(JSON.parse(jsonSchema(...refs)).$defs["std_msgs/msg/Header"]);
		const bytes = descriptor(...refs);
		assert.ok(ros.decodes(region(bytes)));
		assert.ok(ros.validate_bytes(region(bytes)));
	}
	for (const refs of [[header], [header, time, time], [header, cyclicTime]]) {
		assert.equal(jsonSchema(...refs), "");
		assert.equal(descriptor(...refs).byteLength, 0);
	}
	// Tampering: a retargeted reference is a graph fault that only setup-time
	// validation sees, while a wrong type id is a local fault.
	const chain = api.copyBytes(
		ros.encode_text(
			encode("example/msg/A"),
			encode("B b\n"),
			encode("example/msg/B\nC c\n===\nexample/msg/C\nuint8 a"),
		),
	);
	assert.ok(ros.validate_bytes(region(chain)));
	const cyclic = Buffer.from(chain);
	cyclic.write("example/msg/B", cyclic.indexOf("example/msg/C"));
	assert.equal(ros.decodes(region(cyclic)), true);
	assert.equal(ros.validate_bytes(region(cyclic)), false);
	const encoded = Buffer.from(descriptor(header, time));
	const wrongId = Buffer.from(encoded);
	wrongId[wrongId.indexOf("nested_type") + "nested_type".length] = 3;
	assert.equal(ros.decodes(region(wrongId)), false);
	assert.equal(ros.decodes(region(encoded.subarray(0, -1))), false);

	const bounded = JSON.parse(
		text(ros.json_schema_text(encode(name), encode("wchar value\nstring<=8 text\nwstring<=4 wide\n"))),
	);
	assert.deepEqual(bounded.properties, {
		value: { type: "integer" },
		text: { type: "string", maxLength: 8 },
		wide: { type: "string", maxLength: 4 },
	});
	const schema = text(ros.json_schema_text(encode(name), encode(source)));
	assert.ok(schema.includes('"additionalProperties":false'));
});
console.log("ros_schema wasm32 parity passed");
