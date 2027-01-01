import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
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
	const encodeDescriptor = (name, body, refs) => {
		const result = ros.encode_text(encode(name), encode(body), encode(refs));
		const { tag, fields } = api.types.Result_Vec_u8_ros_schema_descriptor_DescriptorError.split(result);
		return tag === "Ok" ? Buffer.from(api.copyBytes(fields._0)) : ros.DescriptorError.split(fields._0).tag;
	};
	const descriptor = (...refs) =>
		encodeDescriptor("sensor_msgs/msg/Range", "std_msgs/Header header\nfloat32 range\n", refs.join("\n===\n"));
	const check = (operation, bytes) => {
		const region = api.reserve(bytes.byteLength);
		region.write(bytes);
		const { tag, fields } = api.types.Result_unit_ros_schema_descriptor_DescriptorError.split(operation(region));
		return tag === "Ok" ? tag : ros.DescriptorError.split(fields._0).tag;
	};
	const checkBoth = (bytes, expected) => {
		assert.equal(check(ros.decodes, bytes), expected);
		assert.equal(check(ros.validate_bytes, bytes), expected);
	};
	for (const refs of [
		[header, time],
		[time, header],
		[header, time, unused],
	]) {
		assert.ok(JSON.parse(jsonSchema(...refs)).$defs["std_msgs/msg/Header"]);
		checkBoth(descriptor(...refs), "Ok");
	}
	for (const refs of [[header], [header, time, time], [header, cyclicTime]]) {
		assert.equal(jsonSchema(...refs), "");
		assert.equal(descriptor(...refs), "Invalid");
	}
	const encoded = descriptor(header, time);
	assert.deepEqual(encoded, readFileSync(new URL("../.tmp/crates/ros_schema/range.rsc", import.meta.url)));
	// A retargeted reference is a graph fault that only setup-time validation sees.
	const cyclic = encodeDescriptor("example/msg/A", "B b\n", "example/msg/B\nC c\n===\nexample/msg/C\nuint8 a");
	checkBoth(cyclic, "Ok");
	cyclic.write("example/msg/B", cyclic.indexOf("example/msg/C"));
	assert.equal(check(ros.decodes, cyclic), "Ok");
	assert.equal(check(ros.validate_bytes, cyclic), "Invalid");
	const wrongId = Buffer.from(encoded);
	wrongId[wrongId.indexOf("nested_type") + "nested_type".length] = 3;
	checkBoth(wrongId, "Invalid");
	checkBoth(encoded.subarray(0, -1), "Invalid");
	for (const [offset, value, expected] of [
		[0, 0, "Invalid"],
		[4, 0, "Invalid"],
		[4, 514, "TooLarge"],
		[8, 4097, "TooLarge"],
		[12 + encoded.readUInt32LE(8), 513, "TooLarge"],
	]) {
		const changed = Buffer.from(encoded);
		changed.writeUInt32LE(value, offset);
		checkBoth(changed, expected);
	}
	checkBoth(new Uint8Array(4 * 1024 * 1024 + 1), "TooLarge");
	assert.equal(encodeDescriptor(name, "bool", ""), "Invalid");
	assert.equal(encodeDescriptor(`p/${"x".repeat(4091)}`, "", ""), "TooLarge");
	const fields = Array.from({ length: 513 }, (_, i) => `bool f${i}\n`).join("");
	for (const body of [fields, " ".repeat(1024 * 1024 + 1), `bool ${"a".repeat(4097)}`]) {
		assert.equal(encodeDescriptor(name, body, ""), "TooLarge");
	}
	const references = Array.from({ length: 513 }, (_, i) => `example/msg/B${i}\nbool b`).join("\n===\n");
	assert.equal(encodeDescriptor(name, "", references), "TooLarge");
	const pkg = "p".repeat(4090);
	const body = Array.from({ length: 512 }, (_, i) => `C f${i}\n`).join("");
	assert.equal(encodeDescriptor(`${pkg}/A`, body, `${pkg}/B\n${body}\n===\n${pkg}/C\nbool a`), "TooLarge");

	const bounded = JSON.parse(
		text(ros.json_schema_text(encode(name), encode("wchar value\nstring<=8 text\nwstring<=4 wide\n"))),
	);
	assert.deepEqual(bounded.properties, {
		value: { type: "integer" },
		text: { type: "string", maxLength: 8 },
		wide: { type: "string", maxLength: 4 },
	});
	const emptyObject = '"type":"object","properties":{},"additionalProperties":false';
	const expectedSchema = (type, body) =>
		`{"$schema":"https://json-schema.org/draft/2020-12/schema","title":"${type}",${body}}`;
	const schemaOf = (type, body) => text(ros.json_schema_text(encode(type), encode(body)));
	// The last two are what a catalog gives for an empty `.msg` and an empty IDL struct.
	const emptyDefinitions = [
		"",
		"# nothing here\n",
		"uint8 LIMIT=3\n",
		"uint8 structure_needs_at_least_one_member\n",
		"byte structure_needs_at_least_one_member\n",
	];
	for (const empty of emptyDefinitions) {
		for (const type of [
			"std_msgs/msg/Empty",
			"std_srvs/srv/Empty_Request",
			"std_srvs/srv/Empty_Response",
			"example/action/Empty_Goal",
			"example/action/Empty_Result",
			"example/action/Empty_Feedback",
		]) {
			assert.equal(schemaOf(type, empty), expectedSchema(type, emptyObject));
		}
		for (const [body, object] of [
			[
				"std_msgs/Empty trigger\n",
				'"type":"object","properties":{"trigger":{"$ref":"#/$defs/std_msgs~1msg~1Empty"}},"additionalProperties":false',
			],
			[empty, emptyObject],
		]) {
			assert.equal(
				text(
					ros.json_schema_with_references_text(
						encode("example/msg/Root"),
						encode(body),
						encode(`std_msgs/msg/Empty\n${empty}`),
					),
				),
				expectedSchema("example/msg/Root", `${object},"$defs":{"std_msgs/msg/Empty":{${emptyObject}}}`),
			);
		}
	}
	for (const [fields, properties] of [
		["string structure_needs_at_least_one_member\n", '"structure_needs_at_least_one_member":{"type":"string"}'],
		["int8 structure_needs_at_least_one_member\n", '"structure_needs_at_least_one_member":{"type":"integer"}'],
		[
			"uint8[2] structure_needs_at_least_one_member\n",
			'"structure_needs_at_least_one_member":{"type":"array","items":{"type":"integer"},"minItems":2,"maxItems":2}',
		],
		[
			"uint8 structure_needs_at_least_one_member\nbool b\n",
			'"structure_needs_at_least_one_member":{"type":"integer"},"b":{"type":"boolean"}',
		],
		["uint8 other\n", '"other":{"type":"integer"}'],
	]) {
		assert.equal(
			schemaOf("example/msg/Named", fields),
			expectedSchema("example/msg/Named", `"type":"object","properties":{${properties}},"additionalProperties":false`),
		);
	}
	for (const empty of emptyDefinitions.slice(0, 4)) {
		assert.equal(
			text(ros.hash_msg_text(encode("std_msgs/msg/Empty"), encode(empty))),
			"RIHS01_20b625256f32d5dbc0d04fee44f43c41e51c70d3502f84b4a08e7a9c26a96312",
		);
	}
	assert.equal(
		text(ros.hash_idl_text(encode("example/msg/Empty"), encode("struct Empty {};"), encode(""))),
		"RIHS01_e26c7a54dea779dcf4b26a9a7441d2cd92c18af320f08f77b378dda771553c01",
	);
	const serviceReferences = `${time}\n===\nservice_msgs/msg/ServiceEventInfo\nuint8 event_type\nbuiltin_interfaces/msg/Time stamp\nuint8[16] client_gid\nint64 sequence_number`;
	assert.equal(
		text(ros.hash_srv_text(encode("std_srvs/srv/Empty"), encode("---"), encode(serviceReferences))),
		"RIHS01_5888399dedec5ccc85ea6451949fd2c9f97bfdf963f9a588821639fcd31b5d19",
	);
	assert.equal(
		text(
			ros.hash_action_text(
				encode("example/action/Empty"),
				encode("---\n---"),
				encode(`${serviceReferences}\n===\nunique_identifier_msgs/msg/UUID\nuint8[16] uuid`),
			),
		),
		"RIHS01_0257fc410798eb06f63964005e4dc6d8303582eeec6fc1f39585f900f3903c33",
	);
	const schema = text(ros.json_schema_text(encode(name), encode(source)));
	assert.ok(schema.includes('"additionalProperties":false'));
});
console.log("ros_schema wasm32 parity passed");
