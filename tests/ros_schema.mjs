import assert from "node:assert/strict";
import { createHash } from "node:crypto";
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
	const hash = (type, body, refs = "") =>
		text(ros.hash_msg_with_references_text(encode(type), encode(body), encode(refs)));
	const canonical = (type, body, refs = "") =>
		text(ros.canonical_json_with_references_text(encode(type), encode(body), encode(refs)));
	const schemaOf = (type, body, refs = "") =>
		text(ros.json_schema_with_references_text(encode(type), encode(body), encode(refs)));
	const idlText = (result) => {
		const { tag, fields } = api.types.Result_String_ros_schema_ast_IdlError.split(result);
		return tag === "Ok" ? text(fields._0) : ros.IdlError.split(fields._0).tag;
	};
	const idl = (type, body, refs = "") => idlText(ros.hash_idl_text(encode(type), encode(body), encode(refs)));
	const idlDependencies = (type, body) => idlText(ros.idl_dependencies_text(encode(type), encode(body)));
	const idlCanonical = (type, body, refs = "") =>
		idlText(ros.idl_canonical_json_text(encode(type), encode(body), encode(refs)));
	const descText = (result) => {
		const { tag, fields } = api.types.Result_String_ros_schema_descriptor_DescriptorError.split(result);
		return tag === "Ok" ? text(fields._0) : ros.DescriptorError.split(fields._0).tag;
	};
	const msgDependencies = (type, body) => descText(ros.msg_dependencies_text(encode(type), encode(body)));
	const digest = (document) => `RIHS01_${createHash("sha256").update(document).digest("hex")}`;
	assert.equal(hash(name, source), expected);
	assert.equal(hash(name, "# comment\n string   data # trailing\n"), expected);
	assert.equal(hash(name, 'string COLOR="#ff0000"\nstring data "a#b"\n'), expected);
	for (const invalid of [
		"uint8[0] value\n",
		"uint8[005] value\n",
		"uint8[<=0] value\n",
		"string<=0 value\n",
		"uint8 value\nuint16 value\n",
	]) {
		assert.equal(hash(name, invalid), "");
	}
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
	const wrapper = "struct\nFoo_Request { long n; }; struct\tFoo_Response { boolean ok; };";
	assert.equal(idl("example/srv/Foo_Request", wrapper), hash("example/srv/Foo_Request", "int32 n"));
	assert.equal(idl("example/srv/Foo_Response", wrapper), hash("example/srv/Foo_Response", "bool ok"));
	assert.equal(idl("example/srv/Foo", wrapper), "NoMatchingStruct");
	assert.equal(idl("example/srv/Foo", "construct Foo {};"), "NoMatchingStruct");
	assert.equal(idl("example/srv/Foo_Request", wrapper + wrapper), "InvalidDefinition");
	const mixed = "struct Other { a::msg::A a; }; struct Foo { sequence<b::msg::B> b; long n; };";
	assert.equal(idlDependencies("example/msg/Foo", mixed), "b/msg/B\n");
	assert.equal(idlDependencies("example/msg/Other", mixed), "a/msg/A\n");
	assert.equal(idlDependencies("example/msg/Missing", mixed), "NoMatchingStruct");
	assert.equal(idlDependencies("example/msg/Foo", mixed + mixed), "InvalidDefinition");
	const idlReferences = "geometry_msgs/msg/Point\nfloat64 x\nfloat64 y\nfloat64 z\n";
	assert.equal(
		idl("example/msg/Root", "module example { struct Root { geometry_msgs::msg::Point point; }; };", idlReferences),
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
	assert.equal(
		hash(
			"geometry_msgs/msg/Pose",
			"Point position\nQuaternion orientation\n",
			poseReferences.split("\n===\n").reverse().join("\n===\n"),
		),
		poseHash,
	);
	const msgHash = (msg) => hash("example/msg/Same", msg);
	const idlHash = (input) => idl("example/msg/Same", input);
	for (const [input, msg] of [
		["struct Same {};", ""],
		["module example { struct Same { sequence<unsigned long> values; }; };", "uint32[] values"],
		["struct Same { sequence<wchar> a; sequence<wstring> b; };", "wchar[] a\nwstring[] b\n"],
		["struct Same { sequence<string<8>> a; sequence<string<8>, 4> b; };", "string<=8[] a\nstring<=8[<=4] b\n"],
		['struct Same { @verbatim(text="(a) b)") @key\tunsigned long id; };', "uint32 id\n"],
	]) {
		assert.match(msgHash(msg), /^RIHS01_/);
		assert.equal(idlHash(input), msgHash(msg), input);
	}
	for (const [member, msg, from, to] of [
		["char value", "char value", 3, 13],
		["char value[4]", "char[4] value", 51, 61],
		["sequence<char, 4> value", "char[<=4] value", 99, 109],
		["sequence<char> value", "char[] value", 147, 157],
	]) {
		const doc = canonical("example/msg/Same", msg);
		assert.equal(JSON.parse(doc).type_description.fields[0].type.type_id, from);
		assert.equal(
			idlHash(`struct Same { ${member}; };`),
			digest(doc.replace(`"type_id": ${from},`, `"type_id": ${to},`)),
		);
	}
	for (const invalid of [`uint8 ${"x".repeat(4097)}\n`, `string value ${"x".repeat(4097)}\n`, "wstring<=05 value\n"]) {
		assert.equal(hash(name, invalid), "");
	}
	const longFields = Array.from({ length: 261 }, (_, index) => `bool f${index}${"x".repeat(4000)}\n`).join("");
	assert.equal(canonical(name, longFields), "");
	assert.equal(schemaOf(name, longFields), "");

	// Exercise the public bindings against the complete reference graph in
	// each official TypeDescription. Node supplies an independent digest.
	const fixture = (path) => readFileSync(new URL(`./fixtures/ros_schema/${path}`, import.meta.url), "utf8");
	for (const distro of ["jazzy", "humble"]) {
		for (const file of distro === "jazzy"
			? [
					"std_msgs_String",
					"geometry_msgs_Pose",
					"sensor_msgs_Image",
					"sensor_msgs_Range",
					"nav_msgs_Odometry",
					"tf2_msgs_TFMessage",
					"action_msgs_GoalInfo",
					"rcl_interfaces_ParameterDescriptor",
				]
			: ["sensor_msgs_Range"]) {
			const doc = fixture(`${distro}/canonical/${file}.json`);
			const { type_description, referenced_type_descriptions } = JSON.parse(doc);
			const type = type_description.type_name;
			const body = fixture(`${distro}/official/${type}.msg`);
			const refs = referenced_type_descriptions
				.map(({ type_name }) => `${type_name}\n${fixture(`jazzy/official/${type_name}.msg`)}`)
				.join("\n===\n");
			assert.equal(canonical(type, body, refs), doc, type);
			assert.equal(hash(type, body, refs), digest(doc), type);
		}
	}
	const time = "builtin_interfaces/msg/Time\nint32 sec\nuint32 nanosec";
	const header = "std_msgs/msg/Header\nbuiltin_interfaces/msg/Time stamp\nstring frame_id";
	const cyclicTime = "builtin_interfaces/msg/Time\nstd_msgs/msg/Header header";
	const unused = "example/msg/Unused\nuint8 a";
	const jsonSchema = (...refs) => schemaOf("example/msg/Root", "std_msgs/Header header\n", refs.join("\n===\n"));
	assert.equal(jsonSchema(header, time), jsonSchema(time, header));
	for (const refs of [
		[header, time],
		[header, time, unused],
	]) {
		const doc = JSON.parse(jsonSchema(...refs));
		assert.deepEqual(doc.required, ["header"]);
		assert.deepEqual(doc.$defs["std_msgs/msg/Header"].required, ["stamp", "frame_id"]);
		assert.deepEqual(doc.$defs["builtin_interfaces/msg/Time"].required, ["sec", "nanosec"]);
	}
	for (const refs of [[header], [header, time, time], [header, cyclicTime]]) {
		assert.equal(jsonSchema(...refs), "");
	}
	const bounded = JSON.parse(schemaOf(name, "wchar value\nstring<=8 text\nwstring<=4 wide\n"));
	assert.deepEqual(bounded.required, ["value", "text", "wide"]);
	assert.deepEqual(bounded.properties, {
		value: { type: "integer" },
		text: { type: "string", maxLength: 8 },
		wide: { type: "string", maxLength: 4 },
	});
	const emptyObject = '"type":"object","properties":{},"additionalProperties":false';
	const expectedSchema = (type, body) =>
		`{"$schema":"https://json-schema.org/draft/2020-12/schema","title":"${type}",${body}}`;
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
				'"type":"object","properties":{"trigger":{"$ref":"#/$defs/std_msgs~1msg~1Empty"}},"required":["trigger"],"additionalProperties":false',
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
			expectedSchema(
				"example/msg/Named",
				`"type":"object","properties":{${properties}},"required":${JSON.stringify(Object.keys(JSON.parse(`{${properties}}`)))},"additionalProperties":false`,
			),
		);
	}
	for (const empty of emptyDefinitions.slice(0, 4)) {
		assert.equal(
			hash("std_msgs/msg/Empty", empty),
			"RIHS01_20b625256f32d5dbc0d04fee44f43c41e51c70d3502f84b4a08e7a9c26a96312",
		);
	}
	assert.equal(
		idl("example/msg/Empty", "struct Empty {};"),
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
	assert.deepEqual(JSON.parse(schemaOf(name, source)), {
		$schema: "https://json-schema.org/draft/2020-12/schema",
		title: name,
		type: "object",
		properties: { data: { type: "string" } },
		required: ["data"],
		additionalProperties: false,
	});

	// IDL typedef with tabs/newlines and bounded string arrays, plus malformed type names.
	assert.equal(
		idlHash(
			"module example { typedef\tstring<10>\nAlias[4]; typedef\nwstring<6>\tWide[2]; struct Same { Alias names; Wide labels; }; };",
		),
		msgHash("string<=10[4] names\nwstring<=6[2] labels\n"),
	);
	for (const bad of ["", "Valid", "pkg/idl/Valid", "pkg/msg/9Valid", "pkg/msg/Valid/Extra"]) {
		assert.equal(idl(bad, "struct Valid { long a; };"), "InvalidDefinition");
		assert.equal(idlDependencies(bad, "struct Valid { long a; };"), "InvalidDefinition");
		assert.equal(idlCanonical(bad, "struct Valid { long a; };"), "InvalidDefinition");
	}
	assert.equal(
		msgDependencies("geometry_msgs/msg/Pose", "Point p\nQuaternion q\n"),
		"geometry_msgs/msg/Point\ngeometry_msgs/msg/Quaternion\n",
	);

	// IDL canonical JSON and tagged `idl:` references preserve IDL char (type_id = 13/61/109/157).
	const childIdl = "module example { struct Child { char code; char tag[4]; }; };";
	const parentIdl =
		"module example { struct Parent { example::msg::Child child; sequence<char, 3> letters; sequence<char> stream; }; };";
	const parentCanonical = idlCanonical("example/msg/Parent", parentIdl, `idl:example/msg/Child\n${childIdl}`);
	const parentHash = idl("example/msg/Parent", parentIdl, `idl:example/msg/Child\n${childIdl}`);
	assert.equal(digest(parentCanonical), parentHash);
	assert.match(parentCanonical, /"type_id": 13,/);
	assert.match(parentCanonical, /"type_id": 61,/);
	assert.match(parentCanonical, /"type_id": 109,/);
	assert.match(parentCanonical, /"type_id": 157,/);
});
console.log("ros_schema wasm32 parity passed");
