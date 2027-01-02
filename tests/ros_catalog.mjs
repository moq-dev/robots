import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { load } from "../.tmp/crates/ros_catalog/wasm32/index.mjs";

const api = await load();
const r = api.ros_catalog;
const fixture = (name) => readFileSync(new URL(`fixtures/${name}`, import.meta.url));
const input = (s) => api.copy(typeof s === "string" ? new TextEncoder().encode(s) : s);
const option = (type, value) => {
	const o = api.types[`Option_${type}`].split(value);
	return o.tag === "Some" ? o.fields._0 : undefined;
};
const bytes = (value) => api.copyBytes(option("Vec_u8", value));
const string = (value) => api.copyText(option("String", value));
const lease = (b) => option("ros_catalog_envelope_LeaseSnapshot", r.decode_lease(input(b)));
const cmd = (b) => option("ros_catalog_envelope_CommandMessage", r.decode_command(input(b)));
const lines = (name) => fixture(name).toString().trim().split("\n");
const commands = lines("ros_command/valid.jsonl");
const leases = lines("ros_lease/valid.jsonl");
const compact = fixture("ros_catalog/encoded.bin");
const stop = fixture("ros_command/stop.bin");
api.arena(() => {
	assert.deepEqual(bytes(r.encode_catalog(input(fixture("ros_catalog/valid.json")))), new Uint8Array(compact));
	for (const bad of ["malformed", "unknown-root-field", "unknown-clock-field"])
		assert.equal(r.decode_catalog(input(fixture(`ros_catalog/${bad}.json`))), false);
	for (const line of lines("ros_command/invalid.jsonl")) assert.equal(cmd(line), undefined, line);
	for (const line of commands) assert.equal(r.valid_command(input(line)), true, line);
	const takeover = r.CommandMessage.split(cmd(commands[3])).fields;
	assert.equal(r.CommandKind.split(takeover.kind).tag, "Takeover");
	assert.equal(option("u64", takeover.grant_id), 9007199254740993n);
	assert.equal(option("u64", takeover.expected_lease_epoch), 42n);
	const encoded = bytes(
		r.encode_command(input("release"), input("null"), input("18446744073709551615"), input("test")),
	);
	assert.equal(
		new TextDecoder().decode(encoded),
		'{"kind":"release","expected_lease_epoch":null,"grant_id":18446744073709551615,"expected_broadcast_identity":"test"}',
	);
	for (const line of lines("ros_lease/invalid.jsonl")) assert.equal(lease(line), undefined, line);
	for (const line of leases) {
		const fields = r.LeaseSnapshot.split(lease(line)).fields;
		assert.equal(fields.changed_at, 18446744073709551615n);
		assert.equal(fields.grant_id, 9007199254740994n);
		assert.equal(fields.owner, 3159282601090220207n);
	}
	assert.equal(new TextDecoder().decode(bytes(r.encode_lease(lease(leases[0])))), leases[0]);
	assert.deepEqual(
		bytes(r.encode_motion(0x0102030405060708n, 0x090a0b0c0d0e0f10n, input(r.zero_twist_payload()))),
		new Uint8Array(stop),
	);
	assert.equal(option("Vec_u8", r.encode_motion(0x0102030405060708n, 0n, input(r.zero_twist_payload()))), undefined);
	const frame = r.CmdVelFrame.split(option("ros_catalog_motion_CmdVelFrame", r.decode_motion(input(stop)))).fields;
	assert.equal(frame.lease_epoch, 0x0102030405060708n);
	assert.equal(frame.grant_id, 0x090a0b0c0d0e0f10n);
	assert.deepEqual(api.copyBytes(frame.cdr), new Uint8Array(stop.subarray(16)));
	const zeroGrant = new Uint8Array(stop);
	zeroGrant.fill(0, 8, 16);
	assert.equal(option("ros_catalog_motion_CmdVelFrame", r.decode_motion(input(zeroGrant))), undefined);
	for (let i = 0; i < 21; i++)
		assert.equal(option("ros_catalog_motion_CmdVelFrame", r.decode_motion(input(stop.subarray(0, i)))), undefined);
	assert.equal(option("ros_catalog_motion_CmdVelFrame", r.decode_motion(input(new Uint8Array(65553)))), undefined);
});

const parity = readFileSync(".tmp/crates/ros_catalog/mutations.bin");
let offset = 0;
for (const [sample, limit, check] of [
	[compact, 1048576, (b) => r.decode_catalog(input(b))],
	[Buffer.from(commands[0]), 1048576, (b) => r.valid_command(input(b))],
	[Buffer.from(leases[0]), 1048576, (b) => lease(b) !== undefined],
]) {
	const padded = Buffer.alloc(limit + 1, 32);
	sample.copy(padded);
	api.arena(() => {
		assert.equal(check(padded.subarray(0, limit)), true);
		assert.equal(check(padded), false);
	});
	for (let i = 0; i < sample.length; i++)
		api.arena(() => {
			assert.equal(check(sample.subarray(0, i)), false, `cut at ${i}`);
			const mutated = Buffer.from(sample);
			mutated[i] ^= 1;
			assert.equal(Number(check(mutated)), parity[offset++], `flip at ${i}`);
			mutated[i] = 255;
			assert.equal(check(mutated), false);
		});
}
assert.equal(offset, parity.length);
api.arena(() => {
	const index = r.schema_index();
	for (const file of ["Foo.idl", "Parent.msg"]) {
		const path = input(`pkg/msg/${file}`);
		const name = string(r.type_name_for_path(path));
		const source = input(fixture(`ros_catalog/characters/pkg/msg/${file}`));
		const result = r.index_source(index, path, input(name), source);
		assert.equal(api.types.Result_unit_ros_catalog_schema_SourceError.split(result).tag, "Ok");
	}
	const parent = input("pkg/msg/Parent");
	assert.equal(string(r.definition(index, parent)), "Foo child\nchar legacy\n");
	assert.equal(
		string(r.file_references(index, input("pkg/msg/Parent.msg"), parent)),
		"pkg/msg/Foo\nidl::char value\nidl::char[2] fixed\nidl::char[] data\n",
	);
});
api.arena(() => {
	const index = r.schema_index();
	const add = (name, body) => {
		const path = input(`share/p/msg/${name}.msg`);
		const ty = string(r.type_name_for_path(path));
		assert.equal(ty, `p/msg/${name}`);
		const result = r.index_source(index, path, input(ty), input(body));
		assert.equal(api.types.Result_unit_ros_catalog_schema_SourceError.split(result).tag, "Ok");
	};
	add("A", "B[] sub");
	add("B", "C child");
	add("C", "bool value");
	assert.equal(
		string(r.references_for(index, input("other/msg/Root"), input("p/A x\np/C y"))),
		"p/msg/C\nbool value\n===\np/msg/B\nC child\n===\np/msg/A\nB[] sub",
	);
	assert.equal(
		string(r.references_for_deps(index, input("other/msg/Root"), input("p/msg/A\np/msg/C\n"))),
		"p/msg/C\nbool value\n===\np/msg/B\nC child\n===\np/msg/A\nB[] sub",
	);
	assert.equal(option("String", r.references_for(index, input("p/msg/C"), input("A parent"))), undefined);
	const headerIndex = r.schema_index();
	const headerRes = r.index_source(
		headerIndex,
		input("share/std_msgs/msg/Header.msg"),
		input("std_msgs/msg/Header"),
		input("string frame_id\n"),
	);
	assert.equal(api.types.Result_unit_ros_catalog_schema_SourceError.split(headerRes).tag, "Ok");
	assert.equal(
		string(
			r.references_for(
				headerIndex,
				input("sensor_msgs/msg/Image"),
				input('string COLOR="#ff0000" # comment\nstd_msgs/Header header\n'),
			),
		),
		"std_msgs/msg/Header\nstring frame_id\n",
	);
	const humble = r.schema_index();
	for (const [path, name, body] of [
		["", "pkg/action/Go_Goal", "pkg/Item item\n"],
		["share/pkg/msg/Item.msg", "pkg/msg/Item", "uint32 id\n"],
		["share/pkg/srv/Foo.srv", "pkg/srv/Foo", "pkg/Item item\n---\nbool ok\n"],
		["share/pkg/srv/Foo_Request.msg", "pkg/srv/Foo_Request", "pkg/Item item\n"],
		["share/pkg/srv/Foo_Response.msg", "pkg/srv/Foo_Response", "bool ok\n"],
	]) {
		const res = r.index_source(humble, input(path), input(name), input(body));
		assert.equal(api.types.Result_unit_ros_catalog_schema_SourceError.split(res).tag, "Ok", name);
	}
	assert.equal(
		string(r.file_references(humble, input("share/pkg/srv/Foo_Request.msg"), input("pkg/srv/Foo_Request"))),
		"pkg/msg/Item\nuint32 id\n",
	);
	assert.equal(string(r.file_references(humble, input(""), input("pkg/action/Go_Goal"))), "pkg/msg/Item\nuint32 id\n");
	assert.equal(string(r.dds_type_name(input("std_msgs/msg/String"))), "std_msgs::msg::dds_::String_");
	assert.equal(string(r.ros_topic_name(input("rt/cmd_vel"))), "/cmd_vel");
	const guid = Uint8Array.from({ length: 16 }, (_, i) => i);
	const id = option("Array_u8_24", r.sample_identity(input(guid), 0x0102030405060708n));
	assert.deepEqual(id, Uint8Array.of(...guid, 4, 3, 2, 1, 8, 7, 6, 5));
	assert.equal(r.matches_reply(input(id), input(id)), true);
	assert.equal(r.matches_reply(input(id), input(id.subarray(0, 23))), false);
	const wire = bytes(r.encapsulate(input(stop.subarray(16)), input(guid)));
	assert.deepEqual(wire, Uint8Array.of(...stop.subarray(16, 20), ...guid, ...stop.subarray(20)));
	assert.deepEqual(option("Array_u8_16", r.request_header(input(wire))), guid);
	assert.deepEqual(bytes(r.strip_header(input(wire), input(guid))), new Uint8Array(stop.subarray(16)));
	for (let i = 0; i < 20; i++)
		assert.equal(option("Array_u8_16", r.request_header(input(wire.subarray(0, i)))), undefined);
});
api.arena(() => {
	const twist = lines("ros_cdr/jazzy/official/captures.jsonl")
		.map((line) => JSON.parse(line))
		.find((value) => value.type === "geometry_msgs/msg/Twist");
	const cdr = Buffer.from(twist.hex, "hex");
	const frame = Uint8Array.of(...stop.subarray(0, 16), ...cdr);
	assert.deepEqual(bytes(r.encode_motion(0x0102030405060708n, 0x090a0b0c0d0e0f10n, input(cdr))), frame);
	const parsed = r.CmdVelFrame.split(option("ros_catalog_motion_CmdVelFrame", r.decode_motion(input(frame)))).fields;
	assert.equal(parsed.grant_id, 0x090a0b0c0d0e0f10n);
	assert.deepEqual(api.copyBytes(parsed.cdr), new Uint8Array(cdr));
});
for (const extra of [0, 1])
	api.arena(() => {
		const doc = JSON.parse(compact);
		const valid = extra === 0;
		assert.equal(
			r.decode_catalog(input(JSON.stringify({ ...doc, qos_profiles: Array(4096 + extra).fill("q") }))),
			valid,
		);
		assert.equal(
			r.decode_catalog(input(compact.toString().replace("/chatter", "é".repeat(2048) + "a".repeat(extra)))),
			valid,
		);
		const def = doc.types[0].definition;
		def.referenced_type_descriptions = [
			{ type_name: "p/msg/B", fields: Array(512 + extra).fill(def.type_description.fields[0]) },
		];
		assert.equal(r.decode_catalog(input(JSON.stringify(doc))), valid);
		const text = `${leases[0].slice(0, -1)},"future":${"[".repeat(126 + extra)}0${"]".repeat(126 + extra)}}`;
		assert.equal(lease(text) !== undefined, valid);
	});
api.arena(() => {
	const index = r.schema_index();
	const name = (i) => `N${String(i).padStart(3, "0")}`;
	for (let i = 0; i <= 512; i++) {
		const body = i === 512 ? "bool flag" : `${name(i + 1)} child`;
		const result = r.index_source(index, input(""), input(`p/msg/${name(i)}`), input(body));
		assert.equal(api.types.Result_unit_ros_catalog_schema_SourceError.split(result).tag, "Ok");
	}
	assert.equal(string(r.references_for(index, input("p/msg/Root"), input("N001 root"))).split("\n===\n").length, 512);
	assert.equal(option("String", r.references_for(index, input("p/msg/Root"), input("N000 root"))), undefined);
});
api.arena(() => {
	const noneU64 = () => api.types.Option_u64.make("None", {});
	const someU64 = (n) => api.types.Option_u64.make("Some", { _0: n });
	const someU8 = (n) => api.types.Option_u8.make("Some", { _0: n });
	const unwrapApply = (res) => {
		const split = api.types.Result_ros_bridge_lease_LeaseResult_ros_catalog_motion_AdmissionError.split(res);
		assert.equal(split.tag, "Ok");
		return api.ros_bridge.LeaseResult.split(split.fields._0).fields;
	};
	const state = r.initial(5000n);
	const stopped = unwrapApply(
		r.apply(
			state,
			r.CommandKind.make("Estop", {}),
			input("admin"),
			7,
			someU8(7),
			true,
			noneU64(),
			noneU64(),
			input(new Uint8Array()),
			10n,
		),
	);
	assert.equal(stopped.accepted, true);
	const stoppedEpoch = api.ros_bridge.Lease.split(api.duplicate(stopped.state)).fields.lease_epoch;
	for (const epoch of [noneU64(), someU64(0n)]) {
		const refused = unwrapApply(
			r.apply(
				api.duplicate(stopped.state),
				r.CommandKind.make("ClearEstop", {}),
				input("admin"),
				7,
				someU8(7),
				true,
				epoch,
				noneU64(),
				input(new Uint8Array()),
				11n,
			),
		);
		assert.equal(refused.accepted, false);
		assert.equal(refused.state_changed, false);
		assert.equal(refused.emit_zero_twist, false);
	}
	const cleared = unwrapApply(
		r.apply(
			stopped.state,
			r.CommandKind.make("ClearEstop", {}),
			input("admin"),
			7,
			someU8(7),
			true,
			someU64(stoppedEpoch),
			noneU64(),
			input(new Uint8Array()),
			11n,
		),
	);
	assert.equal(cleared.accepted, true);
	assert.equal(cleared.state_changed, true);
	assert.equal(api.ros_bridge.Lease.split(cleared.state).fields.estop, false);

	const held = unwrapApply(
		r.apply(
			r.initial(5000n),
			r.CommandKind.make("Claim", {}),
			input("driver"),
			5,
			someU8(7),
			true,
			someU64(0n),
			someU64(11n),
			input(new Uint8Array()),
			10n,
		),
	);
	assert.equal(held.accepted, true);
	const heldEpoch = api.ros_bridge.Lease.split(api.duplicate(held.state)).fields.lease_epoch;
	for (const otherRank of [3, 7]) {
		for (const kind of ["Heartbeat", "Release"]) {
			const refused = unwrapApply(
				r.apply(
					api.duplicate(held.state),
					r.CommandKind.make(kind, {}),
					input("driver"),
					otherRank,
					someU8(7),
					true,
					someU64(heldEpoch),
					someU64(11n),
					input(new Uint8Array()),
					20n,
				),
			);
			assert.equal(refused.accepted, false);
			assert.equal(refused.state_changed, false);
			assert.equal(refused.emit_zero_twist, false);
		}
	}
	const renewed = unwrapApply(
		r.apply(
			api.duplicate(held.state),
			r.CommandKind.make("Heartbeat", {}),
			input("driver"),
			5,
			someU8(7),
			true,
			someU64(heldEpoch),
			someU64(11n),
			input(new Uint8Array()),
			20n,
		),
	);
	assert.equal(renewed.accepted, true);
	const released = unwrapApply(
		r.apply(
			renewed.state,
			r.CommandKind.make("Release", {}),
			input("driver"),
			5,
			someU8(7),
			true,
			someU64(heldEpoch),
			someU64(11n),
			input(new Uint8Array()),
			25n,
		),
	);
	assert.equal(released.accepted, true);
	assert.equal(released.emit_zero_twist, true);
});
