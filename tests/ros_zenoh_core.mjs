import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { load } from "../.tmp/crates/ros_zenoh_core/wasm32/index.mjs";

const api = await load();
const r = api.ros_zenoh_core;
const input = (s) => api.copy(new TextEncoder().encode(s));
const rx = readFileSync(new URL("fixtures/zenoh/rust-rx.bin", import.meta.url));
const pub = rx.toString("ascii", 1508, 1702);
const hash = "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18";
const result = (type, value) => api.types[`Result_${type}_ros_zenoh_core_qos_Error`].split(value);
function ok(type, value) {
	const decoded = result(type, value);
	assert.equal(decoded.tag, "Ok");
	return decoded.fields._0;
}
const parse = (s) => ok("ros_zenoh_core_keys_Token", r.parse_token(input(s)));
const gid = (s) => api.types.Option_Array_u8_16.split(r.gid(input(s))).fields._0;
api.arena(() => {
	const bytes = new Uint8Array(rx.subarray(4708, 4741));
	const attachment = (b) =>
		api.types.Option_ros_zenoh_core_attachment_Attachment.split(r.decode_attachment(api.copy(b)));
	const a = r.Attachment.split(attachment(bytes).fields._0).fields;
	assert.equal(a.sequence, 1n);
	assert.equal(a.timestamp_ns, 1798844528164156541n);
	assert.deepEqual(a.gid, gid(pub));
	assert.equal(r.matches_reply(attachment(bytes).fields._0, attachment(bytes).fields._0, 4n), true);
	assert.equal(r.matches_reply(attachment(bytes).fields._0, attachment(bytes).fields._0, 4194305n), false);
	assert.deepEqual(r.encode_attachment(attachment(bytes).fields._0), bytes);
	for (let i = 0; i < 33; i++) assert.equal(attachment(bytes.slice(0, i)).tag, "None");
	bytes[16] = 255;
	assert.equal(attachment(bytes).tag, "None");
	for (const s of [pub, pub.replace("/MP/", "/MS/"), "@ros2_lv/0/8b20917502ee955ac4476e0266340d5c/0/0/NN/%/%/talker"]) {
		assert.equal(api.copyText(ok("String", r.format_token(parse(s)))), s);
	}
	const key = ok("String", r.topic_key(78, input("/robot/chat"), input("std_msgs/msg/String"), input(hash)));
	assert.equal(api.copyText(key), `78/robot/chat/std_msgs::msg::dds_::String_/${hash}`);
	for (const profile of ["::,10", "::,+010:::", "::,10:,:,:,,::"]) {
		const s = pub.replace("::,10:,:,:,,", profile).replace("df668c", "DF668C");
		assert.equal(result("ros_zenoh_core_keys_Token", r.parse_token(input(s))).tag, "Err");
		const endpoint = ok("ros_zenoh_core_keys_Token", r.parse_endpoint(input(s)));
		assert.equal(api.copyText(ok("String", r.format_token(endpoint))), pub);
	}
	for (const s of [
		pub.replace("MP", "XX"),
		pub.replace(hash, "RIHS01_bad"),
		pub.replace("%chat", "%bad-name"),
		`${pub}/extra`,
		pub.replace("::,10", "9:8:,10"),
	]) {
		assert.equal(result("ros_zenoh_core_keys_Token", r.parse_token(input(s))).tag, "Err");
		assert.equal(result("ros_zenoh_core_keys_Token", r.parse_endpoint(input(s))).tag, "Err");
	}
	for (const rel of ["", "2"])
		for (const dur of ["", "1"])
			for (const depth of ["1", "7", "", "256"]) {
				const s = `${rel}:${dur}:,${depth}:,:,:,,`;
				const q = api.types.Option_ros_zenoh_core_qos_Qos.split(r.parse_qos(input(s)));
				assert.equal(api.copyText(ok("String", r.format_qos(q.fields._0))), s);
			}
	const g = r.discovery();
	const ms = pub.replace("/MP/", "/MS/");
	const observe = (s, put) =>
		ok(
			"unit",
			r.observe(
				g,
				input(s),
				1,
				input(`78/robot/chat/std_msgs::msg::dds_::String_/${hash}`),
				input("custom_bridge"),
				put,
			),
		);
	observe(pub, true);
	const dataKey = input(`78/robot/chat/std_msgs::msg::dds_::String_/${hash}`);
	assert.equal(result("unit", r.observe(g, input(pub), 2, dataKey, input("custom_bridge"), true)).tag, "Err");
	assert.equal(r.writer(g, gid(pub), 1, 14n), true);
	assert.equal(r.writer(g, gid(pub), 1, 67108865n), false);
	observe(ms, true);
	observe(ms, true);
	assert.equal(r.Match.split(r.reader(g, 1, true)).fields.writable, true);
	assert.equal(r.Match.split(r.reader(g, 1, false)).fields.writable, false);
	observe(ms, false);
	assert.equal(r.Match.split(r.reader(g, 1, true)).fields.writable, false);
	const client = pub.replace("/MP/", "/SC/");
	observe(client, true);
	const zid = "5c095e59d812be7f870b535676d4118e";
	const bridge = client.replace("/SC/", "/SS/").replace("zenoh_robot", "custom_bridge");
	observe(bridge.replace(zid, "2"), true);
	observe(bridge.replace(zid, "3"), true);
	const route = (local) =>
		r.Route.split(
			r.route(g, gid(client), 1, api.types.Option_ros_zenoh_core_keys_Rank.split(r.rank(input(local))).fields._0),
		).tag;
	assert.equal(route("2"), "Primary");
	assert.equal(route("3"), "Reject");
	observe(bridge.replace(zid, "2"), false);
	assert.equal(route("3"), "Primary");
	observe(client.replace("/SC/", "/SS/"), true);
	assert.equal(route("3"), "Reject");
});
for (const [name, ty, hash] of [
	[
		"%sum",
		"example_interfaces::srv::dds_::AddTwoInts_",
		"RIHS01_e118de6bf5eeb66a2491b5bda11202e7b68f198d6f67922cf30364858239c81a",
	],
	[
		"%fib%_action%send_goal",
		"example_interfaces::action::dds_::Fibonacci_SendGoal_",
		"RIHS01_d1a57fb2a4afe8c21e34fb10db206f16ce6729b28531141472df92277c55b557",
	],
])
	api.arena(() => {
		for (const kind of ["SS", "SC"]) {
			const s = `@ros2_lv/0/f9980ee0495eaafb3e38f0d19e2eae12/0/10/${kind}/%/%/server/${name}/${ty}/${hash}/::,10:,:,:,,`;
			assert.equal(api.copyText(ok("String", r.format_token(parse(s)))), s);
			const key = `0${name.replaceAll("%", "/")}/${ty}/${hash}`;
			const g = r.discovery();
			assert.equal(
				result("unit", r.observe(g, input(s), 5, input(key.slice(0, -1)), input("custom_bridge"), true)).tag,
				"Err",
			);
			ok("unit", r.observe(g, input(s), 5, input(key), input("custom_bridge"), true));
		}
	});
api.arena(() => {
	const g = r.Discovery.make({
		endpoints: api.types.Vec_ros_zenoh_core_discovery_Endpoint.make([]),
		bytes: 1048576n,
		overflow: false,
	});
	const key = input(`78/robot/chat/std_msgs::msg::dds_::String_/${hash}`);
	assert.equal(result("unit", r.observe(g, input(pub), 1, key, input("custom_bridge"), true)).tag, "Err");
	assert.equal(r.Discovery.split(g).fields.overflow, true);
});
