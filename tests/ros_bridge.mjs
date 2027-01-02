import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { load } from "../.tmp/crates/ros_bridge/wasm32/index.mjs";

const api = await load();
api.arena(() => {
	const r = api.ros_bridge;
	const check = r.check_path(api.copy(new TextEncoder().encode("bot/ros")));
	const checked = r.PathCheck.split(check);
	assert.equal(checked.fields.valid, true);
	assert.equal(checked.fields.segments, 2n);
	const escapedTopic = r.escape_topic(api.copy(new TextEncoder().encode("/camera/image")));
	assert.equal(api.copyText(escapedTopic), "%2Fcamera%2Fimage");
	assert.equal(api.copyText(r.unescape_topic(api.copy(new TextEncoder().encode("%2Fcamera")))), "/camera");
	assert.equal(
		api.copyText(
			r.unranked_command_path(api.copy(new TextEncoder().encode("")), api.copy(new TextEncoder().encode("rank-255"))),
		),
		"",
	);
	assert.equal(
		api.copyText(r.track_path(api.copy(new TextEncoder().encode("")), api.copy(new TextEncoder().encode("/scan")))),
		"ros/t/%2Fscan",
	);
	assert.equal(
		api.copyText(r.camera_path(api.copy(new TextEncoder().encode("")), api.copy(new TextEncoder().encode("front")))),
		"cam/front.hang",
	);
	assert.equal(
		api.copyText(
			r.command_path(api.copy(new TextEncoder().encode("")), 7, api.copy(new TextEncoder().encode("operator"))),
		),
		".ros/cmd/rank-7/operator",
	);
	assert.equal(
		r.CommandPath.split(r.parse_command_path(api.copy(new TextEncoder().encode("rank-7/operator")))).fields.rank,
		7,
	);
	const reliability = r.Reliability.make("Reliable", {});
	const durability = r.Durability.make("Volatile", {});
	const cls = r.TopicClass.make("Lease", {});
	const qos = r.policy(reliability, durability, cls, 1n, 10n);
	const qosFields = r.TrackPolicy.split(api.duplicate(qos)).fields;
	assert.equal(qosFields.priority, 127);
	assert.equal(r.TrackKind.split(qosFields.kind).tag, "LatchedSnapshot");
	const override = r.PolicyOverride.make({
		allowed: true,
		max_age_ms: api.types.Option_u64.make("None", {}),
		max_rate_hz: api.types.Option_u64.make("None", {}),
		priority: api.types.Option_u8.make("Some", { _0: 1 }),
		transport: r.TransportOverride.make("Datagram", {}),
	});
	const overridden = r.TrackPolicy.split(r.policy_with_override(qos, override)).fields;
	assert.equal(overridden.priority, 127);
	assert.equal(overridden.reliable, true);
	assert.equal(overridden.latched, true);
	const staticTf = r.policy(
		r.Reliability.make("Reliable", {}),
		r.Durability.make("TransientLocal", {}),
		r.TopicClass.make("Transform", {}),
		1n,
		10n,
	);
	assert.equal(r.TrackPolicy.split(api.duplicate(staticTf)).fields.latched, true);
	const highPriority = r.TrackPolicy.split(
		r.policy_with_override(
			staticTf,
			r.PolicyOverride.make({
				allowed: true,
				max_age_ms: api.types.Option_u64.make("Some", { _0: 10n }),
				max_rate_hz: api.types.Option_u64.make("Some", { _0: 20n }),
				priority: api.types.Option_u8.make("Some", { _0: 200 }),
				transport: r.TransportOverride.make("Inherit", {}),
			}),
		),
	).fields;
	assert.equal(highPriority.priority, 126);
	assert.equal(highPriority.max_rate_hz, 0n);
	const reliableOther = r.policy(
		r.Reliability.make("Reliable", {}),
		r.Durability.make("Volatile", {}),
		r.TopicClass.make("Other", {}),
		1n,
		0n,
	);
	const reliableOtherOverride = r.TrackPolicy.split(
		r.policy_with_override(
			reliableOther,
			r.PolicyOverride.make({
				allowed: true,
				max_age_ms: api.types.Option_u64.make("Some", { _0: 10n }),
				max_rate_hz: api.types.Option_u64.make("Some", { _0: 20n }),
				priority: api.types.Option_u8.make("None", {}),
				transport: r.TransportOverride.make("Inherit", {}),
			}),
		),
	).fields;
	assert.equal(reliableOtherOverride.max_rate_hz, 20n);
	assert.equal(reliableOtherOverride.max_age_ms, 10n);
	const added = r.snapshot_add(
		r.SnapshotBounds.make({ writers: 1n, frames: 1n, bytes: 10n }),
		2n,
		20n,
		2n,
		2n,
		4n,
		100n,
	);
	assert.equal(r.SnapshotResult.split(added).fields.accepted, true);
	const removed = r.SnapshotBounds.split(
		r.snapshot_remove(r.SnapshotBounds.make({ writers: 2n, frames: 3n, bytes: 30n }), 1n, 10n),
	).fields;
	assert.equal(removed.writers, 1n);
	assert.equal(removed.frames, 2n);
	assert.equal(removed.bytes, 20n);

	const none = () => api.types.Option_u64.make("None", {});
	const expiredBase = r.claim(r.empty_lease(100n), 7n, 5, 5, api.types.Option_u64.make("Some", { _0: 0n }), none(), 0n);
	const expiredClaim = r.LeaseResult.split(
		r.claim(
			r.LeaseResult.split(expiredBase).fields.state,
			8n,
			9,
			9,
			api.types.Option_u64.make("Some", { _0: 1n }),
			none(),
			101n,
		),
	).fields;
	assert.equal(expiredClaim.accepted, false);
	assert.equal(expiredClaim.state_changed, true);
	assert.equal(r.Lease.split(expiredClaim.state).fields.estop, true);
	const lease = r.empty_lease(100n);
	let result = r.claim(lease, 7n, 5, 9, api.types.Option_u64.make("Some", { _0: 0n }), none(), 10n);
	const state = r.LeaseResult.split(result).fields.state;
	result = r.timeout(state, 121n);
	const stopped = r.LeaseResult.split(result).fields;
	assert.equal(stopped.accepted, true);
	assert.equal(stopped.emit_zero_twist, true);
	assert.equal(r.Lease.split(stopped.state).fields.estop, true);
	const supervisorBase = r.claim(
		r.empty_lease(100n),
		7n,
		5,
		5,
		api.types.Option_u64.make("Some", { _0: 0n }),
		none(),
		10n,
	);
	const supervisorState = r.LeaseResult.split(supervisorBase).fields.state;
	const supervisor = r.estop(supervisorState, 99n, 10, 20n);
	const supervisorFields = r.LeaseResult.split(supervisor).fields;
	assert.equal(supervisorFields.emit_zero_twist, true);
	const supervisorStopped = supervisorFields.state;
	const supervisorEpoch = r.Lease.split(api.duplicate(supervisorStopped)).fields.lease_epoch;
	for (const epoch of [none(), api.types.Option_u64.make("Some", { _0: supervisorEpoch - 1n })]) {
		const refused = r.LeaseResult.split(r.clear_estop(api.duplicate(supervisorStopped), 99n, 10, epoch, 21n)).fields;
		assert.equal(refused.accepted, false);
		assert.equal(refused.state_changed, false);
		assert.equal(refused.emit_zero_twist, false);
		assert.deepEqual(r.Lease.split(refused.state).fields, r.Lease.split(api.duplicate(supervisorStopped)).fields);
	}
	const cleared = r.clear_estop(
		supervisorStopped,
		99n,
		10,
		api.types.Option_u64.make("Some", { _0: supervisorEpoch }),
		21n,
	);
	const clearedFields = r.LeaseResult.split(cleared).fields;
	assert.equal(clearedFields.accepted, true);
	const clearedState = clearedFields.state;
	const clearedInfo = r.Lease.split(clearedState);
	assert.equal(clearedInfo.fields.owner, 0n);
	assert.equal(clearedInfo.fields.estop_rank, 0);

	const rotateLeft = (value, bits) => BigInt.asUintN(64, (value << BigInt(bits)) | (value >> BigInt(64 - bits)));
	const foldDigest = (digest, fields, admitted) => {
		const info = r.Lease.split(api.duplicate(fields.state)).fields;
		let value = BigInt.asUintN(
			64,
			digest * 6364136223846793005n + BigInt(fields.accepted ? 1 : 0) + BigInt(fields.emit_zero_twist ? 2 : 0),
		);
		value ^= info.lease_epoch;
		value = rotateLeft(value, 11);
		value ^= info.owner;
		value = BigInt.asUintN(64, value + BigInt(info.owner_rank) * 256n);
		value = BigInt.asUintN(64, value + BigInt(info.verified_owner_rank) * 65536n);
		value = BigInt.asUintN(64, value + BigInt(info.estop_rank) * 16777216n);
		value = BigInt.asUintN(64, value + BigInt(info.estop ? 1 : 0) * 1099511627776n);
		return BigInt.asUintN(64, value ^ (admitted ? 1n << 41n : 0n));
	};

	let sequenceState = r.empty_lease(17n);
	let digest = 0x0123456789abcdefn;
	let sequenceResult = r.claim(
		api.duplicate(sequenceState),
		1n,
		5,
		5,
		api.types.Option_u64.make("Some", { _0: 0n }),
		none(),
		0n,
	);
	let sequenceFields = r.LeaseResult.split(sequenceResult).fields;
	let sequenceInfo = r.Lease.split(api.duplicate(sequenceFields.state)).fields;
	digest = foldDigest(
		digest,
		sequenceFields,
		r.admit_cmd_at(api.duplicate(sequenceFields.state), 1n, sequenceInfo.owner_rank, sequenceInfo.lease_epoch, 0n),
	);
	sequenceState = sequenceFields.state;
	sequenceResult = r.heartbeat(api.duplicate(sequenceState), 1n, none(), none(), 1n);
	sequenceFields = r.LeaseResult.split(sequenceResult).fields;
	sequenceInfo = r.Lease.split(api.duplicate(sequenceFields.state)).fields;
	digest = foldDigest(
		digest,
		sequenceFields,
		r.admit_cmd_at(api.duplicate(sequenceFields.state), 1n, sequenceInfo.owner_rank, sequenceInfo.lease_epoch, 1n),
	);
	sequenceState = sequenceFields.state;
	sequenceResult = r.disconnect(api.duplicate(sequenceState), 1n, 2n);
	sequenceFields = r.LeaseResult.split(sequenceResult).fields;
	sequenceInfo = r.Lease.split(api.duplicate(sequenceFields.state)).fields;
	digest = foldDigest(
		digest,
		sequenceFields,
		r.admit_cmd_at(api.duplicate(sequenceFields.state), 1n, sequenceInfo.owner_rank, sequenceInfo.lease_epoch, 2n),
	);
	sequenceState = sequenceFields.state;

	let seed = 0x123456789abcdef0n;
	for (let now = 3n; now < 131n; now += 1n) {
		seed = BigInt.asUintN(64, seed * 6364136223846793005n + 1n);
		const operator = Number(((seed >> 32n) % 4n) + 1n);
		const rank = Number((seed >> 8n) & 0xffn);
		const current = api.duplicate(sequenceState);
		switch (Number((seed >> 16n) % 6n)) {
			case 0:
				sequenceResult = r.claim(
					current,
					BigInt(operator),
					rank,
					rank,
					api.types.Option_u64.make("Some", { _0: r.Lease.split(api.duplicate(sequenceState)).fields.lease_epoch }),
					none(),
					now,
				);
				break;
			case 1:
				sequenceResult = r.heartbeat(current, BigInt(operator), none(), none(), now);
				break;
			case 2:
				sequenceResult = r.estop(current, BigInt(operator), rank, now);
				break;
			case 3:
				sequenceResult = r.timeout(current, now);
				break;
			case 4: {
				const currentInfo = r.Lease.split(api.duplicate(sequenceState)).fields;
				sequenceResult = currentInfo.estop
					? r.clear_estop(
							current,
							BigInt(operator),
							currentInfo.estop_rank,
							api.types.Option_u64.make("Some", { _0: currentInfo.lease_epoch }),
							now,
						)
					: r.release(current, BigInt(operator), none(), none(), now);
				break;
			}
			default:
				sequenceResult = r.disconnect(current, BigInt(operator), now);
		}
		sequenceFields = r.LeaseResult.split(sequenceResult).fields;
		sequenceInfo = r.Lease.split(api.duplicate(sequenceFields.state)).fields;
		const admitted = r.admit_cmd_at(
			api.duplicate(sequenceFields.state),
			BigInt(operator),
			sequenceInfo.owner_rank,
			sequenceInfo.lease_epoch,
			now,
		);
		digest = foldDigest(digest, sequenceFields, admitted);
		if (sequenceFields.accepted || sequenceFields.state_changed) sequenceState = sequenceFields.state;
		if (sequenceInfo.estop) assert.equal(admitted, false);
	}
	assert.equal(digest, 0x989bb723d4a16818n);
});

// Mirrors the hardening cases of ros_bridge.rs at the wasm32 boundary.
api.arena(() => {
	const r = api.ros_bridge;
	const encoder = new TextEncoder();
	const bytes = (value) => api.copy(typeof value === "string" ? encoder.encode(value) : Uint8Array.from(value));
	const some = (value) => api.types.Option_u64.make("Some", { _0: value });
	const none = () => api.types.Option_u64.make("None", {});
	const pathCheck = (value) => {
		const fields = r.PathCheck.split(r.check_path(bytes(value))).fields;
		return { valid: fields.valid, error: r.PathError.split(fields.error).tag };
	};

	const builders = [
		(prefix) => r.broadcast_path(prefix),
		(prefix) => r.track_path(prefix, bytes("/scan")),
		(prefix) => r.service_path(prefix, bytes("/srv")),
		(prefix) => r.action_path(prefix, bytes("/do")),
		(prefix) => r.publish_path(prefix, bytes("/out")),
		(prefix) => r.camera_path(prefix, bytes("front")),
		(prefix) => r.command_path(prefix, 7, bytes("operator")),
		(prefix) => r.unranked_command_path(prefix, bytes("operator")),
	];
	const hostile = [
		"fleet/%2e%2e/other",
		"fleet/%2E%2E/other",
		"fleet/%2e/bot",
		"fleet/a%2fb",
		"fleet/a%2Fb",
		"fleet/a%5cb",
		"fleet/a%5Cb",
		"fleet/%00/bot",
		"fleet/%1f/bot",
		"fleet/%7f/bot",
		"fleet/\u007f/bot",
		"fleet/%ff/bot",
		"fleet/%C0%AF/bot",
		"fleet/%ED%A0%80/bot",
		"fleet/%2",
		"fleet/../bot",
		[0x66, 0xff],
		[0xc3, 0x25, 0x41, 0x39],
	];
	for (const build of builders) {
		for (const prefix of hostile) assert.equal(api.copyText(build(bytes(prefix))), "", String(prefix));
		for (const prefix of ["fleet/bot-42", "caf%C3%A9/bot", "café"]) {
			assert.ok(api.copyText(build(bytes(prefix))).startsWith(prefix));
		}
	}
	assert.equal(api.copyText(r.service_path(bytes(""), bytes("/a/b"))), ".ros/srv/%2Fa%2Fb");
	assert.equal(api.copyText(r.action_path(bytes(""), bytes("/a/b"))), ".ros/act/%2Fa%2Fb");
	assert.equal(api.copyText(r.publish_path(bytes(""), bytes("/a/b"))), ".ros/pub/%2Fa%2Fb");
	assert.equal(pathCheck("a%2Fb").valid, true);
	assert.equal(pathCheck("a".repeat(4096)).valid, true);
	assert.equal(pathCheck("a".repeat(4097)).error, "TooLong");
	assert.deepEqual(pathCheck("a%00b"), { valid: false, error: "ControlChar" });
	assert.deepEqual(pathCheck("a\u007f"), { valid: false, error: "ControlChar" });
	assert.deepEqual(pathCheck("a%FF"), { valid: false, error: "InvalidEscape" });
	assert.equal(api.copyText(r.escape_topic(bytes("/a\u007f"))), "");
	assert.equal(api.copyText(r.unescape_topic(bytes("a%7F"))), "");

	assert.equal(r.prefix_matches(bytes("/cmd_vel"), bytes("")), false);
	assert.equal(r.prefix_matches(bytes("/scan/raw"), bytes("/scan")), true);

	const transported = (transport) => {
		const base = r.policy(
			r.Reliability.make("BestEffort", {}),
			r.Durability.make("Volatile", {}),
			r.TopicClass.make("Sensor", {}),
			5000n,
			1n,
		);
		const override = r.PolicyOverride.make({
			allowed: true,
			max_age_ms: none(),
			max_rate_hz: none(),
			priority: api.types.Option_u8.make("None", {}),
			transport: r.TransportOverride.make(transport, {}),
		});
		const fields = r.TrackPolicy.split(r.policy_with_override(base, override)).fields;
		return [r.TrackKind.split(fields.kind).tag, fields.reliable];
	};
	assert.deepEqual(transported("Inherit"), ["Descending", false]);
	assert.deepEqual(transported("Datagram"), ["Datagram", false]);
	assert.deepEqual(transported("Reliable"), ["Ascending", true]);

	const replaced = (writers, oldFrames, oldBytes, maxWriters) => {
		const snapshot = r.SnapshotBounds.make({ writers, frames: 5n, bytes: 50n });
		return r.SnapshotResult.split(
			r.snapshot_replace(snapshot, oldFrames, oldBytes, 1n, 10n, 0n, maxWriters, 100n, 1000n),
		).fields.accepted;
	};
	assert.equal(replaced(2n, 5n, 50n, 2n), true);
	assert.equal(replaced(0n, 0n, 0n, 2n), false);
	assert.equal(replaced(2n, 6n, 50n, 2n), false);
	assert.equal(replaced(2n, 5n, 51n, 2n), false);
	assert.equal(replaced(2n, 5n, 50n, 1n), false);

	const max = (1n << 64n) - 1n;
	const held = () => r.LeaseResult.split(r.claim(r.empty_lease(10n), 7n, 5, 5, some(0n), some(max), 1n)).fields.state;
	const snapshot = r.Lease.split(held()).fields;
	assert.equal(snapshot.grant_id, max);
	assert.equal(r.admit_cmd_at(held(), 7n, 3, 1n, 2n), false);
	assert.equal(r.admit_cmd_at(held(), 7n, 5, 1n, 2n), true);
	const noChange = (result, expected) => {
		const fields = r.LeaseResult.split(result).fields;
		assert.equal(fields.accepted, false);
		assert.equal(fields.state_changed, false);
		assert.equal(fields.emit_zero_twist, false);
		assert.deepEqual({ ...r.Lease.split(fields.state).fields }, { ...expected });
	};
	noChange(r.claim(held(), 7n, 5, 5, none(), some(0n), 12n), snapshot);
	for (const grant of [none, () => some(0n), () => some(1n)]) {
		noChange(r.heartbeat(held(), 7n, some(1n), grant(), 2n), snapshot);
		noChange(r.release(held(), 7n, none(), grant(), 12n), snapshot);
	}
	noChange(r.release(held(), 7n, some(0n), some(max), 12n), snapshot);
	const exhausted = { ...snapshot, lease_epoch: max };
	noChange(r.release(r.Lease.make(exhausted), 7n, some(max), some(max), 2n), exhausted);
	const released = r.LeaseResult.split(r.release(held(), 7n, none(), some(max), 2n)).fields;
	assert.equal(released.accepted, true);
	assert.equal(released.emit_zero_twist, true);
	const free = r.Lease.split(released.state).fields;
	assert.equal(free.owner, 0n);
	assert.equal(free.grant_id, 0n);
	assert.equal(free.lease_epoch, 2n);
	noChange(r.release(r.Lease.make(free), 7n, none(), some(max), 3n), free);

	const claimed = () => r.LeaseResult.split(r.claim(r.empty_lease(100n), 7n, 5, 5, none(), none(), 1050n)).fields.state;
	for (const result of [
		r.heartbeat(claimed(), 7n, none(), none(), 1049n),
		r.claim(claimed(), 8n, 9, 9, some(1n), none(), 1049n),
		r.timeout(claimed(), 0n),
	]) {
		const fields = r.LeaseResult.split(result).fields;
		assert.equal(fields.accepted, false);
		assert.equal(fields.state_changed, false);
		assert.equal(r.Lease.split(fields.state).fields.last_heartbeat, 1050n);
	}
	assert.equal(r.admit_cmd_at(claimed(), 7n, 5, 1n, 1049n), false);
	assert.equal(r.admit_cmd_at(claimed(), 7n, 5, 1n, 1050n), true);
	for (const [result, estop] of [
		[r.disconnect(claimed(), 7n, 0n), true],
		[r.estop(claimed(), 9n, 9, 0n), true],
		[r.release(claimed(), 7n, none(), none(), 0n), false],
	]) {
		const fields = r.LeaseResult.split(result).fields;
		assert.equal(fields.accepted, true);
		assert.equal(fields.emit_zero_twist, true);
		const state = r.Lease.split(fields.state).fields;
		assert.equal(state.owner, 0n);
		assert.equal(state.estop, estop);
		assert.equal(state.last_heartbeat, 1050n);
	}
});

const encoder = new TextEncoder();
function lend(value) {
	const bytes = typeof value === "string" ? encoder.encode(value) : value;
	const region = api.reserve(bytes.length);
	region.write(bytes);
	return region;
}
const r = api.ros_bridge;
api.arena(() => {
	assert.equal(r.operator_key(lend("")), 0xcbf29ce484222325n);
	assert.equal(r.operator_key(lend("foobar")), 0x85944171f73967e8n);
	assert.equal(r.operator_key(lend("robot-é")), 0x27ae41bd015e07d2n);
	assert.equal(api.copyText(r.broadcast_path(lend("a".repeat(4092)))), `${"a".repeat(4092)}/ros`);
	assert.equal(api.copyText(r.broadcast_path(lend("a".repeat(4093)))), "");
});
const fixtures = JSON.parse(readFileSync(new URL("fixtures/ros_rpc/mrpc.json", import.meta.url), "utf8"));
const read = (bytes) =>
	api.types.Result_ros_bridge_mrpc_Frame_ros_bridge_mrpc_FrameError.split(r.decode_frame(lend(bytes)));
const kinds = [
	"ServiceRequest",
	"ServiceResponse",
	"ActionGoal",
	"ActionAccepted",
	"ActionFeedback",
	"ActionResult",
	"ActionCancel",
	"TopicPublish",
	"Status",
];
for (const test of fixtures.valid) {
	api.arena(() => {
		const bytes = Buffer.from(test.hex, "hex");
		const result = read(bytes);
		assert.equal(result.tag, "Ok", test.name);
		const { fields: f } = r.Frame.split(result.fields._0);
		assert.equal(kinds[f.kind - 1], test.kind);
		assert.equal(bytes.toString("utf8", Number(f.hash_start), Number(f.hash_end)), test.type_hash);
		assert.equal(bytes.toString("utf8", Number(f.identity_start), Number(f.identity_end)), test.identity);
		assert.equal(f.epoch, BigInt(test.epoch));
		assert.equal(bytes.toString("hex", Number(f.payload_start), Number(f.payload_end)), test.payload);
		const code = test.status?.code ?? "";
		assert.equal(r.decode_status(f.kind, f.has_status, lend(code)), true);
		const output = api.types.Result_Vec_u8_ros_bridge_mrpc_FrameError.split(
			r.encode_frame(
				f.kind,
				lend(test.type_hash),
				lend(test.identity),
				f.epoch,
				lend(Buffer.from(test.payload, "hex")),
				lend(bytes.subarray(Number(f.status_start))),
				lend(code),
			),
		);
		assert.equal(output.tag, "Ok");
		assert.equal(Buffer.from(api.copyBytes(output.fields._0)).toString("hex"), test.hex);
	});
}
// JSON shape and integer ranges are checked by the SDK and Rust host suites.
for (const test of fixtures.invalid) {
	if (["status code", "status is not JSON", "lease epoch above u64", "rank above u8"].includes(test.name)) continue;
	api.arena(() => {
		const bytes = Buffer.from(test.hex, "hex");
		const result = read(bytes);
		if (result.tag === "Err") return;
		const { fields: f } = r.Frame.split(result.fields._0);
		const code = JSON.parse(bytes.toString("utf8", Number(f.status_start)))?.code ?? "";
		assert.equal(r.decode_status(f.kind, f.has_status, lend(code)), false, test.name);
	});
}

const publishFrames = readFileSync(new URL("fixtures/ros_publish/v1.tsv", import.meta.url), "utf8");
const stamp = (1n << 55n) + 123n;
const max = (1n << 64n) - 1n;
const sample = (bytes) =>
	api.types.Result_ros_bridge_publish_wire_Sample_ros_bridge_mrpc_FrameError.split(r.decode_sample(lend(bytes)));
const record = (bytes) =>
	api.types.Result_ros_bridge_publish_wire_DecodedRecord_ros_bridge_mrpc_FrameError.split(r.decode_record(lend(bytes)));
function checkWire(encoded, hex) {
	const result = api.types.Result_Vec_u8_ros_bridge_mrpc_FrameError.split(encoded);
	assert.equal(result.tag, "Ok");
	assert.equal(Buffer.from(api.copyBytes(result.fields._0)).toString("hex"), hex);
}
for (const line of publishFrames.trimEnd().split("\n")) {
	const [kind, hex] = line.split("\t");
	const bytes = Buffer.from(hex, "hex");
	api.arena(() => {
		if (kind.startsWith("BadSample/")) return assert.equal(sample(bytes).tag, "Err", kind);
		if (kind.startsWith("BadRecord/")) return assert.equal(record(bytes).tag, "Err", kind);
		if (kind === "Sample") {
			const digest = Buffer.from("df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18", "hex");
			const payload = Buffer.from("000100000600000068656c6c6f00", "hex");
			for (let end = 0; end < bytes.length - payload.length + 4; end++)
				assert.equal(sample(bytes.subarray(0, end)).tag, "Err");
			const decoded = sample(bytes);
			assert.equal(decoded.tag, "Ok");
			const s = r.Sample.split(decoded.fields._0).fields;
			assert.deepEqual(bytes.subarray(Number(s.digest_start), Number(s.digest_start) + 32), digest);
			assert.equal(bytes.toString("utf8", Number(s.identity_start), Number(s.identity_end)), "robot-1");
			assert.deepEqual(bytes.subarray(Number(s.payload_start)), payload);
			const h = r.SampleHeader.split(api.duplicate(s.header)).fields;
			assert.equal(h.epoch, 7n);
			assert.equal(h.deadline, stamp + 5000000n);
			checkWire(r.encode_sample(lend(digest), lend("robot-1"), s.header, lend(payload)), hex);
			return;
		}
		for (let end = 0; end < bytes.length; end++) assert.equal(record(bytes.subarray(0, end)).tag, "Err", kind);
		const decoded = record(bytes);
		assert.equal(decoded.tag, "Ok");
		const d = r.DecodedRecord.split(decoded.fields._0).fields;
		assert.equal(d.stamp, stamp);
		const topic = bytes.toString("utf8", Number(d.topic_start));
		assert.equal(topic, kind === "Clock" ? "" : "/lamp");
		const item = r.Record.split(api.duplicate(d.record));
		const [tag, code] = kind.split("/");
		assert.equal(item.tag, tag);
		if (tag === "Opening") {
			assert.equal(item.fields._0, 5000000n);
			assert.equal(r.Readiness.split(item.fields._1).tag, code);
		} else if (tag === "Outcome") {
			const range = r.PublishRange.split(item.fields._0).fields;
			assert.equal(range.first, (1n << 53n) + 1n);
			assert.equal(range.last, max);
			assert.equal(r.PublishCode.split(range.code).tag, code);
		}
		checkWire(r.encode_record(stamp, d.record, lend(topic)), hex);
	});
}

api.arena(() => {
	const sender = "0123456789abcdef0123456789abcdef";
	const path = (op, id) => api.copyText(r.samples_path(lend(""), lend("/a/b"), lend(op), lend(id)));
	const suffix = `%2Fa%2Fb/x%2Fy/${sender}`;
	assert.equal(path("x/y", sender), `.ros/pub/${suffix}`);
	assert.equal(api.copyText(r.results_path(lend(""), lend("x/y"), lend(sender))), `.ros/pub/.results/x%2Fy/${sender}`);
	assert.equal(path(".op", sender), "");
	assert.equal(path("op", sender.toUpperCase()), "");
	const parse = (name) => api.types.Option_ros_bridge_paths_SenderPath.split(r.parse_sender_path(lend(name)));
	const parsed = r.SenderPath.split(parse(suffix).fields._0).fields;
	assert.equal(suffix.slice(Number(parsed.operator_start), Number(parsed.sender_start) - 1), "x%2Fy");
	assert.equal(parse(`%2Fa/%2Eop/${sender}`).tag, "None");
	assert.equal(r.estimate_clock(0n, max), (max * 999n) / 1000n);
	const deadline = (delay, rtt) =>
		api.types.Result_u64_ros_bridge_publish_DeadlineError.split(r.publish_deadline(1n, 1000n, 5000n, delay, rtt));
	assert.equal(deadline(0n, 1000n).fields._0, 6000n);
	assert.equal(deadline(10n, 1000n).fields._0, 2010n);
	assert.equal(deadline(10n, 5001n).tag, "Err");
	const range = (first, last) => r.PublishRange.make({ first, last, code: r.PublishCode.make("Written", {}) });
	const append = (n) =>
		api.types.Option_ros_bridge_publish_RangeUpdate.split(r.append_range(range(0n, 1n), range(n, 3n)));
	assert.equal(append(1n).tag, "None");
	const merged = r.RangeUpdate.split(append(2n).fields._0).fields;
	assert.equal(merged.flush, false);
	const pending = r.PublishRange.split(merged.pending).fields;
	assert.equal(pending.first, 0n);
	assert.equal(pending.last, 3n);
	const digest = new Uint8Array(32);
	const admit = (topic, type, number, end, estop = false) => {
		const result = api.types.Result_u64_ros_bridge_publish_PublishCode.split(
			r.admit_publish(
				max - 2n,
				r.PublishLease.make({ epoch: 7n, owner: 1n, estop }),
				lend("bot"),
				1n,
				lend(topic),
				lend(type),
				lend(digest),
				r.PublishPolicy.make({ publishable: true, limit: 1n }),
				api.types.Option_u64.make("Some", { _0: 0n }),
				number,
				r.SampleHeader.make({ epoch: 7n, deadline: end }),
				lend("bot"),
				lend(digest),
			),
		);
		return result.tag === "Ok" ? result.fields._0 : r.PublishCode.split(result.fields._0).tag;
	};
	assert.equal(admit("/lamp", "T", 1n, max - 1n), 1n);
	assert.equal(admit("/lamp", "T", 0n, max - 1n), "Duplicate");
	assert.equal(admit("/lamp", "T", 1n, max - 2n), "Expired");
	assert.equal(admit("/lamp", "T", 1n, max), "DeadlineTooFar");
	assert.equal(admit("/lamp", "T", 1n, max - 1n, true), "Estop");
	assert.equal(admit("/robot/cmd_vel", "T", 1n, max - 1n), "NotPublishable");
	for (const type of ["Twist", "TwistStamped"])
		assert.equal(admit("/lamp", `geometry_msgs/msg/${type}`, 1n, max - 1n), "NotPublishable");
});
console.log("ros_bridge wasm32 parity passed");
