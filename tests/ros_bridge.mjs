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
	const removal = r.SnapshotResult.split(
		r.snapshot_remove(r.SnapshotBounds.make({ writers: 2n, frames: 3n, bytes: 30n }), 1n, 10n),
	).fields;
	assert.equal(removal.accepted, true);
	const removed = r.SnapshotBounds.split(removal.snapshot).fields;
	assert.equal(removed.writers, 1n);
	assert.equal(removed.frames, 2n);
	assert.equal(removed.bytes, 20n);
	const refused = r.SnapshotResult.split(r.snapshot_remove(r.SnapshotBounds.make(removed), 1n, 21n)).fields;
	assert.equal(refused.accepted, false);
	assert.deepEqual(r.SnapshotBounds.split(refused.snapshot).fields, removed);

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
	assert.equal(r.prefix_matches(bytes("/scan"), bytes("/")), true);
	assert.equal(r.prefix_matches(bytes("/scanner"), bytes("/scan")), false);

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
api.arena(() => {
	const bytes = Buffer.from(fixtures.valid[0].hex, "hex");
	const error = (b) => r.FrameError.split(read(b).fields._0).tag;
	assert.equal(error(bytes.subarray(0, -1)), "Truncated");
	assert.equal(error(Buffer.concat([bytes, Buffer.alloc(1)])), "Invalid");
	bytes.writeUInt32BE(4194305);
	assert.equal(error(bytes), "TooLarge");
	const hash = fixtures.valid[0].type_hash;
	for (const [status, code] of [
		["{}", ""],
		["", "ABORTED"],
		["null", "ABORTED"],
	]) {
		const encoded = api.types.Result_Vec_u8_ros_bridge_mrpc_FrameError.split(
			r.encode_frame(6, lend(hash), lend("id"), 1n, lend(""), lend(status), lend(code)),
		);
		assert.equal(encoded.tag, "Err");
		assert.equal(r.FrameError.split(encoded.fields._0).tag, "Invalid");
	}
});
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
console.log("ros_bridge wasm32 parity passed");
