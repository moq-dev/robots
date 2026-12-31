import assert from "node:assert/strict";
import { load } from "../.tmp/crates/ros_bridge/wasm32/index.mjs";

const api = await load();
api.arena(() => {
	const r = api.ros_bridge;
	const check = r.check_segments(7n, 2n);
	const checked = r.PathCheck.split(check);
	assert.equal(checked.fields.valid, true);
	assert.equal(checked.fields.segments, 2n);
	const escapedTopic = r.PathCheck.split(r.escape_topic(api.copy(new TextEncoder().encode("/camera/image")))).fields;
	assert.equal(escapedTopic.valid, true);
	assert.equal(escapedTopic.segments, 1n);
	assert.equal(
		r.PathCheck.split(r.unescape_topic(api.copy(new TextEncoder().encode("%2fcamera")))).fields.valid,
		false,
	);
	assert.equal(
		r.PathCheck.split(
			r.unranked_command_path(
				api.copy(new TextEncoder().encode("fleet/bot-42")),
				api.copy(new TextEncoder().encode("rank-255")),
			),
		).fields.valid,
		false,
	);
	for (let value = 0x20; value <= 0xff; value += 1) {
		const width = r.escaped_byte_len(value);
		if (width === 1) {
			assert.equal(r.escape_byte_at(value, 0), value);
		} else {
			const decoded = r.DecodedByte.split(
				r.decode_escape(r.escape_byte_at(value, 0), r.escape_byte_at(value, 1), r.escape_byte_at(value, 2)),
			).fields;
			assert.equal(decoded.valid, true);
			assert.equal(decoded.byte, value);
		}
	}
	const track = r.PathCheck.split(
		r.track_path(api.copy(new TextEncoder().encode("fleet/bot-42")), api.copy(new TextEncoder().encode("/scan"))),
	).fields;
	const trackBytes = [];
	for (let offset = 0n; offset < track.bytes; offset += 1n) {
		trackBytes.push(
			r.path_byte_at(
				api.copy(new TextEncoder().encode("fleet/bot-42")),
				1,
				0,
				api.copy(new TextEncoder().encode("/scan")),
				offset,
			),
		);
	}
	assert.equal(new TextDecoder().decode(Uint8Array.from(trackBytes)), "fleet/bot-42/ros/t/%2Fscan");
	assert.equal(
		r.CommandPath.split(r.parse_command_path(api.copy(new TextEncoder().encode("rank-7/operator")))).fields.rank,
		7,
	);

	const demand = r.Demand.make({
		remote_subscribers: 0n,
		local_readers: 0n,
		local_attached: false,
		remote_attached: false,
		latched: false,
		ring: false,
		origin: r.DemandOrigin.make("Local", {}),
		local_pub_advertised: false,
	});
	const actions = r.demand_actions(demand, 1n, 1n);
	const fields = r.DemandActions.split(actions).fields;
	assert.equal(fields.attach_local, true);
	assert.equal(fields.subscribe_remote, false);
	const mirrored = r.Demand.make({
		remote_subscribers: 0n,
		local_readers: 0n,
		local_attached: false,
		remote_attached: false,
		latched: false,
		ring: false,
		origin: r.DemandOrigin.make("Remote", {}),
		local_pub_advertised: false,
	});
	const remoteFields = r.DemandActions.split(r.demand_actions(mirrored, 1n, 1n)).fields;
	assert.equal(remoteFields.attach_local, false);
	assert.equal(remoteFields.subscribe_remote, true);
	assert.equal(remoteFields.advertise_local_pub, true);
	const advertisedRemote = r.Demand.make({
		remote_subscribers: 0n,
		local_readers: 1n,
		local_attached: false,
		remote_attached: true,
		latched: false,
		ring: false,
		origin: r.DemandOrigin.make("Remote", {}),
		local_pub_advertised: true,
	});
	assert.equal(r.DemandActions.split(r.demand_actions(advertisedRemote, 1n, 1n)).fields.advertise_local_pub, false);
	const localAttached = r.Demand.make({
		remote_subscribers: 0n,
		local_readers: 0n,
		local_attached: true,
		remote_attached: false,
		latched: false,
		ring: false,
		origin: r.DemandOrigin.make("Local", {}),
		local_pub_advertised: false,
	});
	assert.equal(r.DemandActions.split(r.demand_actions(localAttached, 0n, 0n)).fields.detach_local, true);
	const remoteAttached = r.Demand.make({
		remote_subscribers: 0n,
		local_readers: 0n,
		local_attached: false,
		remote_attached: true,
		latched: false,
		ring: false,
		origin: r.DemandOrigin.make("Remote", {}),
		local_pub_advertised: true,
	});
	assert.equal(r.DemandActions.split(r.demand_actions(remoteAttached, 0n, 0n)).fields.unsubscribe_remote, true);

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
		force_datagram: true,
		force_reliable: false,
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
				force_datagram: false,
				force_reliable: false,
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
				force_datagram: false,
				force_reliable: false,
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

	const lease = r.empty_lease(100n);
	let result = r.claim(lease, 7n, 5, 9, api.types.Option_u64.make("Some", { _0: 0n }), 10n);
	const state = r.LeaseResult.split(result).fields.state;
	result = r.timeout(state, 121n);
	const stopped = r.LeaseResult.split(result).fields;
	assert.equal(stopped.accepted, true);
	assert.equal(stopped.emit_zero_twist, true);
	assert.equal(r.Lease.split(stopped.state).fields.estop, true);
	const supervisorBase = r.claim(r.empty_lease(100n), 7n, 5, 5, api.types.Option_u64.make("Some", { _0: 0n }), 10n);
	const supervisorState = r.LeaseResult.split(supervisorBase).fields.state;
	const supervisor = r.estop(supervisorState, 99n, 10, 20n);
	const supervisorFields = r.LeaseResult.split(supervisor).fields;
	assert.equal(supervisorFields.emit_zero_twist, true);
	const supervisorStopped = supervisorFields.state;
	const supervisorEpoch = r.Lease.split(api.duplicate(supervisorStopped)).fields.lease_epoch;
	const cleared = r.clear_estop(
		supervisorStopped,
		99n,
		10,
		api.types.Option_u64.make("Some", { _0: supervisorEpoch }),
		21n,
	);
	const clearedFields = r.LeaseResult.split(cleared).fields;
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
		value = BigInt.asUintN(64, value + BigInt(info.expired_owner_rank) * 4294967296n);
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
		0n,
	);
	let sequenceFields = r.LeaseResult.split(sequenceResult).fields;
	let sequenceInfo = r.Lease.split(api.duplicate(sequenceFields.state)).fields;
	digest = foldDigest(
		digest,
		sequenceFields,
		r.admit_cmd_at(api.duplicate(sequenceFields.state), 1n, sequenceInfo.lease_epoch, 0n),
	);
	sequenceState = sequenceFields.state;
	sequenceResult = r.heartbeat(api.duplicate(sequenceState), 1n, 1n);
	sequenceFields = r.LeaseResult.split(sequenceResult).fields;
	sequenceInfo = r.Lease.split(api.duplicate(sequenceFields.state)).fields;
	digest = foldDigest(
		digest,
		sequenceFields,
		r.admit_cmd_at(api.duplicate(sequenceFields.state), 1n, sequenceInfo.lease_epoch, 1n),
	);
	sequenceState = sequenceFields.state;
	sequenceResult = r.disconnect(api.duplicate(sequenceState), 1n, 2n);
	sequenceFields = r.LeaseResult.split(sequenceResult).fields;
	sequenceInfo = r.Lease.split(api.duplicate(sequenceFields.state)).fields;
	digest = foldDigest(
		digest,
		sequenceFields,
		r.admit_cmd_at(api.duplicate(sequenceFields.state), 1n, sequenceInfo.lease_epoch, 2n),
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
					now,
				);
				break;
			case 1:
				sequenceResult = r.heartbeat(current, BigInt(operator), now);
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
					: r.release(current, BigInt(operator), now);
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
			sequenceInfo.lease_epoch,
			now,
		);
		digest = foldDigest(digest, sequenceFields, admitted);
		if (sequenceFields.accepted) sequenceState = sequenceFields.state;
		if (sequenceInfo.estop) assert.equal(admitted, false);
	}
	assert.equal(digest, 0xfa0b41a00221aa88n);
});
console.log("ros_bridge wasm32 parity passed");
