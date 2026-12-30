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
		r.CommandPath.split(r.parse_command_path(api.copy(new TextEncoder().encode("rank-7/operator")))).fields.rank,
		7,
	);

	const origin = r.DemandOrigin.make("Local", {});
	const demand = r.Demand.make({
		remote_subscribers: 0n,
		local_readers: 0n,
		local_attached: false,
		remote_attached: false,
		latched: false,
		ring: false,
		origin,
		local_pub_advertised: false,
	});
	const actions = r.demand_actions(demand, 1n, 1n);
	const fields = r.DemandActions.split(actions).fields;
	assert.equal(fields.attach_local, true);
	assert.equal(fields.subscribe_remote, false);
	const remoteOrigin = r.DemandOrigin.make("Remote", {});
	const mirrored = r.Demand.make({
		remote_subscribers: 0n,
		local_readers: 0n,
		local_attached: false,
		remote_attached: false,
		latched: false,
		ring: false,
		origin: remoteOrigin,
		local_pub_advertised: false,
	});
	const remoteFields = r.DemandActions.split(r.demand_actions(mirrored, 1n, 1n)).fields;
	assert.equal(remoteFields.attach_local, false);
	assert.equal(remoteFields.subscribe_remote, true);
	assert.equal(remoteFields.advertise_local_pub, true);

	const reliability = r.Reliability.make("Reliable", {});
	const durability = r.Durability.make("Volatile", {});
	const cls = r.TopicClass.make("Lease", {});
	const qos = r.policy(reliability, durability, cls, 1n);
	const qosFields = r.TrackPolicy.split(qos).fields;
	assert.equal(qosFields.priority, 127);
	assert.equal(r.TrackKind.split(qosFields.kind).tag, "LatchedSnapshot");
	const staticTf = r.policy(
		r.Reliability.make("Reliable", {}),
		r.Durability.make("TransientLocal", {}),
		r.TopicClass.make("Transform", {}),
		1n,
	);
	assert.equal(r.TrackPolicy.split(staticTf).fields.latched, true);
	const added = r.snapshot_add(r.SnapshotBounds.make({ writers: 1n, frames: 1n, bytes: 10n }), 2n, 20n, 2n, 4n, 100n);
	assert.equal(r.SnapshotResult.split(added).fields.accepted, true);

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
});
console.log("ros_bridge wasm32 parity passed");
