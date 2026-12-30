import assert from "node:assert/strict";
import { load } from "../.tmp/crates/ros_bridge/wasm32/index.mjs";

const api = await load();
api.arena(() => {
	const r = api.ros_bridge;
	const check = r.check_segments(7n, 2n);
	const checked = r.PathCheck.split(check);
	assert.equal(checked.fields.valid, true);
	assert.equal(checked.fields.segments, 2n);

	const demand = r.Demand.make({
		remote_subscribers: 0n,
		local_readers: 0n,
		local_attached: false,
		remote_attached: false,
		latched: false,
		ring: false,
	});
	const actions = r.demand_actions(demand, 1n, 1n);
	const fields = r.DemandActions.split(actions).fields;
	assert.equal(fields.attach_local, true);
	assert.equal(fields.subscribe_remote, true);

	const reliability = r.Reliability.make("Reliable", {});
	const durability = r.Durability.make("Volatile", {});
	const cls = r.TopicClass.make("Lease", {});
	const qos = r.policy(reliability, durability, cls, 1n);
	const qosFields = r.TrackPolicy.split(qos).fields;
	assert.equal(qosFields.priority, 127);
	assert.equal(r.TrackKind.split(qosFields.kind).tag, "LatchedSnapshot");
	const added = r.snapshot_add(r.SnapshotBounds.make({ writers: 1n, frames: 1n, bytes: 10n }), 2n, 20n, 2n, 4n, 100n);
	assert.equal(r.SnapshotResult.split(added).fields.accepted, true);

	const lease = r.empty_lease(100n);
	let result = r.claim(lease, 7n, 5, 9, 0n, 10n);
	const state = r.LeaseResult.split(result).fields.state;
	result = r.timeout(state, 121n);
	const stopped = r.LeaseResult.split(result).fields;
	assert.equal(stopped.accepted, true);
	assert.equal(stopped.emit_zero_twist, true);
	assert.equal(r.Lease.split(stopped.state).fields.estop, true);
});
console.log("ros_bridge wasm32 parity passed");
