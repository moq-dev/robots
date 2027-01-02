import assert from "node:assert/strict";
import { load } from "../.tmp/crates/ros_bag_core/wasm32/index.mjs";

const api = await load();
api.arena(() => {
	const b = api.ros_bag_core;
	const max = (1n << 64n) - 1n;
	const second = 1000000000n;
	assert.equal(b.wake_at(max, 0n, max), max);
	assert.equal(b.history_target(1024n, 1023n), 1024n);
	assert.equal(b.history_target(1024n, 1024n), 1024n);
	assert.equal(b.history_target(1024n, 1025n), 0n);
	assert.equal(b.fits(1024n, 1025n), false);
	const state = b.cache(8n);
	const slots = api.types.Vec_ros_bag_core_cache_Slot.make([b.vacant(), b.vacant(), b.vacant()]);
	const read = (key) => b.Read.split(b.read(state, slots, key));
	const complete = (key, ticket, size) => b.Admission.split(b.complete(state, slots, key, ticket, size));
	assert.equal(read(1n).tag, "Fetch");
	assert.equal(read(1n).tag, "Join");
	assert.equal(complete(1n, 1n, 8n).tag, "Store");
	assert.equal(read(1n).tag, "Hit");
	assert.equal(b.release(slots, 1n, 1n), false);
	assert.equal(read(2n).fields._0, 2n);
	assert.deepEqual({ ...complete(2n, 2n, 7n).fields }, { key: 1n, recycle: true });
	assert.equal(complete(2n, 2n, 7n).tag, "Store");
	assert.equal(read(1n).fields._0, 3n);
	assert.equal(b.release(slots, 1n, 1n), false);
	assert.equal(complete(1n, 3n, max).tag, "Share");
	assert.equal(b.release(slots, 1n, 3n), true);
	assert.equal(b.Cache.split(state).fields.used, 7n);
	const observe = (head) =>
		api.types.Tuple_ros_bag_core_playback_Activity_ros_bag_core_playback_Step.split(
			b.observe(b.begin(0n), head, head, false),
		).fields;
	assert.equal(b.Step.split(observe(60n * second)._1).tag, "Advance");
	const promoted = observe(60n * second + 1n);
	assert.equal(b.Step.split(promoted._1).tag, "Promote");
	assert.equal(b.Activity.split(promoted._0).fields.epoch, 60n * second + 1n);
	const epoch = 61n * second;
	const skipped = () => b.Activity.split(observe(epoch)._0).fields.before;
	const none = () => api.types.Option_Tuple_u64_u64.make("None", {});
	for (const [kind, opening] of [
		["Volatile", true],
		["Camera", true],
		["Latched", false],
	]) {
		const reader = () => b.Reader.make(kind, {});
		assert.equal(b.full_history(epoch, epoch, none(), reader()), opening);
		assert.equal(b.full_history(epoch, epoch + 1n, none(), reader()), false);
		assert.equal(b.full_history(epoch, epoch, skipped(), reader()), false);
		for (const elapsed of [0n, 4n * second, 4n * second + 1n]) {
			const range = api.types.Option_Tuple_u64_u64.split(b.include_before(epoch, epoch + elapsed, skipped(), reader()));
			if (kind === "Volatile" && elapsed <= 4n * second) {
				assert.equal(range.tag, "Some");
				assert.deepEqual({ ...api.types.Tuple_u64_u64.split(range.fields._0).fields }, { _0: 0n, _1: 0n });
			} else {
				assert.equal(range.tag, "None");
			}
		}
	}
	assert.equal(api.types.Option_u64.split(b.position(max, 1n)).tag, "None");
	assert.equal(b.delay(10n, 2n), 0n);
	assert.equal(b.show_previous(42n, 42n), false);
	assert.equal(b.in_window(10n, 20n, 5n, true), true);
	assert.equal(b.in_window(10n, 20n, 5n, false), false);
});
