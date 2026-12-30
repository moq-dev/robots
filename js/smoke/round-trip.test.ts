import { expect, test } from "bun:test";
import { load } from "../../.tmp/crates/ros_smoke/wasm32/index.mjs";

test("the typed WASM binding preserves each bit of a u64", async () => {
	const api = await load();
	api.arena(() => {
		for (let bit = 0n; bit < 64n; bit++) {
			const value = 1n << bit;
			const actual: bigint = api.ros_smoke.round_trip(value);
			expect(actual).toBe(value);
		}
	});
});
