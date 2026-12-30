import assert from "node:assert/strict";
import { load } from "../.tmp/crates/ros_smoke/wasm32/index.mjs";

const api = await load();
api.arena(() => {
	const { ros_smoke: smoke } = api;
	for (const value of [0n, 1n, (1n << 63n) - 1n, 1n << 63n, (1n << 64n) - 1n]) {
		assert.equal(smoke.round_trip(value), value);
	}
});
console.log("ros_smoke wasm32 parity passed");
