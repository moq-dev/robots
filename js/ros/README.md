# @moq/ros

Discover, subscribe to, and drive ROS 2 robots over [Media over QUIC](https://moq.dev) from browsers, Node, Bun, and Deno. The robot runs `moq-ros up <url>`. It sends compact CDR, and only what someone reads.

Lease integers come straight from the WASM decoder as `bigint`, including leases in MRPC status frames.

```ts
import { Robot } from "@moq/ros";

const robot = await Robot.connect({ url: "https://relay.example.com/fleet/bot-42", token });

for await (const { stamp, value } of robot.subscribe("/scan")) {
	console.log(stamp, value);
}
```

`robot.catalog`, `robot.lease`, `robot.online`, `robot.cameras`, and `robot.error` are [`@moq/signals`](https://www.npmjs.com/package/@moq/signals) getters. They follow the robot through reconnects and restarts, and read `undefined` while the robot is offline. Every handle has a `close()` that is safe to call twice, and `robot.close()` closes them all. A URL whose first dial fails isn't dialed again: `robot.error` says why, and a new `Robot.connect` tries again. Pass `tokens` as a `readonly string[]` or a `Signal<readonly string[]>` (instead of a single `token`) to rotate bearer tokens in band on an owned connection without reconnecting. A connection passed as `connection` stays the caller's: nothing here closes or reconfigures it.

## Topics

`robot.subscribe(topic, { maxDelay, rawBytes, fromTime })` is an async iterable, and its `latest` signal holds the newest sample.

- Signed `int8` arrays and sequences decode to `Int8Array`. The `uint8`, `byte`, and `char` equivalents decode to `Uint8Array`. These views share the received frame with other readers, so treat them as read-only.
- 64-bit integers are decimal strings, and a NaN or infinite float is `null`.
- `maxDelay: 0` skips to the newest sample whenever the link or the reader falls behind. By default nothing is skipped that the robot still has.
- `fromTime` rewinds into the robot's RAM buffer, or into the archive behind the URL.

## Teleop

```ts
const teleop = robot.teleop({ commandPath: ".ros/cmd/rank-5/alice" });
await teleop.claim();
teleop.send({ linear: { x: 0.2, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } });
await teleop.close();
```

The command path is relative to the connection's URL, like `prefix`. The token grants it, and it names the operator and their rank. `maxRank` can only lower that rank.

- Opening a session takes nothing. `claim()` takes control, and it resolves once the robot echoes the grant.
- Heartbeats run while in control. If they stop, because the page froze or the link died, the robot stops and latches its E-stop. Browsers slow the timers of background tabs, so close the session when the page is hidden.
- Control that ends is never taken back by itself. `teleop.status` and `teleop.reason` say what happened.
- `estop()` needs no lease and no rank, and it repeats until the robot echoes it. Aborting its signal ends only your wait. `clearEstop()` requires a rank at least as high as the one it was latched at. It sends the current lease epoch in `expected_lease_epoch`. The robot refuses a missing or stale epoch.

## Services and actions

```ts
await robot.callService("/arm", { data: true }, { signal, timeoutMs: 5000 });

await robot.sendAction("/navigate", goal, {
	onFeedback: (feedback) => console.log(feedback),
	signal, // cancels the goal on the robot
});
```

Every call carries the robot process and lease epoch that it was decided on, so the robot refuses one made on stale state. Pass `expectedLeaseEpoch` to pin the epoch that a user saw. A refusal is an `RpcError` with the robot's `code`. After `DISCONNECTED` or `TIMEOUT` the robot may or may not have acted.

While an operator holds the lease, the robot only takes calls from them. Calls are made as the operator of the newest `teleop()`, or as `operatorId`.

## Fleets

`discoverFleet(connection, prefix)` lists the robots under a prefix from their announcements alone, which costs the robots nothing.

## Bundlers

The package loads the bridge and catalog WASM at module initialization so `operatorKey`, `parseCatalog`, and `parseLease` stay synchronous. If that download fails, `operatorKey` throws the load error until a successful `Robot.connect` loads the bridge again. `Robot.connect` also loads the schema and CDR modules. All four use `new URL("./index.wasm", import.meta.url)`. Vite and native ES modules both find them. Vite's dev server pre-bundles dependencies without their assets, so exclude this one:

```ts
export default { optimizeDeps: { exclude: ["@moq/ros"] } };
```

## Development

`just test-js-ros` from `nix develop` builds the package and runs every test, including one against a real relay, bridge, and ROS 2 node. All schema, hash, CDR, and path logic comes from the proven crates in [`rattle/`](../../rattle). `bun run core` generates their WASM into the gitignored `dist/core/`.
