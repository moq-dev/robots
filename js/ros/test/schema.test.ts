import { afterEach, beforeEach, expect, test } from "bun:test";
import { Duration, type Installed } from "@moq/clock";
import { Manual } from "@moq/clock/test";
import { Time } from "@moq/net";
import { Core } from "../src/core.js";
import { type CatalogType, MAX_SCHEMA_BYTES, MessageTypeError, Robot } from "../src/index.js";
import { MessageType, SchemaFetchError, SchemaStore, TWIST, verifyTypeDocumentBytes } from "../src/message.js";
import { catalogOf, connection, FakeRobot } from "./fake.js";

const core = await Core.load();
const encoder = new TextEncoder();

const stringType: CatalogType = {
	type_name: "std_msgs/msg/String",
	type_hash: core.hash("std_msgs/msg/String", "string data\n", ""),
	definition: {
		type_description: {
			type_name: "std_msgs/msg/String",
			fields: [{ name: "data", type: { type_id: 17, capacity: 0, string_capacity: 0, nested_type_name: "" } }],
		},
		referenced_type_descriptions: [],
	},
};

const makeType = (index: number): CatalogType => {
	const name = `demo/msg/Item${index}`;
	return {
		type_name: name,
		type_hash: core.hash(name, `uint32 value_${index}\n`, ""),
		definition: {
			type_description: {
				type_name: name,
				fields: [
					{ name: `value_${index}`, type: { type_id: 7, capacity: 0, string_capacity: 0, nested_type_name: "" } },
				],
			},
			referenced_type_descriptions: [],
		},
	};
};

let clock: Manual;
let installed: Installed;
let cleanup: (() => unknown)[];

beforeEach(() => {
	clock = new Manual();
	installed = clock.install();
	cleanup = [];
});

afterEach(async () => {
	for (const run of cleanup.reverse()) await clock.drive(Promise.resolve(run()));
	installed.close();
});

test("RIHS01 tampering and hostile schema tracks fail closed in WASM", async () => {
	const { table } = connection();
	const validBytes = encoder.encode(JSON.stringify({ version: 1, ...stringType }));
	const verified = verifyTypeDocumentBytes(core, validBytes, stringType.type_name, stringType.type_hash);
	expect(verified.hash).toBe(stringType.type_hash);

	// 1. Tampered definition with original hash fails closed.
	const tamperedDef = structuredClone(stringType);
	tamperedDef.definition.type_description.fields[0].name = "evil";
	expect(() =>
		verifyTypeDocumentBytes(
			core,
			encoder.encode(JSON.stringify({ version: 1, ...tamperedDef })),
			stringType.type_name,
			stringType.type_hash,
		),
	).toThrow(MessageTypeError);

	// 2. Document hash mismatch against track/catalog hash fails closed.
	const otherHash = `RIHS01_${"a".repeat(64)}`;
	expect(() => verifyTypeDocumentBytes(core, validBytes, stringType.type_name, otherHash)).toThrow(MessageTypeError);

	// 3. Uppercase hash fails closed before subscribing.
	expect(() =>
		verifyTypeDocumentBytes(core, validBytes, stringType.type_name, stringType.type_hash.toUpperCase()),
	).toThrow(MessageTypeError);

	// 4. Document type_name mismatch against catalog entry fails closed.
	expect(() => verifyTypeDocumentBytes(core, validBytes, "demo/msg/Other", stringType.type_hash)).toThrow(
		MessageTypeError,
	);

	// 5. Over-the-wire tampered schema track & oversized (>256 KiB) schema track fail closed without caching.
	const fake = new FakeRobot(core, table, { catalog: catalogOf() });
	cleanup.push(() => fake.stop());
	const tamperedTrack = fake.broadcast.createTrack(core.schemaTrack(stringType.type_hash), {
		timescale: Time.Timescale.MICRO,
		maxAge: null,
	});
	if (!tamperedTrack) throw new Error("track exists");
	tamperedTrack
		.appendGroup({
			timestamp: fake.stamp(),
			payload: encoder.encode(JSON.stringify({ version: 1, ...tamperedDef })),
		})
		.finish();
	tamperedTrack.finish();

	const bigHash = `RIHS01_${"b".repeat(64)}`;
	const bigTrack = fake.broadcast.createTrack(core.schemaTrack(bigHash), {
		timescale: Time.Timescale.MICRO,
		maxAge: null,
	});
	if (!bigTrack) throw new Error("track exists");
	bigTrack.appendGroup({ timestamp: fake.stamp(), payload: new Uint8Array(MAX_SCHEMA_BYTES + 1).fill(0x20) }).finish();
	bigTrack.finish();

	const store = new SchemaStore({ timeout: Duration.millis(200) });
	const req = table.request(core.broadcastPath("") as never);
	cleanup.push(() => req.close());
	const broadcast = await req.broadcast();

	await expect(store.resolve(core, broadcast, stringType.type_name, stringType.type_hash)).rejects.toThrow(
		MessageTypeError,
	);
	await expect(store.resolve(core, broadcast, "demo/msg/Big", bigHash)).rejects.toThrow(MessageTypeError);
	expect(store.size).toBe(0);
	expect(store.bytes).toBe(0);
});

test("cache hit avoids duplicate MoQ schema track subscriptions across topics and robots and bounds LRU", async () => {
	const { table } = connection();
	const items = [0, 1, 2].map(makeType);
	const fake1 = new FakeRobot(core, table, { prefix: "bot1", schemas: [stringType, ...items] });
	// bot2 intentionally omits schema tracks: cache hit must resolve with zero MoQ subscriptions on bot2.
	const fake2 = new FakeRobot(core, table, { prefix: "bot2", identity: "robot-2", schemas: [] });
	cleanup.push(
		() => fake1.stop(),
		() => fake2.stop(),
	);

	const req1 = table.request(core.broadcastPath("bot1") as never);
	const req2 = table.request(core.broadcastPath("bot2") as never);
	cleanup.push(
		() => req1.close(),
		() => req2.close(),
	);
	const b1 = await req1.broadcast();
	const b2 = await req2.broadcast();

	let trackCalls = 0;
	const counted = new Proxy(b1, {
		get(target, prop, receiver) {
			if (prop === "track") {
				return (name: string) => {
					if (name.startsWith("schema/")) trackCalls++;
					return target.track(name);
				};
			}
			const value = Reflect.get(target, prop, receiver);
			return typeof value === "function" ? value.bind(target) : value;
		},
	});

	const store = new SchemaStore({ maxEntries: 2, timeout: Duration.millis(200) });
	// Concurrent resolutions for multiple topics sharing std_msgs/msg/String subscribe only once.
	const [t1, t2] = await Promise.all([
		store.resolve(core, counted, stringType.type_name, stringType.type_hash),
		store.resolve(core, counted, stringType.type_name, stringType.type_hash),
	]);
	expect(t1).toBe(t2);
	expect(trackCalls).toBe(1);

	// Subsequent resolution on bot2 (with no schema tracks) hits cache with zero extra subscriptions.
	const t3 = await store.resolve(core, b2, stringType.type_name, stringType.type_hash);
	expect(t3).toBe(t1);
	expect(trackCalls).toBe(1);

	// LRU eviction honors maxEntries = 2: add item0, touch stringType, add item1 -> item0 evicted.
	await store.resolve(core, counted, items[0].type_name, items[0].type_hash);
	await store.resolve(core, b2, stringType.type_name, stringType.type_hash);
	await store.resolve(core, counted, items[1].type_name, items[1].type_hash);
	expect(store.size).toBe(2);
	// stringType is still cached on b2; item0 was evicted so resolving on b2 fails (no track).
	expect(await store.resolve(core, b2, stringType.type_name, stringType.type_hash)).toBe(t1);
	await expect(clock.drive(store.resolve(core, b2, items[0].type_name, items[0].type_hash))).rejects.toThrow(
		SchemaFetchError,
	);
});

test("topic subscription recovers from transient schema timeout once schema arrives", async () => {
	const { origin, table } = connection();
	const transientType = makeType(99);
	const cat = catalogOf({
		topics: [
			{
				name: "/odom",
				type_name: transientType.type_name,
				type_hash: transientType.type_hash,
				qos_profile: "reliable",
			},
		],
	});
	// Robot advertises /odom before publishing its schema track, causing the first fetch to time out.
	const fake = new FakeRobot(core, table, { catalog: cat, schemas: [] });
	const stalledTrack = fake.broadcast.createTrack(core.schemaTrack(transientType.type_hash), {
		timescale: Time.Timescale.MICRO,
		maxAge: null,
	});
	const odomTrack = fake.topic(core, "/odom");
	const robot = await Robot.connect({ connection: { origin } });
	cleanup.push(
		() => stalledTrack?.close(),
		() => fake.stop(),
		() => robot.close(),
	);

	const sub = robot.subscribe<{ value_99: number }>("/odom");
	cleanup.push(() => sub.close());
	void sub.latest;

	// Let the first schema fetch hit the 5 s timeout.
	await clock.advance(Duration.millis(5_100));
	expect(sub.error.peek()).toBeInstanceOf(SchemaFetchError);

	// Now deliver the schema frame and a topic sample: the subscription must recover on retry.
	stalledTrack
		?.appendGroup({
			timestamp: fake.stamp(),
			payload: encoder.encode(JSON.stringify({ version: 1, ...transientType })),
		})
		.finish();
	stalledTrack?.finish();
	const codec = new MessageType(core, transientType);
	odomTrack.writeFrame({
		timestamp: Time.Timestamp.fromMicros(5_500_000),
		payload: codec.encode({ value_99: 42 }),
	});
	await clock.advance(Duration.millis(1_500));
	expect(sub.latest.peek()?.value.value_99).toBe(42);
	expect(sub.error.peek()).toBeUndefined();
});

test("slow or tampered schema never blocks E-stop, lease, or other topics", async () => {
	const { origin, table } = connection();
	const slowHash = `RIHS01_${"d".repeat(64)}`;
	const badHash = `RIHS01_${"e".repeat(64)}`;
	const cat = catalogOf({
		topics: [
			{ name: "/good", type_name: TWIST.type_name, type_hash: TWIST.type_hash, qos_profile: "reliable" },
			{ name: "/slow", type_name: "demo/msg/Slow", type_hash: slowHash, qos_profile: "reliable" },
			{ name: "/bad", type_name: "demo/msg/Bad", type_hash: badHash, qos_profile: "reliable" },
		],
	});
	const fake = new FakeRobot(core, table, {
		catalog: cat,
		schemas: [TWIST],
		commands: [".ros/cmd/rank-5/alice"],
	});
	// Stalled schema track for /slow: open track that never writes a group.
	const slowTrack = fake.broadcast.createTrack(core.schemaTrack(slowHash), {
		timescale: Time.Timescale.MICRO,
		maxAge: null,
	});
	// Tampered schema track for /bad: claims badHash while containing TWIST's definition.
	fake.publishSchema(core, { ...TWIST, type_name: "demo/msg/Bad", type_hash: badHash }, badHash);
	const goodTrack = fake.topic(core, "/good");
	const robot = await Robot.connect({ connection: { origin } });
	cleanup.push(
		() => slowTrack?.close(),
		() => fake.stop(),
		() => robot.close(),
	);

	const slowSub = robot.subscribe("/slow");
	const badSub = robot.subscribe("/bad");
	const goodSub = robot.subscribe<{ linear: { x: number } }>("/good");
	cleanup.push(
		() => slowSub.close(),
		() => badSub.close(),
		() => goodSub.close(),
	);
	// Start all three readers concurrently.
	void slowSub.latest;
	void badSub.latest;
	void goodSub.latest;

	const twistCodec = new MessageType(core, TWIST);
	goodTrack.writeFrame({
		timestamp: Time.Timestamp.fromMicros(1000),
		payload: twistCodec.encode({ linear: { x: 2.5, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } }),
	});
	await clock.advance(Duration.millis(10));

	// /good decoded immediately while /slow is still stalled, and /bad failed closed.
	expect(goodSub.latest.peek()?.value.linear.x).toBe(2.5);
	expect(badSub.error.peek()).toBeInstanceOf(MessageTypeError);

	// E-stop succeeds immediately while /slow's schema fetch is still stalled!
	const teleop = robot.teleop({ commandPath: ".ros/cmd/rank-5/alice" });
	cleanup.push(() => teleop.close());
	await clock.drive(teleop.estop());
	expect(robot.lease.peek()?.estop).toBe(true);
});
