import { afterEach, beforeEach, expect, test } from "bun:test";
import { Duration, type Installed } from "@moq/clock";
import { Manual } from "@moq/clock/test";
import { Time, type Track } from "@moq/net";
import fc from "fast-check";
import { Core } from "../src/core.js";
import { FrameError, readBoundedFrame } from "../src/frame.js";
import { Robot, type Sample } from "../src/index.js";
import { MessageType, TWIST } from "../src/message.js";
import { SnapshotDiff } from "../src/topic.js";
import { catalogOf, connection, FakeRobot } from "./fake.js";

const core = await Core.load();
const twist = new MessageType(core, TWIST);
const frame = (x: number) => twist.encode({ linear: { x, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } });
const catalog = (qos_profile: string, type_hash = TWIST.type_hash) =>
	catalogOf({
		types: [TWIST],
		topics: [{ name: "/odom", type_name: TWIST.type_name, type_hash, qos_profile }],
		clock: { unix_origin_us: 1_000_000 },
	});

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

async function setup(qos = "reliable") {
	const { origin, table } = connection();
	const fake = new FakeRobot(core, table, { catalog: catalog(qos) });
	const robot = await Robot.connect({ connection: { origin } });
	cleanup.push(
		() => fake.stop(),
		() => robot.close(),
	);
	const settle = () => clock.advance(Duration.millis(1));
	await settle();
	return { origin, table, fake, robot, settle };
}

const x = (sample: unknown) =>
	((sample as Sample | undefined)?.value as { linear: { x: number } } | undefined)?.linear.x;

/** Collect what an iteration yields until it ends, without awaiting it. */
function collect(samples: AsyncIterable<Sample>) {
	const seen: Sample[] = [];
	const done = (async () => {
		for await (const sample of samples) seen.push(sample);
	})();
	done.catch(() => {});
	return { seen, done };
}

const write = (track: Track.Producer, at: number, ...values: number[]) => {
	const [first, ...rest] = values.map((value, index) => ({
		timestamp: Time.Timestamp.fromMicros(at + index),
		payload: frame(value),
	}));
	const group = track.appendGroup(first);
	for (const frame of rest) group.writeFrame(frame);
	group.finish();
};

test("samples carry the robot's stamp, and the raw frame only when asked for", async () => {
	const { fake, robot, settle } = await setup();
	const track = fake.topic(core, "/odom");
	const plain = collect(robot.subscribe("/odom"));
	const raw = collect(robot.subscribe("/odom", { rawBytes: true }));
	await settle();
	write(track, 5_000_000, 1);
	write(track, 5_000_100, 2);
	await settle();
	expect(plain.seen.map(x)).toEqual([1, 2]);
	expect(plain.seen.map((sample) => sample.stamp)).toEqual([5_000_000n, 5_000_100n]);
	expect(plain.seen[0]).not.toHaveProperty("raw");
	expect(raw.seen[1].raw).toEqual(frame(2));
});

test("frames in one microsecond all arrive, including identical samples", async () => {
	const { fake, robot, settle } = await setup();
	const track = fake.topic(core, "/odom");
	const { seen } = collect(robot.subscribe("/odom"));
	await settle();
	const timestamp = Time.Timestamp.fromMicros(1);
	const group = track.appendGroup({ timestamp, payload: frame(1) });
	for (const value of [1, 2]) group.writeFrame({ timestamp, payload: frame(value) });
	group.finish();
	await settle();
	expect(seen.map(x)).toEqual([1, 1, 2]);
});

test("a frame over the bulk bound fails on its header alone", async () => {
	const { fake, robot, settle } = await setup();
	const track = fake.topic(core, "/odom");
	const { done } = collect(robot.subscribe("/odom"));
	await settle();
	const pending = track.appendFrame({ timestamp: Time.Timestamp.fromMicros(1), size: 64 * 1024 * 1024 + 1 });
	await expect(clock.drive(done)).rejects.toThrow("topic frame");
	pending.abort();
});

test("readBoundedFrame rejects oversized headers, chunk overflows, and early EOF truncation without slack bytes", async () => {
	const never = new AbortController().signal;
	const chunked = (size: number, chunks: Uint8Array[]) => {
		let index = 0;
		let reads = 0;
		return {
			get reads() {
				return reads;
			},
			frame: {
				size,
				async readChunk() {
					reads++;
					return chunks[index++];
				},
			},
		};
	};

	// Oversized header rejected before reading any chunk.
	const big = chunked(1025, [new Uint8Array(1025)]);
	const bigErr = await readBoundedFrame(big.frame, 1024, never, "topic frame").catch((error) => error);
	expect(bigErr).toBeInstanceOf(FrameError);
	expect((bigErr as FrameError).code).toBe("TOO_LARGE");
	expect(big.reads).toBe(0);

	// Chunk overflow above declared frame.size rejected with FrameError("OVERFLOW").
	const over = chunked(100, [new Uint8Array(60).fill(1), new Uint8Array(50).fill(2)]);
	const overErr = await readBoundedFrame(over.frame, 1024, never, "topic frame").catch((error) => error);
	expect(overErr).toBeInstanceOf(FrameError);
	expect((overErr as FrameError).code).toBe("OVERFLOW");

	// Early EOF truncation (70 of 100 bytes) rejected with FrameError("TRUNCATED"), never zero-padded.
	const short = chunked(100, [new Uint8Array(40).fill(3), new Uint8Array(30).fill(4)]);
	const shortErr = await readBoundedFrame(short.frame, 1024, never, "topic frame").catch((error) => error);
	expect(shortErr).toBeInstanceOf(FrameError);
	expect((shortErr as FrameError).code).toBe("TRUNCATED");

	// Single chunk returns zero-copy view; multi-chunk joins once into exact size.
	const singleChunk = Uint8Array.of(9, 8, 7);
	const single = chunked(3, [singleChunk]);
	expect(await readBoundedFrame(single.frame, 1024, never)).toBe(singleChunk);

	const multi = chunked(5, [Uint8Array.of(1, 2), new Uint8Array(0), Uint8Array.of(3, 4, 5)]);
	expect(await readBoundedFrame(multi.frame, 1024, never)).toEqual(Uint8Array.of(1, 2, 3, 4, 5));

	// Abort stops an in-flight read immediately.
	const controller = new AbortController();
	const stalled = {
		size: 16,
		readChunk: () => new Promise<Uint8Array | undefined>(() => {}),
	};
	const reading = readBoundedFrame(stalled, 1024, controller.signal);
	const reason = new Error("cancelled");
	controller.abort(reason);
	await expect(reading).rejects.toBe(reason);
});

test("topic subscription propagates FrameError overflow and truncation instead of swallowing them", async () => {
	const { table, fake, settle } = await setup();
	void fake;
	for (const mode of ["overflow", "truncated"] as const) {
		const fakeTrack = {
			subscribe: () => ({
				ordered: () => ({
					close: () => {},
					info: async () => ({ maxAge: null }),
					async nextGroup() {
						let delivered = false;
						return {
							close: () => {},
							async nextFrame() {
								if (delivered) return undefined;
								delivered = true;
								let step = 0;
								return {
									size: 16,
									created: undefined,
									timestamp: Time.Timestamp.fromMicros(1),
									async readChunk() {
										if (mode === "overflow") return step++ < 2 ? new Uint8Array(12) : undefined;
										return step++ === 0 ? new Uint8Array(8) : undefined;
									},
								};
							},
						};
					},
				}),
			}),
		};
		const { Derived, Signal } = await import("@moq/signals");
		const proxiedTable = new Proxy(table, {
			get(target, key) {
				if (key === "follow") {
					return (path: unknown) => {
						const real = target.follow(path as never);
						const wrapped = new Derived([real.active], (bc) =>
							bc
								? new Proxy(bc, {
										get(bTarget, bKey) {
											if (bKey === "track") {
												return (name: string) => (name.startsWith("t/") ? fakeTrack : bTarget.track(name));
											}
											const v = Reflect.get(bTarget, bKey, bTarget);
											return typeof v === "function" ? v.bind(bTarget) : v;
										},
									})
								: undefined,
						);
						return {
							close: () => real.close(),
							active: wrapped,
						};
					};
				}
				const v = Reflect.get(target, key, target);
				return typeof v === "function" ? v.bind(target) : v;
			},
		});
		const robot = await Robot.connect({
			connection: { origin: new Signal(proxiedTable) },
		});
		cleanup.push(() => robot.close());
		await settle();
		const { done } = collect(robot.subscribe("/odom"));
		const err = await clock.drive(done.catch((error) => error));
		expect(err).toBeInstanceOf(FrameError);
		expect((err as FrameError).code).toBe(mode === "overflow" ? "OVERFLOW" : "TRUNCATED");
	}
});

test("a later iterator cannot clear the latest reader's failure", async () => {
	const { fake, robot, settle } = await setup();
	const track = fake.topic(core, "/odom");
	const subscription = robot.subscribe("/odom");
	void subscription.latest;
	await settle();
	track.writeFrame({ timestamp: Time.Timestamp.fromMicros(1), payload: new Uint8Array() });
	await settle();
	const failure = subscription.error.peek();
	expect(failure).toBeInstanceOf(Error);
	write(track, 2, 3);
	const { seen } = collect(subscription);
	await settle();
	expect(seen.map(x)).toEqual([3]);
	track.close();
	await settle();
	expect(subscription.error.peek()).toBe(failure);
});

test("a topic can appear later, and follows the robot through a restart", async () => {
	const { table, fake, robot, settle } = await setup();
	fake.publishCatalog(catalogOf());
	await settle();
	const subscription = robot.subscribe("/odom");
	const { seen } = collect(subscription);
	expect(subscription.latest.peek()).toBeUndefined();
	await settle();
	const track = fake.topic(core, "/odom");
	fake.publishCatalog(catalog("reliable"));
	await settle();
	write(track, 9_000_000, 1);
	await settle();
	expect(seen.map(x)).toEqual([1]);
	fake.stop();
	await settle();
	expect(robot.online.peek()).toBe(false);
	expect(robot.catalog.peek()).toBeUndefined();

	// The new process counts its clock from zero again, so older stamps are new samples.
	const next = new FakeRobot(core, table, { identity: "robot-2", catalog: catalog("reliable") });
	cleanup.push(() => next.stop());
	write(next.topic(core, "/odom"), 1_000, 2);
	await clock.advance(Duration.secs(2));
	expect(seen.map(x)).toEqual([1, 2]);
	expect(x(subscription.latest.peek())).toBe(2);
});

test("a track lost under a robot that stays is read again without repeating a sample", async () => {
	const { fake, robot, settle } = await setup();
	const subscription = robot.subscribe("/odom");
	const { seen } = collect(subscription);
	const track = fake.topic(core, "/odom");
	await settle();
	write(track, 1_000, 1);
	await settle();
	track.close();
	await settle();
	expect(subscription.error.peek()).toBeInstanceOf(Error);
	const again = fake.topic(core, "/odom");
	write(again, 1_000, 1);
	await clock.advance(Duration.secs(2));
	write(again, 2_000, 2);
	await settle();
	expect(seen.map(x)).toEqual([1, 2]);
	expect(subscription.error.peek()).toBeUndefined();
});

test("a reader that skips nothing also gets what an outage held back", async () => {
	const { fake, robot, settle } = await setup();
	const track = fake.topic(core, "/odom");
	const all = collect(robot.subscribe("/odom"));
	const newest = collect(robot.subscribe("/odom", { maxDelay: 0 }));
	await settle();
	write(track, 1_000, 1);
	await settle();
	track.close();
	await settle();
	const again = fake.topic(core, "/odom");
	for (let value = 1; value <= 4; value++) write(again, value * 1_000, value);
	await clock.advance(Duration.secs(2));
	expect(all.seen.map(x)).toEqual([1, 2, 3, 4]);
	expect(newest.seen.map(x)).toEqual([1, 4]);
});

test("maxDelay applies while a frame is only partly received", async () => {
	const { fake, robot, settle } = await setup();
	const track = fake.topic(core, "/odom");
	const all = collect(robot.subscribe("/odom"));
	const newest = collect(robot.subscribe("/odom", { maxDelay: 0 }));
	await settle();
	const first = frame(1);
	const pending = track.appendFrame({ timestamp: Time.Timestamp.fromMicros(1000), size: first.length });
	pending.write(first.subarray(0, 4));
	await settle();
	write(track, 2000, 2);
	await settle();
	expect(newest.seen.map(x)).toEqual([2]);
	expect(all.seen).toBeEmpty();
	pending.write(first.subarray(4));
	const group = pending.finish();
	group.writeFrame({ timestamp: Time.Timestamp.fromMicros(1001), payload: frame(1.5) });
	group.finish();
	await settle();
	expect(all.seen.map(x)).toEqual([1, 1.5, 2]);
	expect(newest.seen.map(x)).toEqual([2]);
});

test("a publisher's max age also expires a partial frame without a reader limit", async () => {
	const { fake, robot, settle } = await setup();
	const track = fake.topic(core, "/odom", { maxAge: Duration.ZERO });
	const { seen } = collect(robot.subscribe("/odom"));
	await settle();
	const pending = track.appendFrame({ timestamp: Time.Timestamp.fromMicros(1000), size: frame(1).length });
	await settle();
	write(track, 2000, 2);
	await settle();
	expect(seen.map(x)).toEqual([2]);
	pending.abort();
});

test("maxDelay zero skips to the newest sample, and by default none is skipped", async () => {
	const { fake, robot, settle } = await setup();
	const track = fake.topic(core, "/odom");
	const all = robot.subscribe("/odom")[Symbol.asyncIterator]();
	const newest = robot.subscribe("/odom", { maxDelay: 0 })[Symbol.asyncIterator]();
	const first = Promise.all([all.next(), newest.next()]);
	await settle();
	write(track, 1_000_000, 0);
	expect((await clock.drive(first)).map((result) => x(result.value))).toEqual([0, 0]);
	// Neither reader takes these as they come.
	for (let index = 1; index <= 5; index++) {
		write(track, 1_000_000 + index * 100_000, index);
		await settle();
	}
	const rest: unknown[] = [];
	for (let index = 0; index < 5; index++) rest.push(x((await clock.drive(all.next())).value));
	expect(rest).toEqual([1, 2, 3, 4, 5]);
	expect(x((await clock.drive(newest.next())).value)).toBe(5);
	expect(() => robot.subscribe("/odom", { maxDelay: -1 })).toThrow(RangeError);
	expect(() => robot.subscribe("/odom", { maxDelay: Number.NaN })).toThrow(RangeError);
});

test("fromTime starts at the sample that was current then", async () => {
	const { fake, robot, settle } = await setup();
	const track = fake.topic(core, "/odom");
	for (let index = 0; index < 5; index++) write(track, index * 1_000_000, index);
	await settle();
	const late = collect(robot.subscribe("/odom"));
	const back = collect(robot.subscribe("/odom", { fromTime: 2_000_000n }));
	// The catalog's clock starts one second after the epoch.
	const wall = collect(robot.subscribe("/odom", { fromTime: new Date(4_000) }));
	await settle();
	expect(late.seen.map(x)).toEqual([4]);
	expect(back.seen.map(x)).toEqual([2, 3, 4]);
	expect(wall.seen.map(x)).toEqual([3, 4]);
	expect(() => robot.subscribe("/odom", { fromTime: -1n })).toThrow(RangeError);
	expect(() => robot.subscribe("/odom", { fromTime: new Date(Number.NaN) })).toThrow(RangeError);
});

test("a malformed frame throws, and a catalog that lies about a type never decodes", async () => {
	const { fake, robot, settle } = await setup();
	const track = fake.topic(core, "/odom");
	const broken = collect(robot.subscribe("/odom"));
	await settle();
	track.writeFrame({ timestamp: Time.Timestamp.fromMicros(1), payload: Uint8Array.of(0, 1, 0, 0, 9) });
	const error = await clock.drive(broken.done.catch((error) => error));
	expect(String(error)).toContain("InvalidFrame");

	fake.publishCatalog(catalog("reliable", `RIHS01_${"0".repeat(64)}`));
	await settle();
	const lying = collect(robot.subscribe("/odom"));
	expect(String(await clock.drive(lying.done.catch((error) => error)))).toContain("MessageTypeError");
});

test("a malformed snapshot is an error that clears, and never a stale value", async () => {
	const { fake, robot, settle } = await setup();
	expect(robot.catalog.peek()).toBeDefined();
	fake.publishCatalog(new Uint8Array(2 * 1024 * 1024));
	await settle();
	expect(robot.catalog.peek()).toBeUndefined();
	expect(String(robot.error.peek())).toContain("above");
	fake.publishCatalog(new TextEncoder().encode("{}"));
	await settle();
	expect(robot.error.peek()?.name).toBe("CatalogError");
	expect(robot.online.peek()).toBe(true);
	fake.publishCatalog(catalog("reliable"));
	await settle();
	expect(robot.catalog.peek()?.topics).toHaveLength(1);
	expect(robot.error.peek()).toBeUndefined();
	fake.publishLease(new TextEncoder().encode("{}"));
	await settle();
	expect(robot.lease.peek()).toBeUndefined();
	expect(robot.error.peek()?.name).toBe("LeaseError");
	expect(robot.catalog.peek()).toBeDefined();
});

test("close ends every iteration, and the robot closes its subscriptions", async () => {
	const { fake, robot, settle } = await setup();
	fake.topic(core, "/odom");
	const [first, second] = [robot.subscribe("/odom"), robot.subscribe("/other")];
	const ends = [collect(first).done, collect(first).done, collect(second).done];
	await settle();
	first.close();
	first.close();
	await clock.drive(Promise.all(ends.slice(0, 2)));
	await clock.drive(robot.close());
	await clock.drive(ends[2]);
	expect(() => robot.subscribe("/odom")).toThrow("closed");
});

test("close ends an iteration in the middle of a group", async () => {
	const { fake, robot, settle } = await setup("reliable_transient_local");
	const track = fake.topic(core, "/odom");
	write(track, 1_000, 1, 2, 3);
	const subscription = robot.subscribe("/odom");
	const seen: unknown[] = [];
	const done = (async () => {
		for await (const sample of subscription) {
			seen.push(x(sample));
			subscription.close();
		}
	})();
	await clock.drive(done);
	expect(seen).toEqual([1]);

	// A group that stalls after its first frame.
	track.appendGroup({ timestamp: Time.Timestamp.fromMicros(2_000), payload: frame(4) });
	const stalled = robot.subscribe("/odom");
	const reading = collect(stalled);
	await settle();
	expect(reading.seen.map(x)).toEqual([4]);
	stalled.close();
	await clock.drive(reading.done);
});

test("a restart is noticed while the old process's catalog is stalled", async () => {
	const { table, fake, robot, settle } = await setup();
	fake.stallCatalog();
	await settle();
	const next = new FakeRobot(core, table, { identity: "robot-2", catalog: catalog("best_effort") });
	cleanup.push(() => next.stop());
	await clock.advance(Duration.secs(2));
	expect(robot.catalog.peek()?.topics[0].qos_profile).toBe("best_effort");
	expect(robot.lease.peek()?.broadcast_identity).toBe("robot-2");
});

test("a transient_local topic gives each retained sample once", async () => {
	const { fake, robot, settle } = await setup("reliable_transient_local");
	const track = fake.topic(core, "/odom");
	write(track, 1_000, 1, 2);
	await settle();
	const { seen } = collect(robot.subscribe("/odom"));
	await settle();
	write(track, 2_000, 1, 2, 3);
	await settle();
	// A publisher said 3 again.
	write(track, 3_000, 1, 2, 3);
	await settle();
	expect(seen.map(x)).toEqual([1, 2, 3, 3]);
});

test("samples that differ in one or two bits are told apart", () => {
	const base = new Uint8Array(67).map((_, index) => index * 37);
	const flipped = (...bits: number[]) => {
		const payload = base.slice();
		for (const bit of bits) payload[bit >> 3] ^= 1 << (bit & 7);
		return payload;
	};
	const payloads = [base];
	for (let bit = 0; bit < base.length * 8; bit++) payloads.push(flipped(bit));
	// The top bits of two words, such as the signs of two floats, are what a weak hash cancels out.
	for (let first = 31; first < 512; first += 32) {
		for (let second = first + 32; second < 512; second += 32) payloads.push(flipped(first, second));
	}
	// Each is new to an empty snapshot only if no payload before it had the same key.
	const previous = new SnapshotDiff();
	for (const payload of payloads) expect(previous.push({ stamp: 0n, payload })).toBe(true);
	previous.finish();
	for (const payload of payloads) expect(previous.push({ stamp: 0n, payload })).toBe(false);
	// Two payloads under one key would have counted as two of the first, and let it repeat.
	for (const payload of payloads) expect(previous.push({ stamp: 0n, payload })).toBe(true);
});

test("retained samples are told apart by content and count", () => {
	const diff = new SnapshotDiff();
	const push = (...values: number[]) =>
		values.filter((value, index) => diff.push({ stamp: BigInt(index), payload: Uint8Array.of(value) }));
	expect(push(1, 1, 2)).toEqual([1, 1, 2]);
	expect(diff.finish()).toBeUndefined();
	expect(push(1, 2, 2)).toEqual([2]);
	expect(diff.finish()).toBeUndefined();
	expect(push(2, 2)).toEqual([]);
	expect(diff.finish()?.payload).toEqual(Uint8Array.of(2));
	// What a cut group did not reach is still known.
	expect(push(2)).toEqual([]);
	expect(diff.abandon()).toBeUndefined();
	expect(push(2, 2, 3)).toEqual([3]);
	expect(() => {
		for (let index = 0; index < 5000; index++) diff.push({ stamp: 0n, payload: Uint8Array.of(1) });
	}).toThrow(RangeError);
});

test("multi-block, multi-stride, and 10 MiB single-bit mutations are told apart", () => {
	// Spans three full 64-byte blocks plus a 3-byte tail.
	const base = new Uint8Array(195).map((_, index) => (index * 37 + 11) & 0xff);
	const flipped = (...bits: number[]) => {
		const payload = base.slice();
		for (const bit of bits) payload[bit >> 3] ^= 1 << (bit & 7);
		return payload;
	};
	const payloads: Uint8Array[] = [base];
	for (let bit = 0; bit < base.length * 8; bit++) payloads.push(flipped(bit));
	// Top-bit pairs across 4-, 16-, 32-, and 64-byte strides across 4 full blocks.
	const strideBase = new Uint8Array(256).map((_, index) => (index * 53 + 7) & 0xff);
	payloads.push(strideBase);
	for (let first = 31; first < strideBase.length * 8; first += 32) {
		for (const stride of [32, 128, 256, 512]) {
			const second = first + stride;
			if (second >= strideBase.length * 8) continue;
			const payload = strideBase.slice();
			payload[first >> 3] ^= 1 << (first & 7);
			payload[second >> 3] ^= 1 << (second & 7);
			payloads.push(payload);
		}
	}
	// Zero-filled payloads of distinct lengths must all differ.
	for (let length = 0; length <= 130; length++) payloads.push(new Uint8Array(length));

	const diff = new SnapshotDiff();
	for (const payload of payloads) expect(diff.push({ stamp: 0n, payload })).toBe(true);
	diff.finish();
	for (const payload of payloads) expect(diff.push({ stamp: 0n, payload })).toBe(false);
	for (const payload of payloads) expect(diff.push({ stamp: 0n, payload })).toBe(true);

	// Single-bit flips anywhere in a 10 MiB latched payload must never collide.
	const size = 10 * 1024 * 1024;
	const map = new Uint8Array(size);
	for (let i = 0; i < size; i += 4096) map[i] = (i * 29 + 3) & 0xff;
	const large = new SnapshotDiff();
	expect(large.push({ stamp: 1n, payload: map })).toBe(true);
	large.finish();
	expect(large.push({ stamp: 2n, payload: map })).toBe(false);
	for (const byteOffset of [0, 63, 64, 4096, 5 * 1024 * 1024 + 17, size - 1]) {
		const mutated = map.slice();
		mutated[byteOffset] ^= 0x80;
		expect(large.push({ stamp: 3n, payload: mutated })).toBe(true);
	}
	large.finish();
});

test("aligned and misaligned Uint8Array slices produce identical fingerprints", () => {
	const lengths = [0, 1, 2, 3, 4, 15, 16, 63, 64, 65, 127, 128, 129, 4095, 4096, 4097, 8259];
	for (const length of lengths) {
		const aligned = new Uint8Array(length);
		for (let i = 0; i < length; i++) aligned[i] = (i * 41 + 19) & 0xff;
		for (const byteOffset of [1, 2, 3]) {
			const diff = new SnapshotDiff();
			expect(diff.push({ stamp: 1n, payload: aligned })).toBe(true);
			diff.finish();
			const backing = new Uint8Array(length + 4);
			backing.fill(0xa5);
			backing.set(aligned, byteOffset);
			const slice = backing.subarray(byteOffset, byteOffset + length);
			expect(diff.push({ stamp: 2n, payload: slice })).toBe(false);
			if (length > 0) {
				const mutated = backing.slice();
				mutated[byteOffset + (length >> 1)] ^= 1 << byteOffset;
				expect(diff.push({ stamp: 3n, payload: mutated.subarray(byteOffset, byteOffset + length) })).toBe(true);
			}
			diff.finish();
		}
	}
});

test("SnapshotDiff matches an exact byte-multiset reference across multi-writer histories", () => {
	const hexOf = (bytes: Uint8Array) => Buffer.from(bytes).toString("hex");
	class ExactSnapshotDiff {
		previous = new Map<string, number>();
		current = new Map<string, number>();
		fresh = false;
		last?: Uint8Array;
		push(payload: Uint8Array): boolean {
			const key = hexOf(payload);
			const count = (this.current.get(key) ?? 0) + 1;
			this.current.set(key, count);
			const isFresh = count > (this.previous.get(key) ?? 0);
			this.fresh ||= isFresh;
			this.last = payload;
			return isFresh;
		}
		finish(): Uint8Array | undefined {
			const repeated = this.fresh ? undefined : this.last;
			this.previous = this.current;
			this.current = new Map();
			this.fresh = false;
			this.last = undefined;
			return repeated;
		}
		abandon(): void {
			for (const [key, count] of this.current) {
				this.previous.set(key, Math.max(count, this.previous.get(key) ?? 0));
			}
			this.current = new Map();
			this.fresh = false;
			this.last = undefined;
		}
	}

	const payloadPool = Array.from({ length: 12 }, (_, id) => {
		const len = id === 0 ? 0 : id * 19 + 3;
		return new Uint8Array(len).map((_, i) => (id * 31 + i * 17) & 0xff);
	});
	const groupArb = fc.record({
		frames: fc.array(
			fc.record({
				id: fc.integer({ min: 0, max: payloadPool.length - 1 }),
				offset: fc.integer({ min: 0, max: 3 }),
			}),
			{ minLength: 0, maxLength: 10 },
		),
		abandoned: fc.boolean(),
	});

	fc.assert(
		fc.property(fc.array(groupArb, { minLength: 1, maxLength: 20 }), (groups) => {
			const actual = new SnapshotDiff();
			const expected = new ExactSnapshotDiff();
			for (const group of groups) {
				for (let index = 0; index < group.frames.length; index++) {
					const { id, offset } = group.frames[index];
					const src = payloadPool[id];
					const backing = new Uint8Array(src.length + 4);
					backing.set(src, offset);
					const payload = backing.subarray(offset, offset + src.length);
					expect(actual.push({ stamp: BigInt(index), payload })).toBe(expected.push(payload));
				}
				if (group.abandoned) {
					expect(actual.abandon()).toBeUndefined();
					expected.abandon();
				} else {
					const actualRepeated = actual.finish()?.payload;
					const expectedRepeated = expected.finish();
					expect(actualRepeated ? hexOf(actualRepeated) : undefined).toBe(
						expectedRepeated ? hexOf(expectedRepeated) : undefined,
					);
				}
			}
		}),
		{ numRuns: 200 },
	);
});
