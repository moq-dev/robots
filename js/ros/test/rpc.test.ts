import { afterEach, beforeEach, expect, test } from "bun:test";
import { Duration, type Installed, sleep } from "@moq/clock";
import { Manual } from "@moq/clock/test";
import { type Origin, Path, Time, type Track } from "@moq/net";
import { Signal } from "@moq/signals";
import type { CatalogType } from "../src/catalog.js";
import { Core } from "../src/core.js";
import { Robot, RpcError } from "../src/index.js";
import { MessageType } from "../src/message.js";
import { decodeFrame, encodeFrame, type RpcFrame } from "../src/mrpc.js";
import { catalogOf, connection, FakeRobot } from "./fake.js";

const core = await Core.load();

/** A type with one `int32 value` field. */
const typeOf = (type_name: string): CatalogType => ({
	type_name,
	type_hash: core.hash(type_name, "int32 value\n", ""),
	definition: {
		type_description: {
			type_name,
			fields: [{ name: "value", type: { type_id: 6, capacity: 0, string_capacity: 0, nested_type_name: "" } }],
		},
		referenced_type_descriptions: [],
	},
});
const [goal, result, feedback] = ["Goal", "Result", "Feedback"].map((name) => typeOf(`example/action/Move_${name}`));
const catalog = catalogOf({
	actions: [
		{
			name: "/move",
			goal_type: goal.type_name,
			goal_hash: goal.type_hash,
			result_type: result.type_name,
			result_hash: result.type_hash,
			feedback_type: feedback.type_name,
			feedback_hash: feedback.type_hash,
		},
	],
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

type Write = (frame: Partial<RpcFrame> & Pick<RpcFrame, "kind">) => void;

/**
 * Serve `/move` as the robot's side of `moq-socket`, and hand each dial to `answer`. A robot answers for a track that
 * it hasn't created yet, which a local broadcast can't, so the returned table creates each one as it is asked for.
 */
function serve(table: Origin.Producer, answer: (write: Write, track: Track.Producer) => Promise<void>): Origin.Table {
	const root = core.actionPath("", "/move");
	const path = Path.from(root, ".server/robot/0123456789abcdef");
	const route = table.route(path, { hidden: true });
	route.announce();
	cleanup.push(() => route.close());

	const accept = async (track: Track.Producer, name: string) => {
		const calling = table.request(Path.from(root, ".client", name.split("/")[1]));
		const client = await calling.broadcast();
		const request = await client.track(name).subscribe().ordered().readFrame();
		if (!request) throw new Error("the callback is empty");
		const { fence, typeHash } = decodeFrame(request.payload);
		const timestamp = Time.Timestamp.unscaled(0);
		let group: ReturnType<Track.Producer["appendGroup"]> | undefined;
		await answer((frame) => {
			const payload = encodeFrame({ typeHash, fence, payload: new Uint8Array(), ...frame });
			if (group) group.writeFrame({ timestamp, payload });
			else group = track.appendGroup({ timestamp, payload });
		}, track);
		calling.close();
	};
	const server = {
		track: (name: string) => {
			const track = route.broadcast.createTrack(name, { timescale: null, maxAge: null });
			if (!track) throw new Error("dialed twice");
			void accept(track, name);
			// The producer deliberately leaves the answer open. Every consumer must be done before teardown.
			const response = route.broadcast.track(name);
			return {
				subscribe(options: Track.Subscription) {
					const input = response.subscribe(options).ordered();
					return {
						ordered: () => ({
							close: () => input.close(),
							async nextGroup() {
								const group = await input.nextGroup();
								if (group) cleanup.push(() => expect(group.done).toBe(true));
								return group;
							},
						}),
					};
				},
			};
		},
	};
	return new Proxy(table, {
		get: (target, key) => {
			if (key === "request") return () => ({ broadcast: async () => server, close: () => {} });
			const value = Reflect.get(target, key, target);
			return typeof value === "function" ? value.bind(target) : value;
		},
	});
}

async function setup(answer?: Parameters<typeof serve>[1]) {
	const { origin, table } = connection();
	const fake = new FakeRobot(core, table, { catalog, schemas: [goal, result, feedback] });
	const robot = await Robot.connect({
		connection: { origin: answer ? new Signal<Origin.Table | undefined>(serve(table, answer)) : origin },
	});
	cleanup.push(
		() => fake.stop(),
		() => robot.close(),
	);
	await clock.advance(Duration.millis(1));
	return robot;
}

const code = (work: Promise<unknown>) =>
	clock.drive(
		work.then(
			(value) => value,
			(error) => (error instanceof RpcError ? error.code : error),
		),
	);

test("a refusal long after the handshake keeps its own code", async () => {
	const robot = await setup(async (write) => {
		write({ kind: "ActionAccepted" });
		await sleep(Duration.secs(60));
		write({ kind: "Status", status: { code: "MALFORMED", message: "lost the action server" } });
	});
	expect(await code(robot.sendAction("/move", { value: 1 }))).toBe("MALFORMED");
});

test("the answer group closes even when the robot stalls after accepting a goal", async () => {
	const robot = await setup(async (write) => {
		write({ kind: "ActionAccepted" });
	});
	expect(await code(robot.sendAction("/move", { value: 1 }))).toBe("TIMEOUT");
});

test("a robot that never takes the call times out with the handshake", async () => {
	const robot = await setup();
	const started = clock.now();
	expect(await code(robot.sendAction("/move", { value: 1 }))).toBe("TIMEOUT");
	expect(clock.now().since(started).asSecs()).toBeLessThan(16);
});

test("closing the robot inside onFeedback ends the call, and nothing fails unhandled after it", async () => {
	const unhandled: unknown[] = [];
	const onUnhandled = (error: unknown) => unhandled.push(error);
	process.on("unhandledRejection", onUnhandled);
	cleanup.push(() => process.off("unhandledRejection", onUnhandled));
	const payload = new MessageType(core, feedback).encode({ value: 7 });
	const robot = await setup(async (write, track) => {
		write({ kind: "ActionAccepted" });
		write({ kind: "ActionFeedback", typeHash: feedback.type_hash, payload });
		await sleep(Duration.secs(1));
		track.close();
	});
	const seen: unknown[] = [];
	const onFeedback = (value: unknown) => {
		seen.push(value);
		void robot.close();
	};
	expect(await code(robot.sendAction("/move", { value: 1 }, { onFeedback }))).toBe("CLOSED");
	expect(seen).toEqual([{ value: 7 }]);
	await clock.advance(Duration.secs(5));
	expect(unhandled).toEqual([]);
});
