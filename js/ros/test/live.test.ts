/** The SDK against a real `moq-relay`, a real `moq-ros up`, and a real ROS 2 node. Run it with `just test-js-ros`. */
import { afterAll, beforeAll, expect, test } from "bun:test";
import type { Getter } from "@moq/signals";
import { type Camera, discoverFleet, Robot, RpcError } from "../src/index.js";
import { Rig } from "./rig.js";

let rig: Rig;
let robot: Robot;

beforeAll(async () => {
	rig = await Rig.start();
	robot = await Robot.connect({ url: rig.url });
});
afterAll(async () => {
	await robot?.close();
	await rig?.stop();
});

/** Wait for a signal to hold what `find` looks for. The test's own timeout bounds it. */
async function seen<T, R>(signal: Getter<T>, find: (value: T) => R | undefined | false): Promise<R> {
	for (;;) {
		const value = signal.peek();
		const found = find(value);
		if (found) return found;
		if (signal.peek() === value) await signal.changed();
	}
}

const failure = async (work: Promise<unknown>) => {
	const error = await work.then(
		() => undefined,
		(error) => error,
	);
	expect(error).toBeInstanceOf(RpcError);
	return error as RpcError;
};
const all = (catalog: ReturnType<Robot["catalog"]["peek"]>) =>
	catalog && catalog.topics.length >= 3 && catalog.services.length > 0 && catalog.actions.length > 0 && catalog;

test("discovers the robot and its catalog", async () => {
	const catalog = await seen(robot.catalog, all);
	expect(catalog.topics.map((topic) => topic.name)).toEqual(expect.arrayContaining(["/chatter", "/cloud", "/state"]));
	expect(catalog.services.map((service) => service.name)).toContain("/arm");
	expect(catalog.actions.map((action) => action.name)).toContain("/count");
	expect(robot.cameras.peek()).toEqual([] as Camera[]);
	expect(robot.jsonSchema("std_msgs/msg/String")).toMatchObject({ properties: { data: { type: "string" } } });

	const listed = await Robot.connect({ url: rig.url });
	await seen(listed.online, (online) => online);
	await listed.close();
	await listed.close();
});

test("decodes live CDR, with byte fields as views of the received frame", async () => {
	const said: string[] = [];
	for await (const { value } of robot.subscribe<{ data: string }>("/chatter")) {
		said.push(value.data);
		if (said.length === 3) break;
	}
	const first = Number(said[0].split(" ")[1]);
	expect(said).toEqual([0, 1, 2].map((step) => `hello ${first + step}`));

	for await (const { value, raw } of robot.subscribe<{ data: Uint8Array }>("/cloud", { rawBytes: true })) {
		expect(value.data).toEqual(Uint8Array.from({ length: 24 }, (_, index) => index));
		expect(value.data.buffer).toBe(raw?.buffer as ArrayBuffer);
		break;
	}
	const state = robot.subscribe<{ data: string }>("/state");
	expect(await seen(state.latest, (sample) => sample?.value.data)).toBe("ready");
	state.close();
});

test("drives the robot, which then only takes the operator's calls", async () => {
	const teleop = robot.teleop({ commandPath: ".ros/cmd/rank-5/alice" });
	const epoch = await teleop.claim();
	expect(robot.lease.peek()).toMatchObject({ lease_epoch: epoch, rank: 5 });
	teleop.send({ linear: { x: 0.25, y: 0, z: 0 }, angular: { x: 0, y: 0, z: -1 } });
	const moved = await rig.until((events) =>
		events.find((event) => (event.cmd_vel as { linear: { x: number } } | undefined)?.linear.x === 0.25),
	);
	expect(moved.cmd_vel).toMatchObject({ angular: { z: -1 } });
	expect(await robot.callService<{ message: string }>("/arm", { data: true })).toMatchObject({ message: "armed" });

	const other = await Robot.connect({ url: rig.url, operatorId: "mallory" });
	await seen(other.catalog, all);
	expect((await failure(other.callService("/arm", { data: false }))).code).toBe("LEASE_HELD");
	await other.close();

	await teleop.estop();
	expect((await failure(robot.callService("/arm", { data: false }))).code).toBe("ESTOP_ACTIVE");
	await teleop.clearEstop();
	await teleop.claim();
	await teleop.close();
	expect(robot.lease.peek()).toMatchObject({ owner: 0n, estop: false });
	// The release stopped the robot.
	expect(rig.events.findLast((event) => event.cmd_vel)?.cmd_vel).toMatchObject({ linear: { x: 0 } });
	expect(rig.events.filter((event) => event.arm !== undefined).map((event) => event.arm)).toEqual([true]);
});

test("calls services at once, and refuses what the catalog or the fence rules out", async () => {
	const answers = await Promise.all(
		Array.from({ length: 12 }, (_, index) =>
			robot.callService<{ success: boolean; message: string }>("/arm", { data: index % 2 === 0 }),
		),
	);
	expect(answers.map((answer) => answer.message)).toEqual(
		Array.from({ length: 12 }, (_, index) => (index % 2 === 0 ? "armed" : "safe")),
	);
	const arms = () => rig.events.filter((event) => event.arm !== undefined).length;
	const before = arms();
	expect((await failure(robot.callService("/nope", {}))).code).toBe("UNKNOWN_SERVICE");
	const stale = await failure(robot.callService("/arm", { data: true }, { expectedLeaseEpoch: 999n }));
	expect(stale.code).toBe("STALE_FENCE");
	expect(stale.lease?.lease_epoch).toBe(robot.lease.peek()?.lease_epoch as bigint);
	const old = await failure(robot.callService("/arm", { data: true }, { expectedBroadcastIdentity: "old" }));
	expect(old.code).toBe("ROBOT_RESTARTED");
	const reason = new Error("never mind");
	expect(
		await robot.callService("/arm", { data: true }, { signal: AbortSignal.abort(reason) }).catch((error) => error),
	).toBe(reason);
	expect(arms()).toBe(before);
});

test("two handles on one connection can call as one operator at once", async () => {
	const { Connection } = await import("@moq/net");
	const connection = new Connection({ url: new URL(rig.url) });
	const handles = await Promise.all([1, 2].map(() => Robot.connect({ connection, operatorId: "shared" })));
	const answers = await Promise.all(
		Array.from({ length: 8 }, (_, index) =>
			handles[index % 2].callService<{ message: string }>("/arm", { data: index < 4 }),
		),
	);
	expect(answers.map((answer) => answer.message)).toEqual([...Array(4).fill("armed"), ...Array(4).fill("safe")]);
	await Promise.all(handles.map((handle) => handle.close()));
	connection.close();
});

test("a relay that the first dial does not reach is an error", async () => {
	// Nothing listens on a port that was just given back.
	const server = Bun.serve({ port: 0, fetch: () => new Response() });
	const { port } = server;
	await server.stop(true);
	const lost = await Robot.connect({ url: `http://127.0.0.1:${port}/` });
	expect(await seen(lost.error, (error) => error)).toBeInstanceOf(Error);
	expect(lost.online.peek()).toBe(false);
	await lost.close();
});

test("streams action feedback, and an abort cancels the goal on the robot", async () => {
	const counted: number[] = [];
	const onFeedback = (feedback: unknown) => void counted.push((feedback as { current: number }).current);
	expect(await robot.sendAction("/count", { target: 4 }, { onFeedback })).toMatchObject({ total: 4 });
	expect(counted).toEqual([1, 2, 3, 4]);

	// Two goals at once, of which only one is cancelled.
	const abort = new AbortController();
	const reason = new Error("far enough");
	const [cancelled, finished] = await Promise.allSettled([
		robot.sendAction(
			"/count",
			{ target: 1_000_000 },
			{
				signal: abort.signal,
				onFeedback: (feedback) => (feedback as { current: number }).current === 3 && abort.abort(reason),
			},
		),
		robot.sendAction("/count", { target: 10 }),
	]);
	expect(cancelled).toMatchObject({ status: "rejected", reason });
	expect(finished).toMatchObject({ status: "fulfilled", value: { total: 10 } });
	await rig.until((events) => events.find((event) => event.cancel !== undefined));
	expect(rig.events.filter((event) => event.cancel !== undefined)).toHaveLength(1);

	expect((await failure(robot.sendAction("/count", { target: 0 }))).code).toBe("REJECTED");
	const aborted = await failure(robot.sendAction("/count", { target: -1 }));
	expect(aborted.code).toBe("ABORTED");
	expect(aborted.result).toBeDefined();
});

test("follows the robot through a crash, which ends control for good", async () => {
	const teleop = robot.teleop({ commandPath: ".ros/cmd/rank-5/alice" });
	await teleop.claim();
	const before = robot.lease.peek()?.broadcast_identity;
	const chatter = robot.subscribe<{ data: string }>("/chatter");
	const samples = chatter[Symbol.asyncIterator]();
	await samples.next();
	const pending = failure(robot.sendAction("/count", { target: 1_000_000 }));
	await rig.until((events) => events.findLast((event) => event.goal !== undefined));

	await rig.restartBridge();
	const lease = await seen(robot.lease, (lease) => lease && lease.broadcast_identity !== before && lease);
	expect((await pending).code).toBe("DISCONNECTED");
	expect(teleop.status.peek()).toBe("idle");
	await seen(robot.catalog, all);
	// What the relay kept of the old session claims nothing, and the samples go on.
	for (let read = 0; read < 50; read++) {
		const { value } = await samples.next();
		if (!value) throw new Error("the subscription ended");
		if (Number(value.value.data.split(" ")[1]) % 5 === 0 && read > 10) break;
	}
	expect(robot.lease.peek()).toEqual(lease);
	expect(lease).toMatchObject({ owner: 0n, estop: false });
	await teleop.claim();
	await teleop.close();
	chatter.close();
}, 30_000);

test("discoverFleet lists the live robot over a borrowed connection that stays open", async () => {
	const { Connection } = await import("@moq/net");
	const connection = new Connection({ url: new URL(rig.url) });
	const fleet = discoverFleet(connection);
	await seen(fleet.robots, (robots) => robots.get("")?.online);
	const borrowed = await Robot.connect({ connection });
	await seen(borrowed.catalog, all);
	await borrowed.close();
	fleet.close();
	const again = await Robot.connect({ connection });
	expect(await again.callService<{ message: string }>("/arm", { data: false }).catch(String)).toBeDefined();
	await again.close();
	connection.close();
});
