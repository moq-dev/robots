import { afterEach, expect, test } from "bun:test";
import { Path } from "@moq/net";
import { Signal } from "@moq/signals";
import { Core } from "../src/core.js";
import { discoverFleet, type Fleet, MAX_FLEET, Robot } from "../src/index.js";
import { catalogOf, connection, FakeRobot } from "./fake.js";

const core = await Core.load();
const cleanup: (() => unknown)[] = [];
afterEach(async () => {
	for (const run of cleanup.splice(0).reverse()) await run();
});

/** Let every signal and announcement already sent arrive. Nothing here waits on a clock. */
const settle = () => new Promise<void>((resolve) => setImmediate(resolve));
const roster = (fleet: Fleet) =>
	[...fleet.robots.peek().values()].map(({ prefix, name, online }) => [prefix, name, online]).sort();

test("lists the robots under a prefix, and remembers the ones that leave", async () => {
	const { origin, table } = connection();
	const first = new FakeRobot(core, table, { prefix: "fleet/a" });
	const nested = new FakeRobot(core, table, { prefix: "fleet/site/b" });
	const other = new FakeRobot(core, table, { prefix: "elsewhere/c" });
	const fleet = discoverFleet({ origin }, "fleet");
	cleanup.push(
		() => fleet.close(),
		() => nested.stop(),
		() => other.stop(),
	);
	table.route(Path.from("fleet/a/cam/front.hang")).announce();
	await settle();
	expect(roster(fleet)).toEqual([
		["fleet/a", "a", true],
		["fleet/site/b", "site/b", true],
	]);
	expect(fleet.synced.peek()).toBe(true);
	first.stop();
	await settle();
	expect(roster(fleet)[0]).toEqual(["fleet/a", "a", false]);
	expect(roster(fleet)[1]).toEqual(["fleet/site/b", "site/b", true]);

	origin.set(undefined);
	await settle();
	expect(roster(fleet).map(([, , online]) => online)).toEqual([false, false]);
	expect(fleet.synced.peek()).toBe(false);
	origin.set(table);
	await settle();
	expect(roster(fleet).map(([, , online]) => online)).toEqual([false, true]);
	fleet.close();
	fleet.close();
	expect(table.closed.peek()).toBeUndefined();
});

test("a robot at the prefix itself has an empty name", async () => {
	const { origin, table } = connection();
	const robot = new FakeRobot(core, table, { prefix: "r1" });
	const [fleet, all] = [discoverFleet({ origin }, "r1"), discoverFleet({ origin })];
	cleanup.push(
		() => robot.stop(),
		() => fleet.close(),
		() => all.close(),
	);
	await settle();
	expect(roster(fleet)).toEqual([["r1", "", true]]);
	expect(roster(all)).toEqual([["r1", "r1", true]]);
});

test("a peer can't grow the roster past its bound", async () => {
	const { origin, table } = connection();
	const fleet = discoverFleet({ origin });
	cleanup.push(() => fleet.close());
	const routes = Array.from({ length: MAX_FLEET + 10 }, (_, index) => {
		const route = table.route(Path.from(`r${index}/ros`));
		route.announce();
		return route;
	});
	while (!fleet.truncated.peek()) await fleet.truncated.changed();
	await settle();
	expect(fleet.robots.peek().size).toBe(MAX_FLEET);
	// One that left makes room for the next.
	routes[0].close();
	await settle();
	table.route(Path.from("late/ros")).announce();
	await settle();
	expect(fleet.robots.peek().size).toBe(MAX_FLEET);
	expect(fleet.robots.peek().get("late")?.online).toBe(true);
	expect(fleet.robots.peek().has("r0")).toBe(false);
});

test("cameras are the listed and the announced broadcasts beside the robot", async () => {
	const { origin, table } = connection();
	const fake = new FakeRobot(core, table, {
		prefix: "r1",
		catalog: catalogOf({
			cameras: [
				{ name: "front", track: "cam/front.hang", source_kind: "device", source: "/dev/video0" },
				{ name: "rear", track: "/cam/rear.hang" },
			],
			audio: [{ name: "mic", track: "cam/mic.hang" }],
		}),
	});
	for (const name of ["front", "mic", "%2Fwrist%2Fimage"]) table.route(Path.from(`r1/cam/${name}.hang`)).announce();
	table.route(Path.from("r1/cam/other")).announce();
	const robot = await Robot.connect({ connection: { origin }, prefix: "r1" });
	cleanup.push(
		() => robot.close(),
		() => fake.stop(),
	);
	await settle();
	expect(robot.cameras.peek()).toMatchObject([
		{ path: "r1/cam/%2Fwrist%2Fimage.hang", name: "/wrist/image", online: true },
		{ path: "r1/cam/front.hang", name: "front", online: true, info: { source: "/dev/video0" } },
		{ path: "r1/cam/rear.hang", name: "rear", online: false },
	]);
});

test("connecting takes exactly one of a url and a connection", async () => {
	const { origin } = connection();
	const wrong: unknown[] = [
		{},
		{ url: "https://x.test", connection: { origin } },
		{ connection: { origin }, token: "t" },
		{ connection: { origin }, tokens: ["t"] },
		{ connection: { origin }, tokens: new Signal(["t"]) },
		{ url: "https://x.test", token: "t", tokens: ["t"] },
	];
	for (const options of wrong) {
		expect(
			await Robot.connect(options as Parameters<typeof Robot.connect>[0]).then(
				() => undefined,
				(error) => error,
			),
		).toBeInstanceOf(TypeError);
	}
});

test("connecting accepts a reactive Signal of tokens without throwing", async () => {
	const tokens = new Signal<readonly string[]>(["jwt-initial"]);
	const robot = await Robot.connect({ url: "https://127.0.0.1:1/bot", tokens } as Parameters<typeof Robot.connect>[0]);
	try {
		tokens.set(["jwt-rotated"]);
		expect(robot.prefix).toBe("");
	} finally {
		await robot.close();
	}
});
