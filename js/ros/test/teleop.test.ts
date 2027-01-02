import { afterEach, beforeEach, expect, test } from "bun:test";
import { Duration, type Installed } from "@moq/clock";
import { Manual } from "@moq/clock/test";
import fc from "fast-check";
import { Core } from "../src/core.js";
import { Robot, type Teleop, TeleopError } from "../src/index.js";
import { type Lease, operatorKey } from "../src/lease.js";
import { MessageType, TWIST } from "../src/message.js";
import { type LeaseCommand, type TeleopEvent, type TeleopState, teleopStep } from "../src/teleop.js";
import { connection, FakeRobot, Kernel } from "./fake.js";

const core = await Core.load();
const ALICE = ".ros/cmd/rank-5/alice";
const BOB = ".ros/cmd/rank-7/bob";
const CAROL = ".ros/cmd/rank-3/carol";
const TTL = 300;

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

async function setup(options: ConstructorParameters<typeof FakeRobot>[2] = {}) {
	const { origin, table } = connection();
	const fake = new FakeRobot(core, table, { commands: [ALICE, BOB, CAROL], ttl: BigInt(TTL), ...options });
	const robot = await Robot.connect({ connection: { origin } });
	cleanup.push(
		() => fake.stop(),
		() => robot.close(),
	);
	const settle = () => clock.advance(Duration.millis(1));
	await settle();
	return { origin, table, fake, robot, settle };
}

const twist = (x: number) => ({ linear: { x, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } });

/** The code that a request fails with. */
async function refusal(work: Promise<unknown>): Promise<string> {
	const error = await clock.drive(
		work.then(
			() => undefined,
			(error) => error,
		),
	);
	expect(error).toBeInstanceOf(TeleopError);
	return (error as TeleopError).code;
}

const kinds = (fake: FakeRobot, operator = "alice") =>
	fake.commands.filter((command) => command.operator === operator).map((command) => command.kind);

test("opening a session takes nothing, and a claim is active only once the robot echoes it", async () => {
	const { fake, robot, settle } = await setup();
	const teleop = robot.teleop({ commandPath: ALICE });
	await settle();
	expect(teleop.status.peek()).toBe("idle");
	expect(fake.commands).toEqual([]);
	expect(() => teleop.send(twist(1))).toThrow(TeleopError);

	const claim = teleop.claim();
	expect(await clock.drive(claim)).toBe(1n);
	expect(teleop.status.peek()).toBe("active");
	expect(robot.lease.peek()).toMatchObject({ owner: operatorKey("alice"), rank: 5, lease_epoch: 1n });
	expect(fake.commands[0].grant_id).toBeGreaterThan(0n);
	expect(fake.commands[0]).toEqual({
		kind: "claim",
		grant_id: fake.kernel.state.grant_id,
		expected_broadcast_identity: fake.identity,
		expected_lease_epoch: 0n,
		operator: "alice",
		rank: 5,
	});

	teleop.send(twist(0.5));
	await settle();
	expect(fake.motion).toHaveLength(1);
	expect(fake.motion[0]).toMatchObject({ operator: "alice", epoch: 1n, admitted: true });
	expect(new MessageType(core, TWIST).decode(fake.motion[0].cdr)).toEqual(twist(0.5));
});

test("heartbeats hold the lease for as long as the session lives, three to a TTL", async () => {
	const { fake, robot } = await setup();
	const teleop = robot.teleop({ commandPath: ALICE });
	await clock.drive(teleop.claim());
	await clock.advance(Duration.millis(10 * TTL));
	expect(teleop.status.peek()).toBe("active");
	expect(kinds(fake).filter((kind) => kind === "heartbeat")).toHaveLength(31);
	expect(new Set(fake.commands.slice(1).map((command) => command.expected_lease_epoch))).toEqual(new Set([1n]));
	expect(fake.kernel.state).toMatchObject({ lease_epoch: 1n, estop: false });
});

test("a frozen page trips the dead-man, and control never comes back by itself", async () => {
	const { fake, robot } = await setup();
	const teleop = robot.teleop({ commandPath: ALICE });
	await clock.drive(teleop.claim());
	// The robot's clock goes on while this realm's timers don't fire.
	clock.jump(Duration.millis(2 * TTL));
	fake.kernel.tick(BigInt(3 * TTL));
	fake.publishLease();
	await clock.advance(Duration.millis(5 * TTL));
	expect(fake.kernel.state).toMatchObject({ estop: true, estop_rank: 5, owner: 0n });
	expect(teleop.status.peek()).toBe("idle");
	expect(teleop.reason.peek()?.code).toBe("ESTOP_ACTIVE");
	expect(() => teleop.send(twist(1))).toThrow(TeleopError);
	expect(kinds(fake).filter((kind) => kind === "claim")).toHaveLength(1);
});

test("handover: a higher rank takes over, and an equal or lower one is refused", async () => {
	const { fake, robot, settle } = await setup();
	const alice = robot.teleop({ commandPath: ALICE });
	const bob = robot.teleop({ commandPath: BOB });
	const carol = robot.teleop({ commandPath: CAROL });
	await clock.drive(alice.claim());
	expect(await refusal(carol.claim())).toBe("LEASE_HELD");
	expect(kinds(fake, "carol")).toEqual([]);

	const stops = fake.kernel.stops;
	expect(await clock.drive(bob.claim())).toBe(2n);
	expect(fake.kernel.stops).toBe(stops + 1);
	await settle();
	expect(alice.status.peek()).toBe("idle");
	expect(alice.reason.peek()?.code).toBe("LEASE_LOST");
	expect(() => alice.send(twist(1))).toThrow(TeleopError);
	bob.send(twist(1));
	await settle();
	expect(fake.motion.map(({ operator, admitted }) => [operator, admitted])).toEqual([["bob", true]]);
});

test("maxRank lowers the rank and never raises it", async () => {
	const { robot } = await setup();
	const lowered = robot.teleop({ commandPath: BOB, maxRank: 3 });
	expect(lowered).toMatchObject({ rank: 3, commandPath: ".ros/cmd/rank-3/bob", operator: "bob" });
	const raised = robot.teleop({ commandPath: BOB, maxRank: 255 });
	expect(raised).toMatchObject({ rank: 7, commandPath: BOB });
	expect(robot.teleop({ commandPath: ALICE, maxRank: 0 })).toMatchObject({ rank: 0, commandPath: ".ros/cmd/alice" });
	for (const maxRank of [-1, 1.5, 256, Number.NaN]) {
		expect(() => robot.teleop({ commandPath: CAROL, maxRank })).toThrow(RangeError);
	}
});

test("only a command path under the robot, open once, makes a session", async () => {
	const { robot } = await setup();
	for (const commandPath of [
		"",
		"alice",
		".ros/cmd/",
		"other/.ros/cmd/alice",
		".ros/cmd/rank-999/alice",
		".ros/cmd/a/b/c",
	]) {
		expect(() => robot.teleop({ commandPath })).toThrow(TypeError);
	}
	const first = robot.teleop({ commandPath: ALICE });
	expect(() => robot.teleop({ commandPath: ALICE })).toThrow("already open");
	await clock.drive(first.close());
	robot.teleop({ commandPath: ALICE });
});

test("one operator's sessions at two ranks never take or end each other's grant", async () => {
	const LOW = ".ros/cmd/rank-3/bob";
	const { fake, robot, settle } = await setup({ commands: [BOB, LOW] });
	const high = robot.teleop({ commandPath: BOB });
	const low = robot.teleop({ commandPath: LOW });
	await settle();
	// Both claim from the same epoch, and only one gets it.
	const claims = [high, low].map((teleop) => teleop.claim().catch((error) => error.code));
	const [first, second] = await clock.drive(Promise.all(claims));
	expect([first, second].filter((result) => result === 1n)).toHaveLength(1);
	if (second === 1n) await clock.drive(high.claim());
	expect(fake.kernel.state.owner_rank).toBe(7);
	await settle();
	expect(high.status.peek()).toBe("active");
	expect(low.status.peek()).toBe("idle");

	expect(await refusal(low.claim())).toBe("LEASE_HELD");
	await clock.advance(Duration.secs(10));
	expect(high.status.peek()).toBe("active");
	expect(fake.kernel.state).toMatchObject({ owner: operatorKey("bob"), owner_rank: 7, estop: false });
	await clock.drive(low.close());
	expect(high.status.peek()).toBe("active");
});

test("an E-stop goes out at once while a release waits for its echo, and the handle closes once it is echoed", async () => {
	const { fake, robot, settle } = await setup({ ttl: 60_000n });
	const teleop = robot.teleop({ commandPath: ALICE });
	await clock.drive(teleop.claim());
	const started = clock.now();
	const closing = teleop.close();
	expect(teleop.status.peek()).toBe("closed");
	const stop = teleop.estop();
	expect(teleop.status.peek()).toBe("stopping");
	await clock.drive(Promise.all([stop, closing]));
	expect(clock.now().since(started).asMillis()).toBeLessThan(50);
	expect(fake.kernel.state).toMatchObject({ owner: 0n, estop: true });
	expect(kinds(fake).slice(0, 4)).toEqual(["claim", "heartbeat", "release", "estop"]);
	expect(teleop.status.peek()).toBe("closed");
	expect(await refusal(teleop.estop())).toBe("CLOSED");
	// Its command path is free again. A stop before the close doesn't cut the wait for a release short.
	const reopened = robot.teleop({ commandPath: ALICE });
	await settle();
	await clock.drive(reopened.estop());
	await clock.drive(reopened.clearEstop());
	await clock.drive(reopened.claim());
	await clock.drive(reopened.close());
	expect(fake.kernel.state).toMatchObject({ owner: 0n, estop: false });
});

test("an E-stop sent during a release outlasts the connection, until the session is closed again", async () => {
	const { origin, table, fake, robot } = await setup();
	const teleop = robot.teleop({ commandPath: ALICE });
	await clock.drive(teleop.claim());
	const closing = teleop.close();
	// The link drops before the stop gets out, and stays down for longer than the lease.
	origin.set(undefined);
	const stop = teleop.estop();
	stop.catch(() => {});
	await clock.advance(Duration.secs(10));
	expect(teleop.status.peek()).toBe("stopping");
	expect(kinds(fake)).not.toContain("estop");
	origin.set(table);
	await clock.drive(Promise.all([stop, closing]));
	expect(kinds(fake)).toContain("estop");
	expect(teleop.status.peek()).toBe("closed");

	const next = robot.teleop({ commandPath: ALICE });
	await clock.drive(next.clearEstop());
	await clock.drive(next.claim());
	const release = next.close();
	origin.set(undefined);
	const stopped = next.estop().catch((error) => error.code);
	await clock.advance(Duration.secs(10));
	expect(next.status.peek()).toBe("stopping");
	// An offline robot's TTL counts as 2 seconds.
	const started = clock.now();
	await clock.drive(Promise.all([next.close(), release]));
	expect(clock.now().since(started).asMillis()).toBeLessThanOrEqual(2000);
	expect(await stopped).toBe("CLOSED");
});

test("closing the robot again ends the wait for an E-stop that an offline robot can't echo", async () => {
	const { origin, robot } = await setup();
	const teleop = robot.teleop({ commandPath: ALICE });
	await clock.drive(teleop.claim());
	const closing = robot.close();
	origin.set(undefined);
	const stop = teleop.estop().catch((error) => error.code);
	await clock.advance(Duration.secs(10));
	expect(teleop.status.peek()).toBe("stopping");
	expect(robot.close()).toBe(closing);
	await clock.advance(Duration.secs(3));
	expect(teleop.status.peek()).toBe("closed");
	await clock.drive(closing);
	expect(await stop).toBe("CLOSED");
});

test("closing a lower-rank claim does not stall for ttl_ms when the same operator wins at a higher rank", async () => {
	const LOW = ".ros/cmd/rank-3/bob";
	const { fake, robot, settle } = await setup({ commands: [BOB, LOW], ttl: 10_000n });
	const high = robot.teleop({ commandPath: BOB });
	const low = robot.teleop({ commandPath: LOW });
	await settle();
	const highClaim = high.claim();
	const lowClaim = low.claim().catch((error) => error.code);
	while (low.status.peek() !== "claiming") await Promise.resolve();
	const started = clock.now();
	const closing = low.close();
	await clock.drive(Promise.all([highClaim, closing]));
	expect(await lowClaim).toBe("CLOSED");
	expect(fake.kernel.state).toMatchObject({ owner: operatorKey("bob"), owner_rank: 7, estop: false });
	// Must settle on the higher-rank grant echo, never waiting the 10 s lease TTL.
	expect(clock.now().since(started).asMillis()).toBeLessThan(1000);
});

test("an epoch reset rejects an outstanding claim even before the new identity arrives", () => {
	const lease = { ...new Kernel(300n).snapshot("r"), lease_epoch: 7n };
	const idle: TeleopState = { owner: operatorKey("bob"), rank: 3, status: "idle", lease };
	const pending = teleopStep(idle, { kind: "claim", expected: 7n, grant: 42n });
	const reset = teleopStep(pending.state, { kind: "lease", lease: { ...lease, lease_epoch: 0n } });
	expect(reset.state).toMatchObject({ status: "idle", reason: "ROBOT_RESTARTED" });
	expect(reset.send).toEqual({ kind: "release", grant: 42n });
});

test("a claim that another session of the operator won is not released", () => {
	const lease: Lease = { ...new Kernel(300n).snapshot("r"), owner: 0n };
	const idle: TeleopState = { owner: operatorKey("bob"), rank: 3, status: "idle", lease };
	const claiming = teleopStep(idle, { kind: "claim", grant: 42n }).state;
	const won = { ...lease, owner: idle.owner, rank: 7, lease_epoch: 1n };
	const { state, send } = teleopStep(claiming, { kind: "lease", lease: won });
	expect(state).toMatchObject({ status: "idle", reason: "LEASE_LOST" });
	expect(send).toEqual({ kind: "release", grant: 42n });
});

test("offline, abort, timeout and close before echo can only release this attempt", () => {
	for (const event of [{ kind: "lease" }, { kind: "expire" }, { kind: "close" }] as const) {
		for (const winner of [
			{ rank: 3, grant: 7n },
			{ rank: 3, grant: 8n },
			{ rank: 5, grant: 8n },
		]) {
			const kernel = new Kernel(300n);
			const idle: TeleopState = { owner: operatorKey("bob"), rank: 3, status: "idle", lease: kernel.snapshot("r") };
			const pending = teleopStep(idle, { kind: "claim", grant: 7n });
			expect(pending.send).toEqual({ kind: "claim", epoch: 0n, grant: 7n });
			const exit = teleopStep(pending.state, event);
			expect(exit.send).toEqual({ kind: "release", grant: 7n });
			if (event.kind === "lease") expect(exit.state.reason).toBe("OFFLINE");
			const apply = (command: LeaseCommand, rank: number) =>
				kernel.apply(
					{ kind: command.kind, grant_id: command.grant, expected_lease_epoch: command.epoch },
					"bob",
					rank,
					1n,
				);
			expect(apply({ kind: "claim", epoch: 0n, grant: winner.grant }, winner.rank)).toBe(true);
			const echo = kernel.snapshot("r");
			if (!pending.send || !exit.send) throw new Error("missing claim or release");
			expect(apply(pending.send, 3)).toBe(false);
			expect(apply(exit.send, 3)).toBe(winner.grant === 7n);
			expect(apply(exit.send, 3)).toBe(false);
			expect(teleopStep(exit.state, { kind: "lease", lease: echo }).state.status).not.toBe("active");
			if (winner.grant === 7n) {
				expect(kernel.tick(302n)).toBe(false);
				expect(kernel.state).toMatchObject({ owner: 0n, grant_id: 0n, estop: false });
				expect(kernel.stops).toBe(1);
			} else {
				expect(kernel.snapshot("r")).toEqual(echo);
				expect(kernel.state.grant_id).toBe(winner.grant);
				expect(kernel.stops).toBe(0);
				expect(kernel.admits("bob", 3, 1n, 2n)).toBe(winner.rank === 3);
			}
		}
	}
});

test("a command path is open once per connection, whichever robot handle opened it", async () => {
	const { origin, fake, robot, settle } = await setup();
	const other = await Robot.connect({ connection: { origin } });
	cleanup.push(() => other.close());
	const teleop = robot.teleop({ commandPath: ALICE });
	await clock.drive(teleop.claim());
	expect(() => other.teleop({ commandPath: ALICE })).toThrow("already open");
	await clock.advance(Duration.millis(5 * TTL));
	expect(teleop.status.peek()).toBe("active");
	expect(fake.kernel.state.estop).toBe(false);
	await clock.drive(teleop.close());
	const next = other.teleop({ commandPath: ALICE });
	await settle();
	await clock.drive(next.claim());
});

test("of two sessions opened at one path before the connection, the second closes", async () => {
	const { origin, table, fake, robot, settle } = await setup();
	const other = await Robot.connect({ connection: { origin } });
	cleanup.push(() => other.close());
	origin.set(undefined);
	await settle();
	const first = robot.teleop({ commandPath: ALICE });
	const second = other.teleop({ commandPath: ALICE });
	const stopped = refusal(second.estop());
	origin.set(table);
	expect(await stopped).toBe("CLOSED");
	expect(second.status.peek()).toBe("closed");
	expect(await clock.drive(first.claim())).toBe(1n);
	expect(fake.kernel.state.estop).toBe(false);
});

test("an expected epoch fences the claim against a lease that moved on", async () => {
	const { fake, robot, settle } = await setup();
	const bob = robot.teleop({ commandPath: BOB });
	await clock.drive(bob.claim());
	await clock.drive(bob.close());
	const alice = robot.teleop({ commandPath: ALICE, expectedLeaseEpoch: 1n });
	await settle();
	expect(robot.lease.peek()?.lease_epoch).toBe(2n);
	expect(await refusal(alice.claim())).toBe("STALE_FENCE");
	expect(kinds(fake)).toEqual([]);
	// The option only fences the first claim.
	expect(await clock.drive(alice.claim())).toBe(3n);
	// An epoch from before a reset must fail without waiting for the robot to catch up.
	const carol = robot.teleop({ commandPath: CAROL });
	expect(await refusal(carol.claim({ expectedLeaseEpoch: 9n }))).toBe("STALE_FENCE");
});

test("an E-stop works without the lease, ends every session, and takes the rank to clear", async () => {
	const { fake, robot, settle } = await setup();
	const alice = robot.teleop({ commandPath: ALICE });
	const carol = robot.teleop({ commandPath: CAROL });
	await clock.drive(alice.claim());
	await settle();
	await clock.drive(carol.estop());
	await settle();
	expect(robot.lease.peek()).toMatchObject({ estop: true, estop_rank: 5, owner: 0n });
	expect(alice.status.peek()).toBe("idle");
	expect(alice.reason.peek()?.code).toBe("ESTOP_ACTIVE");
	expect(await refusal(alice.claim())).toBe("ESTOP_ACTIVE");
	expect(await refusal(carol.clearEstop())).toBe("RANK_TOO_LOW");
	expect(kinds(fake, "carol")).toEqual(["estop", "heartbeat"]);

	await clock.drive(alice.clearEstop());
	for (const command of fake.commands) {
		if (command.kind === "estop") expect(command).not.toHaveProperty("expected_broadcast_identity");
		else expect(command.expected_broadcast_identity).toBe(fake.identity);
	}
	expect(robot.lease.peek()).toMatchObject({ estop: false, owner: 0n });
	expect(alice.status.peek()).toBe("idle");
	await clock.drive(alice.claim());
	expect(alice.status.peek()).toBe("active");
});

test("an E-stop is repeated until a robot echoes it, even one that was offline", async () => {
	const { origin, table, fake, robot, settle } = await setup();
	const teleop = robot.teleop({ commandPath: ALICE });
	await settle();
	fake.stop();
	await settle();
	expect(robot.lease.peek()).toBeUndefined();
	const caller = new AbortController();
	const wait = teleop.estop({ signal: caller.signal });
	caller.abort();
	await expect(wait).rejects.toBe(caller.signal.reason);
	await clock.advance(Duration.secs(10));
	expect(teleop.status.peek()).toBe("stopping");

	const next = new FakeRobot(core, table, { identity: "robot-2", commands: [ALICE], ttl: BigInt(TTL) });
	cleanup.push(() => next.stop());
	await clock.advance(Duration.secs(1));
	expect(teleop.status.peek()).toBe("idle");
	expect(next.commands[0]).not.toHaveProperty("expected_broadcast_identity");
	expect(next.kernel.state.estop).toBe(true);
	expect(origin.peek()).toBe(table);
});

test("close releases once, waits for the echo, and leaves the caller's origin open", async () => {
	const { origin, table, fake, robot, settle } = await setup();
	const teleop = robot.teleop({ commandPath: ALICE });
	await clock.drive(teleop.claim());
	const stops = fake.kernel.stops;
	const first = teleop.close();
	expect(teleop.close()).toBe(first);
	await clock.drive(first);
	expect(fake.kernel.state).toMatchObject({ owner: 0n, estop: false });
	expect(fake.kernel.stops).toBe(stops + 1);
	expect(fake.commands.map((command) => command.grant_id)).toEqual(Array(3).fill(fake.commands[0].grant_id));
	expect(fake.commands.every((command) => command.expected_broadcast_identity === fake.identity)).toBe(true);
	expect(fake.commands[2].expected_lease_epoch).toBe(1n);
	expect(kinds(fake)).toEqual(["claim", "heartbeat", "release"]);
	expect(teleop.status.peek()).toBe("closed");
	expect(() => teleop.send(twist(1))).toThrow(TeleopError);
	expect(await refusal(teleop.claim())).toBe("CLOSED");
	expect(await refusal(teleop.estop())).toBe("CLOSED");
	// Nothing beats on after the close.
	await clock.advance(Duration.secs(5));
	expect(kinds(fake)).toEqual(["claim", "heartbeat", "release"]);
	await clock.drive(robot.close());
	await settle();
	expect(table.closed.peek()).toBeUndefined();
	expect(origin.peek()).toBe(table);
});

test("closing or giving up during a claim releases the grant that still arrives", async () => {
	const { fake, robot, settle } = await setup();
	const alice = robot.teleop({ commandPath: ALICE });
	await settle();
	const claim = alice.claim().catch((error) => error.code);
	while (alice.status.peek() !== "claiming") await Promise.resolve();
	await clock.drive(alice.close());
	expect(await claim).toBe("CLOSED");
	expect(kinds(fake)).toEqual(["claim", "release"]);
	expect(fake.kernel.state).toMatchObject({ owner: 0n, estop: false });

	const bob = robot.teleop({ commandPath: BOB });
	await settle();
	const abort = new AbortController();
	const given = bob.claim({ signal: abort.signal }).catch((error) => error);
	while (bob.status.peek() !== "claiming") await Promise.resolve();
	abort.abort(new Error("changed my mind"));
	expect((await clock.drive(given)).message).toBe("changed my mind");
	await clock.advance(Duration.secs(5));
	expect(fake.kernel.state).toMatchObject({ owner: 0n, estop: false });
});

test("a robot that goes away or restarts ends control at once", async () => {
	const { table, fake, robot, settle } = await setup();
	const teleop = robot.teleop({ commandPath: ALICE });
	await clock.drive(teleop.claim());
	fake.stop();
	await settle();
	expect(teleop.status.peek()).toBe("idle");
	expect(teleop.reason.peek()?.code).toBe("OFFLINE");
	expect(await refusal(teleop.claim())).toBe("OFFLINE");

	const next = new FakeRobot(core, table, { identity: "robot-2", commands: [ALICE], ttl: BigInt(TTL) });
	cleanup.push(() => next.stop());
	await clock.advance(Duration.secs(2));
	// The relay still has the last command of the session before, which must not claim the new process.
	expect(kinds(next)).toEqual(["heartbeat"]);
	expect(next.kernel.state.lease_epoch).toBe(0n);
	expect(await clock.drive(teleop.claim())).toBe(1n);
});

test("a lost connection retracts nothing of the caller's and resumes on the next", async () => {
	const { origin, table, robot, settle } = await setup();
	const teleop = robot.teleop({ commandPath: ALICE });
	await clock.drive(teleop.claim());
	origin.set(undefined);
	await settle();
	expect(teleop.reason.peek()?.code).toBe("OFFLINE");
	origin.set(table);
	await clock.advance(Duration.secs(1));
	expect(robot.lease.peek()?.estop).toBe(true);
	await clock.drive(teleop.clearEstop());
	await clock.drive(teleop.claim());
});

test("one request at a time", async () => {
	const { robot, settle } = await setup();
	const teleop: Teleop = robot.teleop({ commandPath: ALICE });
	await settle();
	const [first, second] = [teleop.claim(), teleop.claim()];
	const codes = second.catch((error) => error.code);
	expect(await clock.drive(first)).toBe(1n);
	expect(await clock.drive(codes)).toBe("BUSY");
	expect(teleop.status.peek()).toBe("active");
	expect(await refusal(teleop.claim())).toBe("BUSY");
});

/** Three sessions, two of them one operator's, and a robot joined by queues, where every queue can hold anything back for any time. */
test("under any interleaving, control follows the robot's echo and an E-stop always lands", () => {
	type Side = {
		state: TeleopState;
		name: string;
		out: (LeaseCommand & { rank: number })[];
		inbox: Lease[];
	};
	const step = fc.record({
		side: fc.nat(2),
		// Most steps move a message, or nothing would ever be granted.
		act: fc.oneof(
			{ weight: 4, arbitrary: fc.constantFrom("deliver", "echo") },
			{ weight: 2, arbitrary: fc.constantFrom("claim", "clear") },
			{ weight: 1, arbitrary: fc.constantFrom("estop", "beat", "expire", "close", "wait") },
		),
	});
	let active = 0;
	fc.assert(
		fc.property(fc.array(step, { maxLength: 60, size: "max" }), (steps) => {
			const kernel = new Kernel(300n);
			let now = 0n;
			let grant = 0n;
			const sides: Side[] = [
				{ name: "alice", rank: 5 },
				{ name: "bob", rank: 7 },
				{ name: "alice", rank: 3 },
			].map(({ name, rank }) => ({
				name,
				state: { owner: operatorKey(name), rank, status: "idle", lease: kernel.snapshot("r") },
				out: [],
				inbox: [],
			}));
			const publish = () => {
				for (const side of sides) side.inbox.push(kernel.snapshot("r"));
			};
			const send = (side: Side, event: TeleopEvent) => {
				const before = side.state;
				const { state, send } = teleopStep(before, event);
				side.state = state;
				if (send) side.out.push({ ...send, rank: state.rank });
				// Control begins only on an echo that names this operator, and never outlives one that doesn't.
				if (state.status === "active") {
					active++;
					expect(state.lease).toMatchObject({
						owner: state.owner,
						rank: state.rank,
						lease_epoch: state.base?.epoch,
						estop: false,
					});
					if (before.status !== "active") expect(event.kind).toBe("lease");
				}
				// Nothing but an explicit request ever claims or clears.
				if (send?.kind === "claim") expect(event.kind).toBe("claim");
				if (send?.kind === "clear_estop") expect(event.kind).toBe("clear");
			};
			const deliver = (side: Side) => {
				const command = side.out.shift();
				if (!command) return;
				const changed = kernel.apply(
					{ kind: command.kind, expected_lease_epoch: command.epoch ?? null, grant_id: command.grant },
					side.name,
					command.rank,
					now,
				);
				if (command.kind === "estop") expect(kernel.state.estop).toBe(true);
				if (changed) publish();
			};
			const echo = (side: Side) => {
				const lease = side.inbox.shift();
				if (lease) send(side, { kind: "lease", lease });
			};
			for (const { side: index, act } of steps) {
				const side = sides[index];
				const idle = side.state.status === "idle";
				if (act === "deliver") deliver(side);
				else if (act === "echo") echo(side);
				else if (act === "wait") {
					now += 101n;
					if (kernel.tick(now)) publish();
				} else if ((act === "claim" || act === "clear") && !idle) continue;
				else if (act === "claim") send(side, { kind: act, grant: ++grant });
				else send(side, { kind: act });
			}
			// Let the queues drain without another heartbeat.
			for (const side of sides) send(side, { kind: "close" });
			while (sides.some((side) => side.out.length + side.inbox.length > 0)) {
				for (const side of sides) {
					deliver(side);
					echo(side);
				}
			}
			expect(sides.every((side) => side.state.status === "closed")).toBe(true);
			// A release or an E-stop always got through, so nobody is left in control with no one to beat.
			expect(kernel.state.owner).toBe(0n);
		}),
		{ seed: 1, numRuns: 2000 },
	);
	expect(active).toBeGreaterThan(500);
});
