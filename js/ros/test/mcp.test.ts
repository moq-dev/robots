/** Exercise two MCP sessions and a separate human operator against the same real robot. */
import { expect, test } from "bun:test";
import { Robot } from "../src/index.js";
import { Rig } from "./rig.js";

type Args = Record<string, unknown>;
const rpc = (method: string, params: Args = {}) => JSON.stringify({ jsonrpc: "2.0", id: 1, method, params });
const init = rpc("initialize", {
	protocolVersion: "2025-11-25",
	clientInfo: { name: "test", version: "1" },
	capabilities: {},
});

async function start(url: string) {
	const child = Bun.spawn(
		[
			String(process.env.RIG_BRIDGE),
			"mcp",
			url,
			"--fleet",
			"--listen",
			"127.0.0.1:0",
			"--allow-origin",
			"https://example.org",
			"--allow-teleop",
			"--command-suffix",
			"rank-1/agent",
		],
		{ stdout: "pipe", stderr: "pipe" },
	);
	const reader = child.stderr.getReader();
	let log = "";
	for (;;) {
		const { value, done } = await reader.read();
		if (done) throw new Error(log);
		log += new TextDecoder().decode(value);
		const endpoint = log.match(/http:\/\/127\.0\.0\.1:\d+\/mcp/)?.[0];
		if (endpoint) return { child, endpoint };
	}
}

async function session(endpoint: string) {
	const headers = new Headers({
		"Content-Type": "application/json",
		Accept: "application/json, text/event-stream",
		Origin: "https://example.org",
	});
	const post = (body: string) => fetch(endpoint, { method: "POST", headers, body });
	const response = await post(init);
	expect(response.status).toBe(200);
	await response.json();
	headers.set("mcp-session-id", String(response.headers.get("mcp-session-id")));
	async function call(name: string, args: Args = {}) {
		const result = (await (await post(rpc("tools/call", { name, arguments: { robot: "bot", ...args } }))).json()) as {
			result?: { structuredContent: Record<string, unknown>; isError?: boolean };
			error?: unknown;
		};
		if (!result.result) throw new Error(JSON.stringify(result));
		return { data: result.result.structuredContent, isError: Boolean(result.result.isError) };
	}
	async function tool(name: string, args: Args = {}, code?: string) {
		const { data, isError } = await call(name, args);
		expect(data.code, JSON.stringify(data)).toBe(code);
		expect(isError).toBe(Boolean(code));
		return data;
	}
	/**
	 * Read the lease until MCP has caught up with a transition seen elsewhere. The bridge stops the robot over DDS before it
	 * publishes the new lease, and the relay delivers that to MCP and to the human separately, so neither proves that MCP
	 * has it.
	 */
	async function caughtUp(reached: (lease: Args) => boolean): Promise<Args> {
		const deadline = Date.now() + 15000;
		for (;;) {
			// A read that spans a robot restart can fail, which is never caught up.
			const { data, isError } = await call("lease_status");
			if (!isError && reached(data)) return data;
			if (Date.now() >= deadline) throw new Error(`MCP never caught up: ${JSON.stringify(data)}`);
		}
	}
	return {
		tool,
		caughtUp,
		post,
		stream: () =>
			fetch(endpoint, { headers: new Headers({ ...Object.fromEntries(headers), Accept: "text/event-stream" }) }),
		close: async () => {
			expect((await fetch(endpoint, { method: "DELETE", headers })).status).toBe(204);
		},
	};
}

test("MCP fleet, HTTP sessions, causal fencing and robot-side stopping", async () => {
	const rig = await Rig.start("bot");
	const human = await Robot.connect({ url: rig.url });
	const { child, endpoint } = await start(new URL("/", rig.relayUrl).href);
	try {
		for (const headers of [new Headers({ origin: "https://bad.example" }), new Headers({ host: "bad.example" })]) {
			for (const method of ["GET", "POST", "DELETE"])
				expect((await fetch(endpoint, { method, headers })).status).toBe(403);
		}
		expect(
			(
				await fetch(endpoint, {
					method: "POST",
					headers: { "Content-Type": "application/json" },
					body: " ".repeat(1048577),
				})
			).status,
		).toBe(413);
		const a = await session(endpoint);
		const b = await session(endpoint);
		await a.tool("lease_status", { robot: undefined }, "REQUEST_FAILED");
		const ready = async () => {
			while (
				!human.catalog.peek()?.actions.some((x) => x.name === "/count") ||
				!human.catalog.peek()?.services.some((x) => x.name === "/arm")
			)
				await human.catalog.changed();
		};
		await ready();
		const status = async () => a.tool("lease_status");
		// Every transition takes a new epoch, and the human's own calls resolve once the robot echoes theirs.
		const echoed = async () => {
			const epoch = Number(human.lease.peek()?.lease_epoch);
			return a.caughtUp((lease) => Number(lease.lease_epoch) >= epoch);
		};
		const first = await status();
		const fence = first.fence as Args;
		expect(fence).toBeTruthy();
		const goal = { action: "/count", goal_json: { target: 1000000 }, fence };
		const drive = { linear: 0.25, angular: 0, duration_ms: 2000, fence };
		const call = { service: "/arm", request_json: { data: true }, fence };
		const publish = { topic: "/chatter", message_json: { data: "hi" }, fence };
		expect((await a.tool("service_call", call)).response).toMatchObject({ message: "armed" });
		await a.tool("topic_publish", publish, "TOPIC_NOT_PUBLISHABLE");
		const short = await b.post(
			rpc("tools/call", {
				name: "action_start",
				arguments: { robot: "bot", ...goal, goal_json: { target: 5 }, wait_ms: 15000 },
				_meta: { progressToken: "count" },
			}),
		);
		expect(short.headers.get("content-type")).toContain("text/event-stream");
		const messages = (await short.text())
			.split("\n")
			.filter((line) => line.startsWith("data:"))
			.map((line) => JSON.parse(line.slice(5)));
		expect(messages[0]).toMatchObject({ method: "notifications/progress", params: { progressToken: "count" } });
		expect(messages.at(-1)).toMatchObject({
			result: { structuredContent: { state: "succeeded", result: { total: 5 } } },
		});
		const stream = await b.stream();
		expect(stream.headers.get("content-type")).toContain("text/event-stream");
		const progress = stream.body?.getReader();
		await a.tool("service_call", { ...call, fence: { ...fence, deadline_ms: 1 } }, "STALE_FENCE");
		const run = await a.tool("action_start", goal);
		expect(run.state).toBe("running");
		expect(run.action_id).toBeString();
		const id = { action_id: run.action_id };
		await b.tool("action_cancel", id, "REQUEST_FAILED");
		for (const client of [a, b]) await client.tool("teleop_cmd", drive, "ACTION_IN_FLIGHT");
		await a.tool("action_cancel", id);
		expect((await a.tool("action_status", { ...id, wait_ms: 15000 })).state).toBe("canceled");
		// A bad feedback frame and a refused cancellation leave the goal active.
		const bad = await a.tool("action_start", { ...goal, goal_json: { target: 2147483647 } });
		const retry = { action_id: bad.action_id };
		const updates = await a.post(
			rpc("tools/call", {
				name: "action_status",
				arguments: { robot: "bot", ...retry, wait_ms: 15000 },
				_meta: { progressToken: "bad" },
			}),
		);
		const reader = updates.body?.getReader();
		expect(new TextDecoder().decode((await reader?.read())?.value)).toContain("notifications/progress");
		await reader?.cancel();
		expect((await a.tool("action_status", retry)).feedback_error).toMatchObject({ code: "REQUEST_FAILED" });
		await b.tool("teleop_cmd", drive, "ACTION_IN_FLIGHT");
		expect((await a.tool("action_cancel", retry)).cancel).toMatchObject({ code: "REJECTED" });
		await b.tool("teleop_cmd", drive, "ACTION_IN_FLIGHT");
		expect((await a.tool("action_cancel", retry)).cancel).toMatchObject({ code: "OK" });
		// Cancellation was accepted, but the peer delays the result until disarm.
		expect(await a.tool("action_cancel", retry)).toMatchObject({ state: "running", cancel: { code: "OK" } });
		await b.tool("teleop_cmd", drive, "ACTION_IN_FLIGHT");
		await a.tool("service_call", { ...call, request_json: { data: false } });
		expect((await a.tool("action_status", { ...retry, wait_ms: 15000 })).state).toBe("canceled");
		const other = await b.tool("action_start", { ...goal, goal_json: { target: 1000001 } });
		const mine = await a.tool("action_start", { ...goal, goal_json: { target: 1000002 } });
		await progress?.cancel();
		await rig.until((events) => events.find((e) => e.cancel === 1000001));
		expect((await a.tool("action_status", { action_id: mine.action_id })).state).toBe("running");
		expect(other.action_id).not.toBe(mine.action_id);

		const operator = human.teleop({ commandPath: ".ros/cmd/rank-10/human" });
		await operator.claim();
		await rig.until((events) => events.find((e) => e.cancel === 1000002));
		expect((await a.tool("action_status", { action_id: mine.action_id, wait_ms: 15000 })).state).toBe("canceled");
		const mutations = [
			["service_call", call],
			["action_start", goal],
			["topic_publish", publish],
			["teleop_cmd", drive],
		] as const;
		await echoed();
		for (const [tool, args] of mutations) await a.tool(tool, args, "LEASE_HELD");
		// The human client sends only a reliable release, no final zero datagram.
		const handback = rig.events.length;
		await operator.close();
		await rig.until((events) =>
			events.slice(handback).find((e) => (e.cmd_vel as { linear: { x: number } } | undefined)?.linear.x === 0),
		);
		await echoed();
		for (const [tool, args] of mutations) {
			const rejection = await a.tool(tool, args, "STALE_FENCE");
			expect(rejection.lease).toMatchObject({ lease_epoch: Number(first.lease_epoch) + 2 });
		}
		const current = await status();
		const c = await session(endpoint);
		const moving = a.tool("teleop_cmd", { ...drive, fence: current.fence }, "LEASE_HELD");
		const moved = (from: number) =>
			rig.until((events) =>
				events.slice(from).find((e) => (e.cmd_vel as { linear: { x: number } } | undefined)?.linear.x === 0.25),
			);
		await moved(0);
		await c.tool("action_start", goal, "SESSION_TELEOP_BUSY");
		await c.tool("teleop_cmd", drive, "SESSION_TELEOP_BUSY");
		await c.close();
		expect((await status()).rank).toBe(1);
		const high = human.teleop({ commandPath: ".ros/cmd/rank-10/human" });
		const beforeTakeover = rig.events.length;
		await high.claim();
		await moving;
		const zero = () =>
			rig.until((events) =>
				events
					.slice(beforeTakeover)
					.findLast((e) => e.cmd_vel && (e.cmd_vel as { linear: { x: number } }).linear.x === 0),
			);
		await zero();
		await high.estop();
		await a.tool("estop", { action: "clear", fence: (await echoed()).fence }, "INSUFFICIENT_RANK");
		await high.clearEstop();
		await high.close();
		const stopGoal = await a.tool("action_start", {
			...goal,
			fence: (await echoed()).fence,
			goal_json: { target: 1000003 },
		});
		const stopped = await a.tool("estop", { action: "assert" });
		await rig.until((events) => events.find((e) => e.cancel === 1000003));
		await a.tool("action_cancel", { action_id: stopGoal.action_id });
		expect((await a.tool("action_status", { action_id: stopGoal.action_id, wait_ms: 15000 })).state).toBe("canceled");
		await a.tool("service_call", call, "ESTOP_ACTIVE");
		await a.tool("estop", { action: "clear", fence: stopped.fence });
		const released = await a.tool("teleop_cmd", { ...drive, fence: (await status()).fence, duration_ms: 100 });
		expect(released.lease).toMatchObject({ owner: 0 });
		const offset = rig.events.length;
		const disconnect = a.post(
			rpc("tools/call", { name: "teleop_cmd", arguments: { robot: "bot", ...drive, fence: released.fence } }),
		);
		await moved(offset);
		await a.close();
		expect(await (await disconnect).json()).toMatchObject({ error: { message: "session closed" } });
		await rig.until((events) =>
			events.slice(offset).find((e) => (e.cmd_vel as { linear: { x: number } } | undefined)?.linear.x === 0),
		);
		const d = await session(endpoint);
		// The interrupted command claimed and released, one epoch each.
		const epoch = Number((released.lease as Args).lease_epoch) + 2;
		const before = await d.caughtUp((lease) => Number(lease.lease_epoch) >= epoch);
		expect(before).toMatchObject({ owner: 0, estop: false, lease_epoch: epoch });
		await rig.restartBridge();
		while (human.lease.peek()?.broadcast_identity === before.broadcast_identity || !human.lease.peek())
			await human.lease.changed();
		await ready();
		const restarted = human.lease.peek()?.broadcast_identity;
		await d.caughtUp((lease) => lease.broadcast_identity === restarted);
		await d.tool("service_call", { ...call, fence: before.fence }, "ROBOT_RESTARTED");
		await d.close();
	} finally {
		child.kill();
		await child.exited;
		await human.close();
		await rig.stop();
	}
}, 60000);
