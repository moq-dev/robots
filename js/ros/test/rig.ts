/**
 * A live robot for one test file: a real `moq-relay`, a real `moq-ros up`, and a ROS 2 node on loopback DDS from
 * `rs/moq-ros-dds/examples/ros_peer.rs`. Every rig has its own ports, DDS domain, and processes, and writes no files, so
 * suites can run at once.
 */
import { createSocket } from "node:dgram";
import { createServer } from "node:net";
import { fileURLToPath } from "node:url";
import type { Twist } from "../src/index.js";

// `@moq/net` logs every subscription at this level, which would bury a failure.
console.debug = () => {};

const repo = fileURLToPath(new URL("../../../", import.meta.url));
const binary = (name: string) => {
	const path = process.env[name];
	if (!path) throw new Error(`${name} is not set: run this with \`just test-js-ros\``);
	return path;
};

/** What the ROS node saw, in order. */
export type PeerEvent = Record<string, unknown>;

/** A free DDS domain, held by its multicast discovery port for as long as the rig lives. */
async function claimDomain(): Promise<{ domain: number; release: () => void }> {
	// Domains above 101 reach into Linux's ephemeral ports.
	const first = Math.floor(Math.random() * 90);
	for (let step = 0; step < 90; step++) {
		const domain = 10 + ((first + step) % 90);
		// DDS never binds participant 119's unicast port, and two rigs can't both bind it.
		const socket = createSocket("udp4");
		const taken = await new Promise<boolean>((resolve) => {
			socket.once("error", () => resolve(true));
			socket.bind({ port: 7400 + 250 * domain + 10 + 2 * 119, address: "127.0.0.1", exclusive: true }, () =>
				resolve(false),
			);
		});
		if (!taken) return { domain, release: () => socket.close() };
		socket.close();
	}
	throw new Error("no free DDS domain");
}

async function freePort(): Promise<number> {
	const server = createServer();
	await new Promise<void>((resolve) => server.listen(0, "127.0.0.1", resolve));
	const { port } = server.address() as { port: number };
	await new Promise((resolve) => server.close(resolve));
	return port;
}

/** Each line of a stream as it arrives, and everything so far for a failure message. */
class Lines {
	text = "";
	#waiting: (() => void)[] = [];
	#ended = false;

	constructor(stream: ReadableStream<Uint8Array>) {
		void this.#pump(stream);
	}

	async #pump(stream: ReadableStream<Uint8Array>) {
		for await (const chunk of stream.pipeThrough(
			new TextDecoderStream() as unknown as ReadableWritablePair<string, Uint8Array>,
		)) {
			this.text += chunk;
			for (const wake of this.#waiting.splice(0)) wake();
		}
		this.#ended = true;
		for (const wake of this.#waiting.splice(0)) wake();
	}

	get lines(): string[] {
		return this.text.split("\n").slice(0, -1);
	}

	/** Resolve with what `find` returns once it finds something. */
	async until<T>(find: (lines: string[]) => T | undefined): Promise<T> {
		for (;;) {
			const found = find(this.lines);
			if (found !== undefined) return found;
			if (this.#ended) throw new Error(`process ended:\n${this.text}`);
			await new Promise<void>((resolve) => this.#waiting.push(resolve));
		}
	}
}

export class Rig {
	readonly url: string;
	readonly relayUrl: string;
	readonly #domain: string;
	readonly #release: () => void;
	readonly #relay: Bun.Subprocess<"ignore", "pipe", "pipe">;
	#peer: Bun.Subprocess<"pipe", "pipe", "inherit">;
	#events: Lines;
	#bridge: Bun.Subprocess<"ignore", "pipe", "pipe">;

	private constructor(
		relay: Bun.Subprocess<"ignore", "pipe", "pipe">,
		port: number,
		tcp: number,
		domain: { domain: number; release: () => void },
		prefix: string,
	) {
		this.#relay = relay;
		this.url = `http://127.0.0.1:${port}/${prefix}`;
		this.relayUrl = `tcp://127.0.0.1:${tcp}/${prefix}`;
		this.#domain = String(domain.domain);
		this.#release = domain.release;
		this.#bridge = this.#startBridge();
		this.#peer = Bun.spawn([binary("RIG_PEER"), ...schemas], {
			env: { ...process.env, ROS_DOMAIN_ID: this.#domain },
			stdin: "pipe",
			stdout: "pipe",
			stderr: "inherit",
		});
		this.#events = new Lines(this.#peer.stdout);
	}

	static async start(prefix = ""): Promise<Rig> {
		const domain = await claimDomain();
		const [web, tcp] = [await freePort(), await freePort()];
		const relay = Bun.spawn(
			[
				binary("RIG_RELAY"),
				"--listen-tcp-bind",
				`127.0.0.1:${tcp}`,
				"--web-http-listen",
				`127.0.0.1:${web}`,
				"--auth-public",
				"",
			],
			{ env: { ...process.env, RUST_LOG: "info", NO_COLOR: "1" }, stdin: "ignore", stdout: "pipe", stderr: "pipe" },
		);
		const log = new Lines(relay.stdout);
		const errors = new Lines(relay.stderr);
		const ready = (lines: string[]) => lines.some((line) => line.includes("listening (tcp)")) || undefined;
		await Promise.any([log.until(ready), errors.until(ready)]);
		return new Rig(relay, web, tcp, domain, prefix);
	}

	#startBridge() {
		return Bun.spawn([binary("RIG_BRIDGE"), "up", this.relayUrl, ...schemas.flatMap((path) => ["--msg-path", path])], {
			cwd: repo,
			env: { ...process.env, ROS_DOMAIN_ID: this.#domain, ROS_LOCALHOST_ONLY: "1" },
			stdin: "ignore",
			stdout: "pipe",
			stderr: "pipe",
		});
	}

	/** Kill the bridge as a crash would, and start a new robot process. */
	async restartBridge(): Promise<void> {
		this.#bridge.kill("SIGKILL");
		await this.#bridge.exited;
		this.#bridge = this.#startBridge();
	}

	/** What the ROS node has seen so far. */
	get events(): PeerEvent[] {
		return this.#events.lines.map((line) => JSON.parse(line));
	}

	/** Wait for the ROS node to see something. */
	until<T>(find: (events: PeerEvent[]) => T | undefined): Promise<T> {
		return this.#events.until((lines) => find(lines.map((line) => JSON.parse(line))));
	}

	/** Wait for the peer's latest Twist, even if the lease echo arrived first. */
	velocity(x: number): Promise<Twist> {
		return this.until((events) => {
			const twist = events.findLast((event) => event.cmd_vel)?.cmd_vel as Twist | undefined;
			return twist?.linear.x === x ? twist : undefined;
		});
	}

	async stop(): Promise<void> {
		const processes = [this.#peer, this.#bridge, this.#relay];
		for (const child of processes) child.kill();
		await Promise.all(processes.map((child) => child.exited));
		this.#release();
	}
}

const schemas = [`${repo}tests/fixtures/ros_schema/jazzy/official`, `${repo}tests/fixtures/ros_peer`];
