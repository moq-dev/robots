import { Connection, type Origin, Path } from "@moq/net";
import { Derived, type Getter, Signal } from "@moq/signals";
import { type Camera, Cameras } from "./camera.js";
import type { Catalog } from "./catalog.js";
import { Core } from "./core.js";
import type { Lease } from "./lease.js";
import { Live } from "./live.js";
import { type CallOptions, type GoalOptions, RpcClient } from "./rpc.js";
import { commandPaths, grantOf, Teleop, type TeleopOptions } from "./teleop.js";
import { type SubscribeOptions, TopicSubscription } from "./topic.js";

/** The part of a `Moq.Connection` that a borrower needs. Nothing here closes or reconfigures it. */
export interface RobotConnection {
	readonly origin: Getter<Origin.Table | undefined>;
}

/** Who to call and how to get there: over a connection of the caller's, or over one of the robot's own. */
export type ConnectOptions = {
	/** The path of the robot below the connection's URL, such as a {@link FleetRobot.prefix}. Empty by default. */
	prefix?: string;
	/**
	 * The ID that services and actions are called as, which the token has to allow under `.client/`. A robot under lease
	 * only takes calls of the operator in control. So it defaults to that of the newest {@link Robot.teleop}, and to a
	 * random one before that.
	 */
	operatorId?: string;
} & (
	| {
			/** A connection that the caller keeps, and that {@link Robot.close} leaves as it found it. */
			connection: RobotConnection;
			url?: never;
			token?: never;
	  }
	| {
			/** A relay, a robot's own listener, or an archive, as `https:`, `http:`, or `wss:`. */
			url: string | URL;
			/** A token to present on the connection. */
			token?: string;
			connection?: never;
	  }
);

/**
 * One ROS 2 robot, followed through reconnects and restarts.
 *
 * ```ts
 * const robot = await Robot.connect({ url: "https://relay.example.com/my-robot", token });
 * for await (const { value } of robot.subscribe("/scan")) console.log(value);
 * ```
 */
export class Robot {
	/** The path of the robot below the connection's URL. */
	readonly prefix: string;
	readonly #core: Core;
	readonly #origin: Getter<Origin.Table | undefined>;
	readonly #owned?: Connection;
	readonly #live: Live;
	readonly #cameras: Cameras;
	readonly #rpc: RpcClient;
	readonly #closed = new AbortController();
	readonly #topics = new Set<TopicSubscription<never>>();
	readonly #teleops = new Map<string, Teleop>();
	readonly #catalog: Getter<Catalog | undefined>;
	readonly #error: Getter<Error | undefined>;
	readonly #fixedOperator: boolean;
	#operator: string;
	#closing?: Promise<void>;

	private constructor(core: Core, options: ConnectOptions) {
		this.#core = core;
		this.prefix = Path.from(options.prefix ?? "");
		this.#fixedOperator = options.operatorId !== undefined;
		this.#operator = options.operatorId ?? `js-${crypto.randomUUID()}`;
		// Refuse a bad operator now rather than on the first call.
		core.escape(this.#operator);
		if (options.connection) {
			this.#origin = options.connection.origin;
		} else {
			const { url, token } = options;
			this.#owned = new Connection({ url: new URL(url), ...(token === undefined ? {} : { tokens: [token] }) });
			this.#origin = this.#owned.origin;
		}
		this.#live = new Live(core, this.#origin, this.prefix);
		this.#cameras = new Cameras(core, this.#origin, this.#live.session, this.prefix);
		this.#rpc = new RpcClient(core, this.#origin, this.#live, this.prefix, this.#closed.signal);
		this.#catalog = new Derived([this.#live.session], (session) => session?.catalog);
		this.#error = new Derived(
			[this.#owned?.error ?? new Signal<Error | undefined>(undefined), this.#live.error],
			(connection, live) => connection ?? live,
		);
	}

	/**
	 * Load the WASM core and start following a robot. It resolves without waiting for the robot, which may be offline:
	 * {@link online} and {@link catalog} say when it is there.
	 */
	static async connect(options: ConnectOptions): Promise<Robot> {
		const { connection, url, token } = options as { connection?: unknown; url?: unknown; token?: unknown };
		if ((connection === undefined) === (url === undefined)) throw new TypeError("pass either a url or a connection");
		if (connection !== undefined && token !== undefined) {
			throw new TypeError("a token can't be added to a borrowed connection: give it to the connection itself");
		}
		return new Robot(await Core.load(), options);
	}

	/** Whether the robot's broadcast is there. */
	get online(): Getter<boolean> {
		return this.#live.online;
	}

	/** What the robot offers, or `undefined` while it is offline or its catalog is malformed. */
	get catalog(): Getter<Catalog | undefined> {
		return this.#catalog;
	}

	/** Who is in control and whether the E-stop is latched, or `undefined` while that is unknown. */
	get lease(): Getter<Lease | undefined> {
		return this.#live.lease;
	}

	/** The cameras that the robot lists or announces. */
	get cameras(): Getter<readonly Camera[]> {
		return this.#cameras.cameras;
	}

	/**
	 * Why the robot's own connection gave up, such as a refused token or a relay that the first dial didn't reach, or why
	 * the newest catalog or lease snapshot was refused, until a good one replaces it. A connection that gave up stays
	 * down: connect again. A borrowed connection reports its own failures.
	 */
	get error(): Getter<Error | undefined> {
		return this.#error;
	}

	/** The ID that the next service call or action goal is made as. */
	get operatorId(): string {
		return this.#operator;
	}

	/** Read a topic by its full name, such as `/scan`. The topic may appear later. */
	subscribe<T = unknown>(topic: string, options: SubscribeOptions = {}): TopicSubscription<T> {
		this.#open();
		const subscription = new TopicSubscription<T>(this.#core, this.#live.session, topic, options, () =>
			this.#topics.delete(subscription as TopicSubscription<never>),
		);
		this.#topics.add(subscription as TopicSubscription<never>);
		return subscription;
	}

	/** Open a command session, which changes nothing on the robot until it claims the lease or latches the E-stop. */
	teleop(options: TeleopOptions): Teleop {
		this.#open();
		const grant = grantOf(this.#core, options);
		if (grant.prefix !== this.prefix) {
			throw new TypeError(`${options.commandPath} is not under ${this.prefix || "the root"}`);
		}
		// Another handle on the same connection counts too: a second broadcast at a path retracts the first.
		const table = this.#origin.peek();
		if (this.#teleops.has(grant.commandPath) || (table && commandPaths(table).has(grant.commandPath))) {
			throw new Error(`${grant.commandPath} is already open`);
		}
		const teleop = new Teleop(this.#core, this.#origin, this.#live.lease, grant, options.expectedLeaseEpoch, () =>
			this.#teleops.delete(grant.commandPath),
		);
		this.#teleops.set(teleop.commandPath, teleop);
		if (!this.#fixedOperator) this.#operator = teleop.operator;
		return teleop;
	}

	/**
	 * Call a service by its full name and resolve with its response. Rejects with an {@link RpcError} if the robot refuses
	 * it, and with the signal's reason if it is aborted.
	 */
	callService<Response = unknown>(name: string, request: unknown, options: CallOptions = {}): Promise<Response> {
		return this.#rpc.call(this.#operator, name, request, options) as Promise<Response>;
	}

	/**
	 * Send a goal to an action by its full name and resolve with its result. Rejects with an {@link RpcError} if the robot
	 * refuses or aborts it, and with the signal's reason once a cancelled goal has ended.
	 */
	sendAction<Result = unknown, Feedback = unknown>(
		name: string,
		goal: unknown,
		options: GoalOptions<Feedback> = {},
	): Promise<Result> {
		return this.#rpc.send(this.#operator, name, goal, options as GoalOptions) as Promise<Result>;
	}

	/** The JSON Schema of a type referenced in the {@link catalog}, fetched from `schema/<RIHS01>` or cache. */
	async jsonSchema(typeName: string, options: { signal?: AbortSignal } = {}): Promise<unknown> {
		const session = this.#live.session.peek();
		if (!session) throw new Error(`the catalog does not describe ${typeName}`);
		const hash = findTypeHash(session.catalog, typeName);
		if (!hash) throw new Error(`the catalog does not describe ${typeName}`);
		const type = await session.types.get(typeName, hash, options.signal);
		return type.jsonSchema();
	}

	/**
	 * Release every lease, end every subscription and call, and close the connection if this robot made it. Resolves once
	 * the robot has confirmed the releases, or has stopped by itself. Safe to call more than once.
	 */
	close(): Promise<void> {
		this.#closing ??= this.#shutdown();
		return this.#closing;
	}

	async #shutdown(): Promise<void> {
		this.#closed.abort();
		for (const topic of this.#topics) topic.close();
		await Promise.all([...this.#teleops.values()].map((teleop) => teleop.close()));
		this.#cameras.close();
		this.#live.close();
		this.#owned?.close();
	}

	#open(): void {
		if (this.#closing) throw new Error("the robot handle is closed");
	}
}

/** Look up a type's RIHS01 hash across catalog topics, services, and actions, failing closed on disagreement. */
function findTypeHash(catalog: Catalog, typeName: string): string | undefined {
	let found: string | undefined;
	const check = (name: string, hash: string) => {
		if (name !== typeName) return;
		if (found !== undefined && found !== hash) {
			throw new Error(`the catalog disagrees on the RIHS01 hash for ${typeName}`);
		}
		found = hash;
	};
	for (const topic of catalog.topics) check(topic.type_name, topic.type_hash);
	for (const service of catalog.services) {
		check(service.request_type, service.request_hash);
		check(service.response_type, service.response_hash);
	}
	for (const action of catalog.actions) {
		check(action.goal_type, action.goal_hash);
		check(action.result_type, action.result_hash);
		check(action.feedback_type, action.feedback_hash);
	}
	return found;
}
