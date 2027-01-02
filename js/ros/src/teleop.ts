import { Duration, sleep, timeoutSignal } from "@moq/clock";
import { type Datagram, type Origin, Path, Time, type Track } from "@moq/net";
import { Effect, type Getter, Signal } from "@moq/signals";
import { type Core, lend, loadedCatalog } from "./core.js";
import { type Lease, operatorKey } from "./lease.js";
import { MessageType, TWIST } from "./message.js";
import { until } from "./wait.js";

/** The bound on one claim or clear, which the robot answers within a round trip unless it refuses. The CLI waits as long. */
const ECHO_WAIT = Duration.secs(5);
/** Heartbeats per lease TTL, so that two in a row can go missing. */
const BEATS = 3;
const DEFAULT_TTL_MS = 2000n;
/** A peer can't make this side wait longer for a heartbeat or a release. */
const MAX_TTL_MS = 60_000n;
const MAX_CDR_BYTES = 64 * 1024;

const OPEN = new WeakMap<Origin.Table, Set<string>>();

/**
 * The command paths open on a connection, by any robot handle. An origin table holds one route of its own per path.
 *
 * @internal
 */
export function commandPaths(table: Origin.Table): Set<string> {
	let paths = OPEN.get(table);
	if (!paths) {
		paths = new Set();
		OPEN.set(table, paths);
	}
	return paths;
}

/** Why an operator is not, or no longer, in control. */
export type TeleopErrorCode =
	/** The robot is offline, or not reading this command path. */
	| "OFFLINE"
	/** The robot process restarted, so nothing it granted before holds. */
	| "ROBOT_RESTARTED"
	/** The E-stop is latched. An operator of high enough rank has to clear it. */
	| "ESTOP_ACTIVE"
	/** The lease epoch differs from the one the claim expected. */
	| "STALE_FENCE"
	/** An operator of the same or a higher rank is in control, or this one is from a session of a higher rank. */
	| "LEASE_HELD"
	/** Another operator took control, or this one's lease ran out. */
	| "LEASE_LOST"
	/** The E-stop was latched at a higher rank than this operator's. */
	| "RANK_TOO_LOW"
	/** The robot never echoed the request. */
	| "TIMEOUT"
	/** No claim is active. */
	| "NOT_ACTIVE"
	/** Another request is in flight. */
	| "BUSY"
	/** {@link Teleop.close} ended the session. */
	| "CLOSED";

const MESSAGES: Record<TeleopErrorCode, string> = {
	OFFLINE: "the robot is offline or not reading this command path",
	ROBOT_RESTARTED: "the robot restarted",
	ESTOP_ACTIVE: "the robot is E-stopped",
	STALE_FENCE: "the lease epoch is not the expected one",
	LEASE_HELD: "an operator of the same or a higher rank holds the lease",
	LEASE_LOST: "the lease was lost",
	RANK_TOO_LOW: "the E-stop was latched at a higher rank",
	TIMEOUT: "the robot did not echo the request",
	NOT_ACTIVE: "no lease is held",
	BUSY: "another lease request is in flight",
	CLOSED: "the teleop session is closed",
};

/** A lease request that failed, or a command without a lease. */
export class TeleopError extends Error {
	override readonly name = "TeleopError";
	constructor(readonly code: TeleopErrorCode) {
		super(MESSAGES[code]);
	}
}

/** `geometry_msgs/msg/Twist`, in m/s and rad/s. */
export interface Twist {
	linear: { x: number; y: number; z: number };
	angular: { x: number; y: number; z: number };
}

/** A frame of the reliable `lease` track, of `schemas/ros-command.v1.schema.json`. */
export interface LeaseCommand {
	kind: "claim" | "heartbeat" | "release" | "estop" | "clear_estop";
	epoch?: bigint;
	grant?: bigint;
}

/** The echoed lease that a request was made against. Only a later one can answer it. */
interface Base {
	identity: string;
	epoch: bigint;
}

/**
 * What this operator is doing with the lease: `idle`, `claiming` until the robot echoes a grant, `active` while in
 * control, `stopping` until the robot echoes the E-stop, and `clearing` until it echoes the release of one.
 */
export type TeleopStatus = "idle" | "claiming" | "active" | "stopping" | "clearing" | "closed";

/** @internal */
export interface TeleopState {
	readonly owner: bigint;
	readonly rank: number;
	readonly status: TeleopStatus;
	/** The grant while `active`, or what the pending request was made against. */
	readonly base?: Base;
	readonly grant?: bigint;
	readonly lease?: Lease;
	/** Why the last request failed or the grant ended. */
	readonly reason?: TeleopErrorCode;
}

/** @internal */
export type TeleopEvent =
	| { kind: "lease"; lease?: Lease }
	| { kind: "claim"; grant: bigint; expected?: bigint }
	| { kind: "estop" }
	| { kind: "clear" }
	| { kind: "beat" }
	| { kind: "expire" }
	| { kind: "close" };

/** A lease's TTL in milliseconds, within what a timer can take. */
function ttlOf(lease: Lease | undefined): number {
	const ttl = lease?.ttl_ms ?? DEFAULT_TTL_MS;
	return Number(ttl < 1n ? 1n : ttl > MAX_TTL_MS ? MAX_TTL_MS : ttl);
}

const baseOf = (lease: Lease): Base => ({ identity: lease.broadcast_identity, epoch: lease.lease_epoch });

/** Whether the robot decided something since `base`. A new process starts over at epoch zero. */
const moved = (base: Base | undefined, lease: Lease) =>
	!base || lease.broadcast_identity !== base.identity || lease.lease_epoch > base.epoch;

/**
 * The operator's side of the lease protocol. It never assumes a transition: control starts and ends with what the robot
 * echoes, whose own side is `rattle/ros_bridge/src/lease.rt`.
 *
 * @internal
 */
export function teleopStep(state: TeleopState, event: TeleopEvent): { state: TeleopState; send?: LeaseCommand } {
	// A session that is still releasing can only stop the robot.
	if (state.status === "closed" && event.kind !== "estop") {
		return { state: event.kind === "lease" ? { ...state, lease: event.lease } : state };
	}
	const { lease } = state;
	const to = (
		status: TeleopStatus,
		rest: { base?: Base; grant?: bigint; reason?: TeleopErrorCode } = {},
	): TeleopState => ({
		owner: state.owner,
		rank: state.rank,
		status,
		lease,
		...rest,
	});
	const fail = (reason: TeleopErrorCode) => to("idle", { reason });

	switch (event.kind) {
		case "lease": {
			const next = echoed(state, event.lease);
			if (next.status === state.status) return { state: next };
			// The relay keeps the newest command for a robot that joins late. Follow an answered request with one that means
			// nothing to a robot that restarted, or it would act on the request again.
			if (next.status === "active")
				return { state: next, send: { kind: "heartbeat", epoch: next.base?.epoch, grant: next.grant } };
			if (state.status === "active") return { state: next };
			if (state.status === "claiming") return { state: next, send: { kind: "release", grant: state.grant } };
			// No owner can hold epoch zero, even on a newly restarted robot.
			return { state: next, send: { kind: "heartbeat", epoch: 0n } };
		}
		case "claim":
			if (!lease) return { state: fail("OFFLINE") };
			if (lease.estop) return { state: fail("ESTOP_ACTIVE") };
			if (event.expected !== undefined && event.expected !== lease.lease_epoch) return { state: fail("STALE_FENCE") };
			// An operator may claim again, but not from a session of theirs at a higher rank.
			if (lease.owner === state.owner ? lease.rank > state.rank : lease.owner !== 0n && lease.rank >= state.rank) {
				return { state: fail("LEASE_HELD") };
			}
			// Always fenced, so that a claim that arrives late can't take control from an operator it never saw.
			return {
				state: to("claiming", { base: baseOf(lease), grant: event.grant }),
				send: { kind: "claim", epoch: lease.lease_epoch, grant: event.grant },
			};
		case "estop":
			// Anyone may stop the robot, whoever is in control and whatever else is in flight.
			if (state.status === "stopping") return { state };
			return { state: to("stopping", lease ? { base: baseOf(lease) } : {}), send: { kind: "estop" } };
		case "clear":
			if (!lease) return { state: fail("OFFLINE") };
			if (!lease.estop) return { state: to("idle") };
			if (lease.estop_rank > state.rank) return { state: fail("RANK_TOO_LOW") };
			return {
				state: to("clearing", { base: baseOf(lease) }),
				send: { kind: "clear_estop", epoch: lease.lease_epoch },
			};
		case "beat":
			if (state.status === "active")
				return { state, send: { kind: "heartbeat", epoch: state.base?.epoch, grant: state.grant } };
			if (state.status === "stopping") return { state, send: { kind: "estop" } };
			return { state };
		case "expire":
			// The claim may still be granted, and a grant without heartbeats would latch the E-stop.
			if (state.status === "claiming") return { state: fail("TIMEOUT"), send: { kind: "release", grant: state.grant } };
			return { state: state.status === "clearing" ? fail("TIMEOUT") : state };
		case "close":
			return {
				state: to("closed", { reason: "CLOSED" }),
				send:
					state.status === "active"
						? { kind: "release", grant: state.grant, epoch: state.base?.epoch }
						: state.status === "claiming"
							? { kind: "release", grant: state.grant }
							: undefined,
			};
	}
}

function echoed(state: TeleopState, lease: Lease | undefined): TeleopState {
	const { owner, rank, status, base } = state;
	const next = (
		status: TeleopStatus,
		rest: { base?: Base; grant?: bigint; reason?: TeleopErrorCode } = {},
	): TeleopState => ({
		owner,
		rank,
		status,
		lease,
		...rest,
	});
	const keep: TeleopState = { ...state, lease };
	if (status === "idle") return keep;
	// An E-stop outlasts the connection: it is sent until a robot echoes it.
	if (status === "stopping") return lease?.estop && moved(base, lease) ? next("idle") : keep;
	if (!lease) return next("idle", { reason: "OFFLINE" });
	if (lease.broadcast_identity !== base?.identity) return next("idle", { reason: "ROBOT_RESTARTED" });
	if (lease.lease_epoch < base.epoch) return next("idle", { reason: "ROBOT_RESTARTED" });
	if (lease.lease_epoch === base.epoch && status !== "active") return keep;
	if (status === "clearing") return next("idle", lease.estop ? { reason: "ESTOP_ACTIVE" } : {});
	if (lease.estop) return next("idle", { reason: "ESTOP_ACTIVE" });
	// The same operator at another rank is another session, whose grant this isn't.
	if (status === "claiming" && lease.lease_epoch === base.epoch + 1n && lease.owner === owner && lease.rank === rank) {
		return next("active", { base: baseOf(lease), grant: state.grant });
	}
	if (status === "active" && lease.owner === owner && lease.rank === rank && lease.lease_epoch === base.epoch)
		return keep;
	return next("idle", { reason: "LEASE_LOST" });
}

/** Where to send commands, and as whom. */
export interface TeleopOptions {
	/**
	 * The command broadcast that the token may publish, `<prefix>/.ros/cmd/[rank-<n>/]<operator>`. It names the operator
	 * and their rank, so the relay has verified both by the time the robot reads a command.
	 */
	commandPath: string;
	/**
	 * Act at this rank if it is below the path's, to yield to others. It can't raise the rank. The lower rank has a path
	 * of its own, which the token has to allow as well.
	 */
	maxRank?: number;
	/** The lease epoch that the first {@link Teleop.claim} has to find, as its `expectedLeaseEpoch`. */
	expectedLeaseEpoch?: bigint;
}

/** @internal */
export interface Grant {
	prefix: string;
	operator: string;
	rank: number;
	commandPath: string;
}

/**
 * What {@link TeleopOptions} ask for. Throws on a path that isn't a command path and on a rank that isn't one.
 *
 * @internal
 */
export function grantOf(core: Core, { commandPath, maxRank }: TeleopOptions): Grant {
	const { prefix, operator, rank } = core.parseCommandPath(commandPath);
	const lowered = maxRank === undefined ? rank : core.clampRank(maxRank, rank);
	return {
		prefix,
		operator,
		rank: lowered,
		commandPath: lowered === rank ? commandPath : core.commandPath({ prefix, operator, rank: lowered }),
	};
}

/** Options of a {@link Teleop.claim}. */
export interface ClaimOptions {
	/**
	 * Claim only from this epoch, such as the one that the user was shown before they chose to take over. By default it is
	 * the newest epoch echoed.
	 */
	expectedLeaseEpoch?: bigint;
	/** Gives up, and releases a grant that still arrives. */
	signal?: AbortSignal;
}

/**
 * One operator's command session, from {@link Robot.teleop}. Opening it moves nothing and takes nothing: {@link claim}
 * takes control, {@link send} drives, and {@link close} gives control back.
 *
 * Heartbeats run by themselves while in control. If they stop, because the page froze or the link died, then the robot
 * stops and latches its E-stop after the lease's TTL.
 */
export class Teleop {
	/** The operator ID that {@link TeleopOptions.commandPath} grants. */
	readonly operator: string;
	/** The effective rank, after {@link TeleopOptions.maxRank}. */
	readonly rank: number;
	/** The command broadcast, at the effective rank. */
	readonly commandPath: string;

	readonly #lease: Getter<Lease | undefined>;
	readonly #twist: MessageType;
	readonly #state: Signal<TeleopState>;
	readonly #status = new Signal<TeleopStatus>("idle");
	readonly #reason = new Signal<TeleopError | undefined>(undefined);
	/** The tracks, and whether the robot reads both. */
	readonly #tracks = new Signal<{ lease: Track.Producer; motion: Datagram.Producer } | undefined>(undefined);
	readonly #ready = new Signal(false);
	readonly #effect = new Effect();
	#expected: bigint | undefined;
	#stamp = 0;
	#closing?: Promise<void>;
	/** Ends the wait for the echo of a release, for an E-stop sent meanwhile. */
	#preempt?: AbortController;
	#sentStopTrack?: Track.Producer;

	/** @internal */
	constructor(
		core: Core,
		origin: Getter<Origin.Table | undefined>,
		lease: Getter<Lease | undefined>,
		grant: Grant,
		expected: bigint | undefined,
		onClose: () => void,
	) {
		this.operator = grant.operator;
		this.rank = grant.rank;
		this.commandPath = grant.commandPath;
		this.#expected = expected;
		this.#lease = lease;
		this.#twist = new MessageType(core, TWIST);
		this.#state = new Signal<TeleopState>({
			owner: operatorKey(this.operator),
			rank: this.rank,
			status: "idle",
			lease: lease.peek(),
		});

		const path = Path.from(this.commandPath);
		this.#effect.run((effect) => {
			const table = effect.get(origin);
			if (!table) return;
			// Opened before the connection was there, by two handles: the first keeps the path, and this one closes, so that
			// nobody waits for an E-stop that it can't send.
			const open = commandPaths(table);
			if (open.has(this.commandPath)) {
				queueMicrotask(() => void this.close());
				return;
			}
			open.add(this.commandPath);
			effect.cleanup(() => open.delete(this.commandPath));
			// The table is the caller's. This only ever adds the one route, and takes that away again.
			const route = table.route(path, { hidden: true });
			effect.cleanup(() => route.close());
			const timescale = Time.Timescale.MICRO;
			const commands = route.broadcast.createTrack("lease", { timescale, priority: 127, maxAge: null });
			const motion = route.broadcast.createDatagrams("cmd_vel", { timescale, priority: 120 });
			if (!commands || !motion) throw new Error("a new command broadcast already has tracks");
			route.announce();
			effect.set(this.#tracks, { lease: commands, motion }, undefined);
			const { wanted } = commands.demand();
			effect.run((effect) => {
				effect.set(this.#ready, effect.get(wanted) && effect.get(motion.priority) !== undefined, false);
			});
		});
		this.#effect.cleanup(lease.subscribe(() => this.#sync()));
		this.#effect.cleanup(onClose);
		this.#effect.run((effect) => this.#beat(effect));
	}

	/** What this session is doing. Only `active` may {@link send}. */
	get status(): Getter<TeleopStatus> {
		return this.#status;
	}

	/** Why control ended or the last request failed, until the next request. */
	get reason(): Getter<TeleopError | undefined> {
		return this.#reason;
	}

	/**
	 * Take control of the robot, which stops it first if another operator of lower rank was driving. Resolves with the
	 * granted lease epoch once the robot echoes it, and rejects with a {@link TeleopError} if it doesn't.
	 *
	 * Control that ends, whoever ended it, is never claimed again by itself.
	 */
	async claim(options: ClaimOptions = {}): Promise<bigint> {
		const expected = options.expectedLeaseEpoch ?? this.#expected;
		return this.#request(options.signal, async (signal, send) => {
			let grant = 0n;
			while (grant === 0n) grant = crypto.getRandomValues(new BigUint64Array(1))[0];
			send({ kind: "claim", expected, grant });
			this.#expected = undefined;
			return until(
				this.#state,
				(state) => {
					if (state.status === "active") return state.base?.epoch;
					if (state.status === "stopping") throw new TeleopError("ESTOP_ACTIVE");
					if (state.status !== "claiming") throw new TeleopError(state.reason ?? "LEASE_LOST");
				},
				signal,
			);
		});
	}

	/**
	 * Drive, as a `cmd_vel` datagram under the confirmed lease epoch. Send at a steady rate: a late datagram is dropped,
	 * never replayed. Throws a {@link TeleopError} unless {@link status} is `active`.
	 */
	send(twist: Twist): void {
		this.#sync();
		const { status, base, reason } = this.#state.peek();
		const tracks = this.#tracks.peek();
		if (status !== "active" || !base || !tracks) throw new TeleopError(reason ?? "NOT_ACTIVE");
		const cdr = this.#twist.encode(twist);
		tracks.motion.write({ timestamp: this.#now(), payload: motionFrame(base.epoch, cdr) });
	}

	/**
	 * Stop the robot and latch its E-stop, whoever is in control and whatever this operator's rank. It is sent until the
	 * robot echoes it, through reconnects too. It works until {@link close} has finished. Aborting `signal` ends only the
	 * wait for that echo.
	 */
	async estop(options: { signal?: AbortSignal } = {}): Promise<void> {
		if (this.#effect.abort.aborted) throw new TeleopError("CLOSED");
		this.#sync();
		this.#dispatch({ kind: "estop" });
		if (this.#closing && this.#preempt) {
			// The stop takes the session back, and it closes again once the robot echoes it.
			this.#closing = undefined;
			this.#preempt.abort();
		}
		await until(
			this.#state,
			(state) => {
				if (state.status === "closed") throw new TeleopError("CLOSED");
				return state.status !== "stopping" || undefined;
			},
			options.signal ?? new AbortController().signal,
		);
	}

	/**
	 * Unlatch the E-stop, which takes a rank at least as high as the one it was latched at. The robot stays still, under
	 * nobody's control, until the next {@link claim}. Resolves once the robot echoes it.
	 */
	async clearEstop(options: { signal?: AbortSignal } = {}): Promise<void> {
		await this.#request(options.signal, async (signal, send) => {
			send({ kind: "clear" });
			await until(
				this.#state,
				(state) => {
					if (state.status === "stopping") throw new TeleopError("ESTOP_ACTIVE");
					if (state.reason) throw new TeleopError(state.reason);
					return state.status !== "clearing" || undefined;
				},
				signal,
			);
		});
	}

	/**
	 * Release control, if held, and retract the command broadcast. The release is sent at once, so it also works from a
	 * page's `pagehide`. Resolves once the robot echoes it, or after the lease's TTL, when the robot has stopped by itself.
	 * An E-stop that isn't echoed yet gets as long to go through. One sent before this resolves keeps the session open
	 * until the robot echoes it, or until the next call. Safe to call more than once.
	 */
	close(): Promise<void> {
		this.#closing ??= this.#shutdown();
		return this.#closing;
	}

	async #shutdown(): Promise<void> {
		const limit = timeoutSignal(Duration.millis(ttlOf(this.#lease.peek())), { signal: this.#effect.abort });
		const give = () => {};
		const stopped = (signal: AbortSignal) =>
			until(this.#state, (state) => state.status !== "stopping" || undefined, signal).catch(give);
		if (this.#state.peek().status === "stopping") await stopped(limit);
		const { owner, rank, status, base } = this.#state.peek();
		this.#dispatch({ kind: "close" });
		if (status === "active" || status === "claiming") {
			// A claim in flight is granted first and released after, so wait until both are through.
			const released = (lease: Lease | undefined) =>
				!lease || (moved(base, lease) && (lease.owner !== owner || lease.rank !== rank));
			this.#preempt = new AbortController();
			const { signal } = this.#preempt;
			await until(this.#lease, (lease) => released(lease) || undefined, AbortSignal.any([limit, signal])).catch(give);
			this.#preempt = undefined;
			if (signal.aborted) {
				await stopped(this.#effect.abort);
				return this.close();
			}
		}
		const tracks = this.#tracks.peek();
		tracks?.motion.finish();
		tracks?.lease.finish();
		this.#effect.close();
	}

	/** Run one claim or clear, bounded by the echo wait and turned into a {@link TeleopError} when that runs out. */
	async #request<T>(
		caller: AbortSignal | undefined,
		run: (signal: AbortSignal, send: (event: TeleopEvent) => void) => Promise<T>,
	): Promise<T> {
		this.#idle();
		const done = new AbortController();
		const signal = timeoutSignal(ECHO_WAIT, {
			signal: AbortSignal.any([done.signal, this.#effect.abort, ...(caller ? [caller] : [])]),
		});
		// Expire synchronously so an echo queued before the rejected wait's
		// catch handler cannot activate an already cancelled claim.
		const expire = () => this.#dispatch({ kind: "expire" });
		try {
			// A queued claim or clear belongs to the robot the operator saw when they asked.
			const identity = this.#lease.peek()?.broadcast_identity;
			await until(this.#ready, (ready) => ready || undefined, signal);
			await until(this.#lease, (lease) => lease, signal);
			return await run(signal, (event) => {
				// Another request may have gone first while this one waited for the robot.
				this.#idle();
				signal.throwIfAborted();
				this.#sync();
				if (identity !== undefined && this.#lease.peek()?.broadcast_identity !== identity)
					throw new TeleopError("ROBOT_RESTARTED");
				signal.addEventListener("abort", expire);
				this.#dispatch(event);
			});
		} catch (error) {
			if (error instanceof TeleopError || !signal.aborted) throw error;
			if (caller?.aborted) throw caller.reason;
			if (this.#closing) throw new TeleopError("CLOSED");
			throw new TeleopError(this.#ready.peek() && this.#lease.peek() ? "TIMEOUT" : "OFFLINE");
		} finally {
			signal.removeEventListener("abort", expire);
			done.abort();
		}
	}

	#idle(): void {
		const { status } = this.#state.peek();
		if (this.#closing) throw new TeleopError("CLOSED");
		if (status !== "idle") throw new TeleopError("BUSY");
	}

	/** Catch up with the echoed lease now rather than when its signal gets to this subscriber. */
	#sync(): void {
		const lease = this.#lease.peek();
		if (lease !== this.#state.peek().lease) this.#dispatch({ kind: "lease", lease });
	}

	#dispatch(event: TeleopEvent): void {
		const previous = this.#state.peek();
		const { state, send } = teleopStep(previous, event);
		if (state.status !== "stopping") this.#sentStopTrack = undefined;
		if (send) {
			// Without a track there is no robot to miss it: a grant is already lost, and an E-stop is sent again.
			// A release after a restart still belongs to the original grant.
			const identity = previous.base?.identity ?? previous.lease?.broadcast_identity ?? state.lease?.broadcast_identity;
			const lease = this.#tracks.peek()?.lease;
			if (lease) {
				lease.writeFrame({ timestamp: this.#now(), payload: commandFrame(send, identity) });
				if (send.kind === "estop") this.#sentStopTrack = lease;
			}
		}
		this.#state.set(state);
		this.#status.set(state.status);
		if (state.reason !== this.#reason.peek()?.code) {
			this.#reason.set(state.reason && new TeleopError(state.reason));
		}
	}

	/** Repeat what the robot has to keep hearing while the status calls for it. */
	#beat(effect: Effect): void {
		const status = effect.get(this.#status);
		if (status !== "active" && status !== "stopping") return;
		const tracks = effect.get(this.#tracks);
		if (!tracks) return;
		// If E-stop was triggered before the command track existed (fresh handle or reconnect), transmit it at once.
		if (status === "stopping" && this.#sentStopTrack !== tracks.lease) {
			this.#dispatch({ kind: "beat" });
		}
		const period = Duration.millis(ttlOf(this.#lease.peek()) / BEATS);
		const { abort } = effect;
		effect.spawn(async () => {
			while (!abort.aborted) {
				await sleep(period, { signal: abort }).catch(() => {});
				if (!abort.aborted) this.#dispatch({ kind: "beat" });
			}
		});
	}

	/** The robot refuses a command whose timestamp doesn't pass the one before. */
	#now(): Time.Timestamp {
		this.#stamp = Math.max(this.#stamp + 1, Math.floor(Time.Timestamp.now().asMicros()));
		return Time.Timestamp.fromMicros(this.#stamp);
	}
}

/** A `lease` frame. */
function commandFrame({ kind, epoch, grant }: LeaseCommand, identity: string | undefined): Uint8Array {
	const api = loadedCatalog();
	return api.arena(() => {
		const result = api.types.Option_Vec_u8.split(
			api.ros_catalog.encode_command(
				lend(api, kind),
				lend(api, String(epoch ?? null)),
				lend(api, String(grant ?? null)),
				lend(api, identity ?? ""),
			),
		);
		if (result.tag === "None") throw new Error("invalid lease command");
		return api.copyBytes(result.fields._0);
	});
}

/** Encode a cmd_vel datagram. @internal */
export function motionFrame(epoch: bigint, cdr: Uint8Array): Uint8Array {
	if (cdr.byteLength > MAX_CDR_BYTES) throw new RangeError(`command is ${cdr.byteLength} bytes`);
	const api = loadedCatalog();
	return api.arena(() => {
		const result = api.types.Option_Vec_u8.split(api.ros_catalog.encode_motion(epoch, lend(api, cdr)));
		if (result.tag === "None") throw new Error("invalid cmd_vel frame");
		return api.copyBytes(result.fields._0);
	});
}
