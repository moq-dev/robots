import { Duration, timeoutSignal, wall } from "@moq/clock";
import { Errors, Identity, type Origin, Path, StreamCode, Time, type Track } from "@moq/net";
import type { Getter } from "@moq/signals";
import type { Core } from "./core.js";
import { FrameError, readBoundedFrame } from "./frame.js";
import { isIdentity, type Lease } from "./lease.js";
import type { Live, Session } from "./live.js";
import type { MessageType } from "./message.js";
import {
	decodeFrame,
	encodeFrame,
	type Fence,
	MAX_RPC_FRAME_BYTES,
	MrpcError,
	type RpcFrame,
	type RpcStatusCode,
} from "./mrpc.js";
import { abortable, until } from "./wait.js";

/** The `moq-socket` roles and protocol, as `rs/moq-ros/src/rpc/socket.rs` names them. */
const ACCEPTOR = "robot";
const PROTOCOL = "ros-rpc";
/** As many calls as the robot works on at once. */
const MAX_CALLS = 64;
const MAX_DIALER_BYTES = 256;
/** The robot drops a dial that takes this long to rendezvous. */
const HANDSHAKE = Duration.secs(15);
/** The handshake and the robot's own 5 second limit on a service. */
const SERVICE_TIMEOUT_MS = 20_000;
/** The robot's 10 minute limit on a goal, and the handshake. */
const ACTION_LIMIT = Duration.secs(10 * 60 + 15);
/** How long a robot gets to confirm a cancelled goal before the stream is reset, which cancels it too. */
const CANCEL_WAIT = Duration.secs(15);
/** The last handshake at each callback path of a connection, which any number of robot handles share. */
const HANDSHAKES = new WeakMap<Origin.Table, Map<string, Promise<void>>>();

/**
 * Why a call failed: a status of the robot, or one that this side found out by itself. After `DISCONNECTED` or a local
 * `TIMEOUT` the request may or may not have taken effect.
 */
export type RpcErrorCode = RpcStatusCode | "DISCONNECTED" | "CLOSED";

/** A service call or action goal that did not succeed. */
export class RpcError extends Error {
	override readonly name = "RpcError";
	/** The lease that the robot judged the call by, when that is why it refused. */
	readonly lease?: Lease;
	/** The result that an aborted or cancelled goal still ended with. */
	readonly result?: unknown;
	constructor(
		readonly code: RpcErrorCode,
		message: string,
		details: { lease?: Lease; result?: unknown; cause?: unknown } = {},
	) {
		super(`${code}: ${message}`, details.cause === undefined ? undefined : { cause: details.cause });
		this.lease = details.lease;
		this.result = details.result;
	}
}

/**
 * The robot state that a call is made against. The robot refuses the call once either part is out of date, so an action
 * that was decided on by looking at old state never runs. Each part defaults to the newest {@link Robot.lease}.
 */
export interface FenceOptions {
	expectedLeaseEpoch?: bigint;
	expectedBroadcastIdentity?: string;
}

/** Options of {@link Robot.callService}. */
export interface CallOptions extends FenceOptions {
	/** Resets the call's stream. The robot drops the call, unless the server already has it. */
	signal?: AbortSignal;
	/** The limit on the whole call, 20 seconds by default. */
	timeoutMs?: number;
}

/** Options of {@link Robot.sendAction}. */
export interface GoalOptions<Feedback = unknown> extends FenceOptions {
	/** Called with each feedback message, in order. If it throws, the goal is cancelled and the error passed on. */
	onFeedback?: (feedback: Feedback) => void;
	/**
	 * Asks the robot to cancel the goal. The promise settles once the goal has ended, so that a caller knows when the robot
	 * is done: it rejects with this signal's reason, or still resolves if the goal succeeded first.
	 */
	signal?: AbortSignal;
}

/**
 * Calls services and actions as the dialer of a `moq-socket` rendezvous: it finds the robot's `.server` broadcast,
 * offers the request on a broadcast of its own under `.client/<operator>`, and reads the answer on the track of the
 * same name that the robot serves. Only a client that may publish the callback can make a call.
 *
 * @internal
 */
export class RpcClient {
	readonly #core: Core;
	readonly #origin: Getter<Origin.Table | undefined>;
	readonly #live: Live;
	readonly #prefix: string;
	readonly #closed: AbortSignal;
	#calls = 0;

	constructor(core: Core, origin: Getter<Origin.Table | undefined>, live: Live, prefix: string, closed: AbortSignal) {
		this.#core = core;
		this.#origin = origin;
		this.#live = live;
		this.#prefix = prefix;
		this.#closed = closed;
	}

	async call(operator: string, name: string, request: unknown, options: CallOptions): Promise<unknown> {
		const limit = Duration.millis(options.timeoutMs ?? SERVICE_TIMEOUT_MS);
		return this.#run(limit, options.signal, async (signal) => {
			const { types, catalog } = await this.#session(signal);
			const service = catalog.services.find((service) => service.name === name);
			if (!service) throw new RpcError("UNKNOWN_SERVICE", `the robot has no service ${name}`);
			const requestType = types.get(service.request_type, service.request_hash);
			const responseType = types.get(service.response_type, service.response_hash);
			const frame: RpcFrame = {
				kind: "ServiceRequest",
				typeHash: requestType.hash,
				fence: await this.#fence(options, signal),
				payload: requestType.encode(request),
			};
			let response: unknown;
			for await (const answer of this.#dial(operator, this.#core.servicePath(this.#prefix, name), frame, signal)) {
				response = payloadOf(answer, responseType);
			}
			return response;
		});
	}

	async send(operator: string, name: string, goal: unknown, options: GoalOptions): Promise<unknown> {
		const { signal: cancel, onFeedback } = options;
		cancel?.throwIfAborted();
		const ended = this.#run(ACTION_LIMIT, undefined, async (signal) => {
			// Until the goal is out there is nothing to cancel, so an abort ends the call at once.
			const before = AbortSignal.any([signal, ...(cancel ? [cancel] : [])]);
			const { types, catalog } = await this.#session(before);
			const action = catalog.actions.find((action) => action.name === name);
			if (!action) throw new RpcError("UNKNOWN_ACTION", `the robot has no action ${name}`);
			const goalType = types.get(action.goal_type, action.goal_hash);
			const resultType = types.get(action.result_type, action.result_hash);
			const feedbackType = types.get(action.feedback_type, action.feedback_hash);
			const frame: RpcFrame = {
				kind: "ActionGoal",
				typeHash: goalType.hash,
				fence: await this.#fence(options, before),
				payload: goalType.encode(goal),
			};
			const path = this.#core.actionPath(this.#prefix, name);
			let result: unknown;
			for await (const answer of this.#dial(operator, path, frame, signal, cancel)) {
				if (answer.kind === "ActionFeedback") {
					onFeedback?.(payloadOf(answer, feedbackType));
				} else if (answer.kind === "ActionResult") {
					result = payloadOf(answer, resultType);
					if (!answer.status) continue;
					throw new RpcError(answer.status.code, answer.status.message || `${name} did not succeed`, { result });
				}
			}
			return result;
		});
		return ended.catch((error) => {
			throw cancel?.aborted && error instanceof RpcError && error.code === "CANCELLED" ? cancel.reason : error;
		});
	}

	/** Bound a call, count it, and name the reason if it was cut short. */
	async #run<T>(
		limit: Duration,
		caller: AbortSignal | undefined,
		run: (signal: AbortSignal) => Promise<T>,
	): Promise<T> {
		if (this.#closed.aborted) throw new RpcError("CLOSED", "the robot handle is closed");
		caller?.throwIfAborted();
		if (this.#calls >= MAX_CALLS) throw new RpcError("BUSY", `${MAX_CALLS} calls are already in flight`);
		this.#calls++;
		const done = new AbortController();
		const parent = AbortSignal.any([done.signal, this.#closed, ...(caller ? [caller] : [])]);
		const signal = timeoutSignal(limit, { signal: parent });
		try {
			return await run(signal);
		} catch (error) {
			if (!signal.aborted || error instanceof RpcError) throw error;
			if (caller?.aborted) throw caller.reason;
			if (this.#closed.aborted) throw new RpcError("CLOSED", "the robot handle was closed");
			throw new RpcError("TIMEOUT", "the robot did not answer in time", { cause: error });
		} finally {
			this.#calls--;
			done.abort();
		}
	}

	#session(signal: AbortSignal): Promise<Session> {
		return until(this.#live.session, (session) => session, signal);
	}

	async #fence(options: FenceOptions, signal: AbortSignal): Promise<Fence> {
		const { expectedLeaseEpoch: epoch, expectedBroadcastIdentity: identity } = options;
		if (identity !== undefined && !isIdentity(identity)) throw new TypeError("invalid expectedBroadcastIdentity");
		if (epoch !== undefined && identity !== undefined) return { epoch, identity };
		const lease = await until(this.#live.lease, (lease) => lease, signal);
		return { epoch: epoch ?? lease.lease_epoch, identity: identity ?? lease.broadcast_identity };
	}

	/**
	 * Make one call and yield the robot's frames up to and including the one that ends it. A refusal throws. `cancel`
	 * sends an action's cancel request, and bounds what follows by {@link CANCEL_WAIT}.
	 */
	async *#dial(
		operator: string,
		path: string,
		request: RpcFrame,
		signal: AbortSignal,
		cancel?: AbortSignal,
	): AsyncGenerator<RpcFrame, void, undefined> {
		const dialer = this.#core.escape(operator);
		if (new TextEncoder().encode(dialer).byteLength > MAX_DIALER_BYTES || [ACCEPTOR, ".", ".."].includes(dialer)) {
			throw new TypeError(`operator ID ${JSON.stringify(operator)} cannot call`);
		}
		const encoded = encodeFrame(request);
		const done = new AbortController();
		const handshake = timeoutSignal(HANDSHAKE, { signal: AbortSignal.any([signal, done.signal]) });
		// Until the goal is out there is nothing to cancel, so an abort ends the call at once.
		const offer = AbortSignal.any([handshake, ...(cancel ? [cancel] : [])]);
		const cleanup: (() => void)[] = [() => done.abort()];
		let answered = false;
		try {
			const origin = await until(this.#origin, (table) => table, offer);
			const root = Path.from(path, ".server", ACCEPTOR);
			const incarnation = await discover(origin, root, offer);
			const requesting = origin.request(Path.join(root, incarnation));
			cleanup.push(() => requesting.close());
			const server = await abortable(requesting.broadcast(), offer);

			// An origin table holds one route of its own per path, so a second call would retract the callback of one that the
			// robot hasn't found yet. Calls therefore take turns until the robot reads theirs.
			const callback = Path.from(path, ".client", dialer);
			const release = await turn(origin, callback, offer);
			cleanup.push(release);

			const nonce = Array.from(crypto.getRandomValues(new Uint8Array(16)), (byte) =>
				byte.toString(16).padStart(2, "0"),
			);
			const seconds = Math.floor(wall().asUnixMillis() / 1000).toString(16);
			const name = `${PROTOCOL}/${dialer}/${ACCEPTOR}/${incarnation}/${seconds}-${nonce.join("")}`;
			// The nonce is the broadcast's identity too, which tells apart the processes that share an operator.
			const route = origin.route(callback, {
				hidden: true,
				identity: { id: Identity.parse(nonce.join("")), epoch: 0n },
			});
			cleanup.push(() => route.close());
			const output = route.broadcast.createTrack(name, { timescale: null, maxAge: null });
			if (!output) throw new Error("a new callback broadcast already has a track");
			cleanup.push(() => output.close());
			const at = Time.Timestamp.unscaled(0);
			const group = output.appendGroup({ timestamp: at, payload: encoded });
			const finish = () => {
				group.writeFrame({ timestamp: at, payload: new Uint8Array() });
				group.finish();
				output.finish();
			};
			const action = request.kind === "ActionGoal";
			if (!action) finish();
			route.announce();

			let limit = signal;
			if (cancel) {
				const expired = new AbortController();
				limit = AbortSignal.any([signal, expired.signal]);
				const onCancel = () => {
					const payload = encodeFrame({ ...request, kind: "ActionCancel", payload: new Uint8Array() });
					group.writeFrame({ timestamp: at, payload });
					const wait = timeoutSignal(CANCEL_WAIT, { signal: done.signal });
					wait.addEventListener("abort", () => expired.abort(cancel.reason), { once: true });
				};
				cancel.addEventListener("abort", onCancel, { once: true });
				cleanup.push(() => cancel.removeEventListener("abort", onCancel));
			}

			const input = server
				.track(name)
				.subscribe({ ranges: [{ order: "ascending" }] })
				.ordered();
			cleanup.push(() => input.close());
			const answer = firstGroup(input, done.signal);
			// The robot either reads the callback, which ends this turn, or answers without doing so, which ends the call.
			until(output.subscription, (subscription) => subscription, done.signal).then(release, () => {});
			const frames = await abortable(answer, AbortSignal.any([handshake, limit]));
			answered = true;
			release();

			let accepted = false;
			for (;;) {
				const frame = await readFrame(frames, limit);
				const ended = judge(request, frame, accepted);
				accepted ||= frame.kind === "ActionAccepted";
				if (!ended) {
					yield frame;
					continue;
				}
				await abortable(readEnd(frames, input), limit);
				if (action) finish();
				yield frame;
				return;
			}
		} catch (error) {
			throw translate(error, !answered && handshake.aborted && !signal.aborted && !cancel?.aborted);
		} finally {
			// Anything that wasn't finished above is reset by this, which is how the robot learns of an abort.
			for (const run of cleanup.reverse()) run();
		}
	}
}

/** Wait for the calls ahead at a callback path. Returns what ends this one's turn. */
async function turn(origin: Origin.Table, path: string, signal: AbortSignal): Promise<() => void> {
	const handshakes = HANDSHAKES.get(origin) ?? new Map<string, Promise<void>>();
	HANDSHAKES.set(origin, handshakes);
	const ahead = handshakes.get(path) ?? Promise.resolve();
	const mine = Promise.withResolvers<void>();
	const queue = ahead.then(() => mine.promise);
	handshakes.set(path, queue);
	queue.then(() => {
		if (handshakes.get(path) === queue) handshakes.delete(path);
	});
	try {
		await abortable(ahead, signal);
	} catch (error) {
		mine.resolve();
		throw error;
	}
	return mine.resolve;
}

/** Find the robot process that serves an endpoint. Each names itself with 16 hex digits. */
async function discover(origin: Origin.Table, root: Path.Valid, signal: AbortSignal): Promise<Path.Valid> {
	const listing = origin.announced(root, { hidden: true });
	const close = () => listing.close();
	signal.addEventListener("abort", close, { once: true });
	try {
		for (;;) {
			const event = await abortable(listing.next(), signal);
			if (!event) throw new RpcError("DISCONNECTED", "the listing of servers ended");
			const suffix = event.kind === "present" ? Path.stripPrefix(root, event.prefix) : null;
			if (suffix && /^[0-9a-f]{16}$/.test(suffix)) return suffix;
		}
	} finally {
		signal.removeEventListener("abort", close);
		listing.close();
	}
}

type Group = NonNullable<Awaited<ReturnType<Track.Ordered["nextGroup"]>>>;

async function firstGroup(input: Track.Ordered, done: AbortSignal): Promise<Group> {
	const group = await input.nextGroup();
	if (!group) throw new RpcError("DISCONNECTED", "the robot ended the call without an answer");
	// Closing the track leaves the group open. A late answer can even outlive the aborted handshake.
	if (done.aborted) group.close();
	else done.addEventListener("abort", () => group.close(), { once: true });
	return group;
}

/** Read one MRPC frame, refusing its announced size before its payload is buffered here. */
async function readFrame(group: Group, signal: AbortSignal): Promise<RpcFrame> {
	const frame = await abortable(group.nextFrame(), signal);
	if (!frame || frame.size === 0) throw new RpcError("DISCONNECTED", "the robot ended the call early");
	let payload: Uint8Array;
	try {
		payload = await readBoundedFrame(frame, MAX_RPC_FRAME_BYTES, signal, "RPC frame");
	} catch (error) {
		if (error instanceof FrameError) throw new MrpcError(error.message, { cause: error });
		throw error;
	}
	return decodeFrame(payload);
}

/** The robot closes its half with an empty frame, and nothing may follow it. */
async function readEnd(group: Group, input: Track.Ordered): Promise<void> {
	const frame = await group.nextFrame();
	if (frame?.size === 0 && !(await group.nextFrame())) {
		const extra = await input.nextGroup();
		if (!extra) return;
		extra.close();
	}
	throw new MrpcError("the call went on after its last frame");
}

/** Check a frame against the call it answers, and return whether it ends the call. Throws the robot's refusal. */
function judge(request: RpcFrame, { kind, fence, status }: RpcFrame, accepted: boolean): boolean {
	// A robot that could not read the fence has none to echo, and sends the one it expected.
	const fresh =
		status?.code === "MISSING_FENCE" &&
		status.lease?.broadcast_identity === fence.identity &&
		status.lease.lease_epoch === fence.epoch;
	const echoed = fence.identity === request.fence.identity && fence.epoch === request.fence.epoch;
	if (!echoed && !fresh) throw new MrpcError("the answer has another call's fence");
	if (kind === "Status" && status && status.code !== "OK") {
		throw new RpcError(status.code, status.message || "the robot refused the call", { lease: status.lease });
	}
	if (request.kind === "ServiceRequest" && kind === "ServiceResponse") return true;
	if (request.kind === "ActionGoal") {
		if (kind === "ActionAccepted" && !accepted) return false;
		if (accepted && (kind === "ActionFeedback" || (kind === "ActionCancel" && status))) return false;
		if (accepted && kind === "ActionResult") return true;
	}
	throw new MrpcError(`unexpected ${kind} in answer to ${request.kind}`);
}

function payloadOf(frame: RpcFrame, type: MessageType): unknown {
	// A goal can end without a result of its own.
	if (frame.status && frame.payload.length === 0) return undefined;
	if (frame.typeHash !== type.hash) {
		throw new RpcError("TYPE_MISMATCH", `the robot answered with ${frame.typeHash}, not ${type.name}`);
	}
	return type.decode(frame.payload);
}

function translate(error: unknown, unanswered: boolean): unknown {
	if (error instanceof Errors.Stream) {
		if (error.code === StreamCode.app(1))
			return new RpcError("BUSY", "the robot is at its call limit", { cause: error });
		if (error.code === StreamCode.app(2)) {
			return new RpcError("REPLAY", "the robot refused the dial: check this clock", { cause: error });
		}
		return new RpcError("DISCONNECTED", "the call's stream was reset", { cause: error });
	}
	return unanswered ? new RpcError("TIMEOUT", "the robot did not take the call", { cause: error }) : error;
}
