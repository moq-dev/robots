import { Duration, timeoutSignal } from "@moq/clock";
import type { Frame, Track } from "@moq/net";
import { Effect, type Getter, Signal } from "@moq/signals";
import type { Core } from "./core.js";
import { RETRY, type Session } from "./live.js";
import type { MessageType } from "./message.js";
import { MAX_BULK_PAYLOAD_BYTES, MessageTypeError } from "./message.js";
import { abortable, asError, until } from "./wait.js";

/** The most retained samples a robot resends in one group of a `transient_local` topic. */
const MAX_RETAINED_FRAMES = 4096;

/** What to read from a topic, and how far behind. */
export interface SubscribeOptions {
	/**
	 * How long, in milliseconds, a sample stays worth delivering once a newer one exists. Zero reads only the newest and
	 * skips whatever a slow link or reader falls behind on. By default the robot's own QoS for the topic decides.
	 */
	maxDelay?: number;
	/** Also give each sample's CDR frame as `raw`. */
	rawBytes?: boolean;
	/**
	 * Start at the sample that was current at this time instead of now: a robot clock time in microseconds, as
	 * {@link Sample.stamp}, or a `Date`. It reaches back as far as the robot's RAM buffer or the archive behind the URL.
	 */
	fromTime?: bigint | Date;
}

/** One message of a topic. */
export interface Sample<T = unknown> {
	/** The robot clock time in microseconds when the bridge took the message from DDS. */
	stamp: bigint;
	/**
	 * The message. Byte sequences are zero-copy views of the frame, `Int8Array` for `int8` and `Uint8Array` for `uint8`, `byte` and `char`.
	 * 64-bit integers are decimal strings, and a NaN or infinite float is `null`.
	 */
	value: T;
	/** The CDR frame that `value` came from, with `rawBytes`. Its memory is shared: treat it as read-only. */
	raw?: Uint8Array;
}

/** Where a broken-off read picks up again on the same robot process. */
interface Cursor {
	identity: unknown;
	stamp: bigint;
	count: number;
}

/**
 * A topic's messages, from {@link Robot.subscribe}: an async iterable that reads every sample, or {@link latest} for
 * the newest. Each iteration is a read of its own, and both follow the robot through reconnects and restarts.
 */
export class TopicSubscription<T = unknown> implements AsyncIterable<Sample<T>> {
	/** The topic's full name. */
	readonly topic: string;
	readonly #track: string;
	readonly #session: Getter<Session | undefined>;
	readonly #options: SubscribeOptions;
	readonly #close = new AbortController();
	readonly #latest = new Signal<Sample<T> | undefined>(undefined);
	readonly #error = new Signal<Error | undefined>(undefined);
	#following?: Effect;

	/** @internal */
	constructor(
		core: Core,
		session: Getter<Session | undefined>,
		topic: string,
		options: SubscribeOptions,
		onClose: () => void,
	) {
		const { maxDelay, fromTime } = options;
		if (maxDelay !== undefined && !(maxDelay >= 0)) throw new RangeError(`maxDelay ${maxDelay} is not a duration`);
		if (typeof fromTime === "bigint" && fromTime < 0n) throw new RangeError("fromTime is negative");
		if (fromTime instanceof Date && Number.isNaN(fromTime.getTime())) throw new RangeError("fromTime is invalid");
		this.topic = topic;
		this.#track = core.topicTrack(topic);
		this.#session = session;
		this.#options = { ...options };
		this.#close.signal.addEventListener("abort", onClose, { once: true });
	}

	/** The newest sample, or `undefined` before the first. The first use starts reading. */
	get latest(): Getter<Sample<T> | undefined> {
		if (!this.#following && !this.#close.signal.aborted) {
			const effect = new Effect();
			this.#following = effect;
			effect.spawn(async () => {
				try {
					for await (const sample of this.#read(true)) this.#latest.set(sample);
				} catch (error) {
					this.#error.set(asError(error));
				}
			});
		}
		return this.#latest;
	}

	/** Why samples stopped. Once {@link latest} starts, only its reader reports and clears this error. */
	get error(): Getter<Error | undefined> {
		return this.#error;
	}

	/** End every iteration and stop {@link latest}. Safe to call more than once. */
	close(): void {
		this.#close.abort();
		this.#following?.close();
	}

	/**
	 * Every sample from here on, oldest first. It waits while the robot is offline or doesn't have the topic, ends on
	 * {@link close} or where a recording does, and throws on a frame that isn't its type.
	 */
	[Symbol.asyncIterator](): AsyncGenerator<Sample<T>, void, undefined> {
		return this.#read(false);
	}

	async *#read(latest: boolean): AsyncGenerator<Sample<T>, void, undefined> {
		const closed = this.#close.signal;
		let cursor: Cursor | undefined;
		let hash: string | undefined;
		let problem: Error | undefined;
		while (!closed.aborted) {
			const found = await until(this.#session, (session) => this.#find(session), closed).catch((error) => {
				if (closed.aborted) return undefined;
				throw error;
			});
			if (!found) return;
			const { session, type, retained } = found;
			hash ??= type.hash;
			if (type.hash !== hash) throw new MessageTypeError(`${this.topic} changed its type to ${type.name}`);

			const { broadcast } = session;
			if (cursor && cursor.identity !== broadcast.identity) cursor = undefined;
			// On reconnect the first group can replay the last microsecond, including multiple frames.
			let replay = cursor?.count ?? 0;
			const track = broadcast
				.track(this.#track)
				.subscribe({ ranges: [this.#range(session, cursor)] })
				.ordered();
			const stop = new AbortController();
			const close = () => {
				stop.abort();
				track.close();
			};
			closed.addEventListener("abort", close, { once: true });
			// The relay may keep the old process's track open, with nothing more to come on it.
			let replaced = false;
			const unsubscribe = this.#session.subscribe((next) => {
				if (!next || next.broadcast === broadcast) return;
				replaced = true;
				close();
			});
			try {
				const diff = retained ? new SnapshotDiff() : undefined;
				for await (const { stamp, payload } of frames(track, stop.signal, diff, this.#options)) {
					if (cursor && stamp < cursor.stamp) continue;
					if (cursor?.stamp === stamp && replay > 0) {
						replay--;
						continue;
					}
					replay = 0;
					cursor = { identity: broadcast.identity, stamp, count: cursor?.stamp === stamp ? cursor.count + 1 : 1 };
					const value = type.decode(payload) as T;
					if (latest || (!this.#following && problem && this.#error.peek() === problem)) this.#error.set(undefined);
					yield {
						stamp,
						value,
						...(this.#options.rawBytes ? { raw: payload } : {}),
					};
				}
				if (replaced) continue;
				// Only a publisher that declared the track's end ends it cleanly. A bridge never does, but an archive can.
				return;
			} catch (error) {
				if (!(error instanceof TrackLost)) throw error;
				if (!closed.aborted && (latest || !this.#following)) {
					problem = asError(error.cause);
					this.#error.set(problem);
				}
			} finally {
				unsubscribe();
				closed.removeEventListener("abort", close);
				track.close();
			}
			// The topic left, or the robot did. A new process is news at once, while the same one needs time to list it again.
			await until(
				this.#session,
				(next) => (next && next.broadcast !== broadcast ? true : undefined),
				timeoutSignal(RETRY, { signal: closed }),
			).catch(() => {});
		}
	}

	#find(session: Session | undefined): { session: Session; type: MessageType; retained: boolean } | undefined {
		const topic = session?.catalog.topics.find((topic) => topic.name === this.topic);
		if (!session || !topic) return undefined;
		return {
			session,
			type: session.types.get(topic.type_name, topic.type_hash),
			retained: topic.qos_profile.includes("transient_local"),
		};
	}

	#range({ catalog }: Session, cursor: Cursor | undefined): Track.Range {
		const { fromTime, maxDelay } = this.#options;
		// A reader that is to skip nothing also gets what the robot still has of an outage.
		if (cursor && (fromTime !== undefined || maxDelay === undefined)) {
			return { start: cursor.stamp, order: "ascending" };
		}
		if (fromTime !== undefined) {
			if (typeof fromTime === "bigint") return { start: fromTime, order: "ascending" };
			if (!catalog.clock) throw new Error("the robot's clock is not set, so fromTime has to be a robot clock time");
			const start = BigInt(fromTime.getTime()) * 1000n - BigInt(catalog.clock.unix_origin_us);
			return { start: start < 0n ? 0n : start, order: "ascending" };
		}
		const max = maxDelay === undefined ? null : Duration.millis(maxDelay);
		return { start: { live: { min: Duration.ZERO, max } }, order: "ascending" };
	}
}

interface Received {
	stamp: bigint;
	payload: Uint8Array;
}

/** The track broke off, unlike a frame that could not be decoded. */
class TrackLost extends Error {}

// A frame can outlive a reader when other subscribers still want it. Stop collecting at
// cancellation, even if the producer keeps writing. Grow with actual bytes, not the header.
async function payloadOf(frame: Frame.Consumer, signal: AbortSignal): Promise<Uint8Array> {
	if (frame.created !== undefined) return frame.readAll();
	let buffer = new Uint8Array();
	let used = 0;
	for (;;) {
		signal.throwIfAborted();
		const chunk = await abortable(frame.readChunk(), signal);
		if (!chunk) return buffer;
		const size = used + chunk.length;
		if (size > buffer.length) {
			const grown = new Uint8Array(Math.min(frame.size, Math.max(size, buffer.length * 2)));
			grown.set(buffer);
			buffer = grown;
		}
		buffer.set(chunk, used);
		used = size;
	}
}

/**
 * Each new frame of a track, in order, until its declared end or `stop`. Throws {@link TrackLost} if it breaks off
 * before.
 */
async function* frames(
	track: Track.Ordered,
	stop: AbortSignal,
	diff: SnapshotDiff | undefined,
	options: SubscribeOptions,
): AsyncGenerator<Received, void, undefined> {
	let expires = options.fromTime === undefined && options.maxDelay !== undefined ? true : undefined;
	const next = () =>
		track.nextGroup().catch((cause) => {
			if (stop.aborted) return undefined;
			throw new TrackLost("topic track lost", { cause });
		});
	for (;;) {
		const group = await next();
		if (!group) return;
		try {
			const cut = new AbortController();
			const header = () =>
				group.nextFrame().catch(() => {
					cut.abort();
					return undefined;
				});
			let pending: ReturnType<typeof header> | undefined;
			for (;;) {
				// Closing the track leaves this group open.
				const frame = await abortable(pending ?? header(), stop).catch(() => undefined);
				if (stop.aborted) return;
				if (!frame) {
					const repeated = cut.signal.aborted ? diff?.abandon() : diff?.finish();
					if (repeated) yield repeated;
					break;
				}
				if (frame.size > MAX_BULK_PAYLOAD_BYTES) throw new RangeError(`topic frame is ${frame.size} bytes`);
				// Only the group observes maxDelay. While a frame is incomplete, waiting for its
				// successor makes expiry interrupt the payload read. Keep that header for the next turn.
				// A lossless group should keep reading its original route until the payload finishes.
				pending = undefined;
				if (frame.created === undefined) {
					expires ??= (await track.info()).maxAge !== null;
					if (expires) pending = header();
				}
				const signal = pending ? AbortSignal.any([stop, cut.signal]) : stop;
				const payload = await payloadOf(frame, signal).catch(() => undefined);
				if (stop.aborted) return;
				if (!payload) {
					diff?.abandon();
					break;
				}
				const received = { stamp: BigInt(Math.floor(frame.timestamp.asMicros())), payload };
				if (!diff || diff.push(received)) yield received;
			}
		} finally {
			group.close();
		}
	}
}

const rotate = (value: number, bits: number) => (value << bits) | (value >>> (32 - bits));

/**
 * The length and a 64-bit hash of a payload, so that what was seen takes the same room however large the samples are.
 * The rounds are those of xxHash32 in two lanes, the second of which also takes in the first. A robot that forges a
 * collision only hides a sample of its own.
 */
function fingerprint(payload: Uint8Array): string {
	const { byteLength } = payload;
	const view = new DataView(payload.buffer, payload.byteOffset, byteLength);
	let first = 0x9e3779b1;
	let second = 0x85ebca77;
	const round = (word: number) => {
		first = Math.imul(rotate((first + Math.imul(word, 0x85ebca77)) | 0, 13), 0x9e3779b1);
		second = Math.imul(rotate((second + Math.imul(word, 0xc2b2ae3d)) | 0, 17) ^ first, 0x27d4eb2f);
	};
	let offset = 0;
	for (; offset + 4 <= byteLength; offset += 4) round(view.getUint32(offset, true));
	for (; offset < byteLength; offset++) round(view.getUint8(offset));
	return `${byteLength}:${first}:${second}`;
}

/**
 * Picks the new samples out of `transient_local` groups, as `SnapshotDiff` of the `moq-ros` CLI does. The robot resends
 * every retained sample in each group so that one group holds the full state, so most frames repeat the group before.
 *
 * @internal
 */
export class SnapshotDiff {
	#previous = new Map<string, number>();
	#current = new Map<string, number>();
	#frames = 0;
	#fresh = false;
	#last?: Received;

	/** Whether the group before didn't have this sample. */
	push(received: Received): boolean {
		if (++this.#frames > MAX_RETAINED_FRAMES) throw new RangeError("a topic group exceeds the retained sample limit");
		const key = fingerprint(received.payload);
		const count = (this.#current.get(key) ?? 0) + 1;
		this.#current.set(key, count);
		const fresh = count > (this.#previous.get(key) ?? 0);
		this.#fresh ||= fresh;
		this.#last = received;
		return fresh;
	}

	/**
	 * End a group that was read whole. The robot only sends one for a new sample, so if nothing in it is new then a
	 * publisher repeated a retained value: that is the last frame, the newest of a single writer.
	 */
	finish(): Received | undefined {
		const repeated = this.#fresh ? undefined : this.#last;
		this.#previous = this.#current;
		this.#reset();
		return repeated;
	}

	/** End a group that was cut short: what it didn't get to can still repeat. */
	abandon(): undefined {
		for (const [key, count] of this.#current) {
			this.#previous.set(key, Math.max(count, this.#previous.get(key) ?? 0));
		}
		// A peer that never completes a group must not grow this forever.
		if (this.#previous.size > MAX_RETAINED_FRAMES) this.#previous = this.#current;
		this.#reset();
	}

	#reset(): void {
		this.#current = new Map();
		this.#frames = 0;
		this.#fresh = false;
		this.#last = undefined;
	}
}
