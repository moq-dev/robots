import { Duration, timeoutSignal } from "@moq/clock";
import type { Broadcast } from "@moq/net";
import { type CatalogDescription, type CatalogType, MAX_SCHEMA_BYTES, parseTypeDocument } from "./catalog.js";
import { CdrError, type Core, toJson } from "./core.js";
import { abortable } from "./wait.js";

/** A schema cannot be used: it is missing, invalid, or doesn't hash to what the catalog/track claims. */
export class MessageTypeError extends Error {
	override readonly name = "MessageTypeError";
}

type Bytes = (value: unknown, base: number, field: string) => unknown;
type Project = (value: unknown, bytes: Bytes) => unknown;

// ros_cdr/src/wire.rt bounds the entire metadata-mode CDR frame, including its header.
/** @internal */
export const MAX_BULK_PAYLOAD_BYTES = 64 * 1024 * 1024;
/** Maximum cached schemas per {@link SchemaStore}. @internal */
export const MAX_CACHED_SCHEMAS = 512;
/** Maximum raw schema bytes retained across one {@link SchemaStore} (16 MiB). @internal */
export const MAX_CACHED_SCHEMA_BYTES = 16 * 1024 * 1024;
/** Upper bound on fetching one `schema/<RIHS01>` track so a slow peer cannot stall a caller forever. @internal */
export const DEFAULT_SCHEMA_FETCH_TIMEOUT = Duration.secs(5);

/** `rcl_interfaces` type IDs are a shape times 48 plus a base: a scalar, a fixed, a bounded, or an unbounded sequence. */
const SHAPE = 48;
const NESTED = 1;
/** The one-byte bases, whose sequences the codec describes by position instead of copying. */
const BYTES = new Set([2, 3, 13, 16]);
const INT8 = 2;

/** Project every byte sequence in a message. Messages are copied, not changed. */
function projector(
	name: string,
	types: Map<string, CatalogDescription>,
	// One entry per type, or a hostile definition could make this exponential. `null` marks a type under construction.
	known = new Map<string, Project | undefined | null>(),
): Project | undefined {
	const seen = known.get(name);
	if (seen === null) throw new MessageTypeError(`${name} contains itself`);
	if (known.has(name)) return seen;
	known.set(name, null);

	const description = types.get(name);
	if (!description) throw new MessageTypeError(`the definition has no ${name}`);
	const fields: [string, Project][] = [];
	for (const { name: field, type } of description.fields) {
		const base = type.type_id % SHAPE;
		const sequence = type.type_id >= SHAPE;
		if (base === NESTED) {
			const nested = projector(type.nested_type_name, types, known);
			if (!nested) continue;
			fields.push([
				field,
				sequence ? (value, bytes) => (Array.isArray(value) ? value.map((item) => nested(item, bytes)) : value) : nested,
			]);
		} else if (sequence && BYTES.has(base)) {
			const path = `${name}.${field}`;
			fields.push([field, (value, bytes) => bytes(value, base, path)]);
		}
	}
	const project: Project | undefined =
		fields.length === 0
			? undefined
			: (value, bytes) => {
					// A caller's value can be anything, which the codec then refuses.
					if (typeof value !== "object" || value === null || Array.isArray(value)) return value;
					const message: Record<string, unknown> = { ...value };
					for (const [field, project] of fields) {
						if (Object.hasOwn(message, field)) message[field] = project(message[field], bytes);
					}
					return message;
				};
	known.set(name, project);
	return project;
}

function view(value: unknown, frame: Uint8Array, base: number, field: string) {
	const { offset, length } = value as { offset: number; length: number };
	if (!(offset >= 0 && length >= 0 && offset + length <= frame.byteLength)) {
		throw new RangeError(`${field} lies outside its frame`);
	}
	return base === INT8
		? new Int8Array(frame.buffer, frame.byteOffset + offset, length)
		: frame.subarray(offset, offset + length);
}

/** The blob codec needs a span for every byte sequence, including plain arrays mixed with views. */
class Blobs {
	#parts: Uint8Array[] = [];
	#size = 0;

	add(value: unknown, base: number, field: string) {
		const offset = this.#size;
		let bytes: Uint8Array;
		if (value instanceof ArrayBuffer) bytes = new Uint8Array(value);
		else if (value instanceof Uint8Array || value instanceof Int8Array)
			bytes = new Uint8Array(value.buffer, value.byteOffset, value.byteLength);
		else {
			if (!Array.isArray(value) && !(ArrayBuffer.isView(value) && !(value instanceof DataView)))
				throw new CdrError("InvalidJson", field);
			const items = value as ArrayLike<number>;
			if (items.length > MAX_BULK_PAYLOAD_BYTES - offset) throw new CdrError("PayloadTooLarge", field);
			const min = base === INT8 ? -128 : 0;
			bytes = Uint8Array.from(items, (item) => {
				if (!Number.isInteger(item) || item < min || item > min + 255) throw new CdrError("InvalidJson", field);
				return item;
			});
		}
		this.#size += bytes.length;
		if (this.#size > MAX_BULK_PAYLOAD_BYTES) throw new CdrError("PayloadTooLarge", field);
		this.#parts.push(bytes);
		return { offset, length: bytes.length };
	}

	join() {
		if (this.#parts.length === 1) return this.#parts[0];
		const bytes = new Uint8Array(this.#size);
		let at = 0;
		for (const part of this.#parts) {
			bytes.set(part, at);
			at += part.length;
		}
		return bytes;
	}
}

/**
 * A ROS message type whose definition hashes to its RIHS01 hash, compiled once for repeated conversion.
 *
 * @internal
 */
export class MessageType {
	readonly name: string;
	readonly hash: string;
	readonly #core: Core;
	readonly #schema: Uint8Array;
	readonly #views: Project | undefined;
	readonly #definition: string;

	constructor(core: Core, type: CatalogType) {
		const { type_description: root, referenced_type_descriptions: references } = type.definition;
		this.#core = core;
		this.name = type.type_name;
		if (root.type_name !== this.name) {
			throw new MessageTypeError(`${this.name} does not match definition ${root.type_name}`);
		}
		this.#definition = JSON.stringify(type.definition);
		try {
			this.hash = core.hashTypeDescription(this.#definition);
		} catch (error) {
			if (error instanceof CdrError) {
				throw new MessageTypeError(`${this.name} hashes to nothing (${error.code}), not ${type.type_hash}`, {
					cause: error,
				});
			}
			throw error;
		}
		if (this.hash !== type.type_hash) {
			throw new MessageTypeError(`${this.name} hashes to ${this.hash || "nothing"}, not ${type.type_hash}`);
		}
		this.#schema = core.compileTypeDescription(this.#definition);
		const types = new Map([...references, root].map((entry) => [entry.type_name, entry]));
		this.#views = projector(this.name, types);
	}

	/** Signed and unsigned byte sequences are zero-copy views of the CDR frame. */
	decode(frame: Uint8Array): unknown {
		const value: unknown = JSON.parse(this.#core.decode(this.#schema, frame, "metadata"));
		return this.#views ? this.#views(value, (item, base, field) => view(item, frame, base, field)) : value;
	}

	/** Encode a value as CDR, such as one from {@link decode}. */
	encode(value: unknown): Uint8Array {
		if (!this.#views) return this.#core.encode(this.#schema, toJson(value));
		const blobs = new Blobs();
		const projected = this.#views(value, (item, base, field) => blobs.add(item, base, field));
		return this.#core.encodeWithBlobs(this.#schema, toJson(projected), blobs.join());
	}

	/** The JSON Schema of this type's JSON form. */
	jsonSchema(): unknown {
		try {
			return JSON.parse(this.#core.jsonSchemaFromTypeDescription(this.#definition));
		} catch (error) {
			if (error instanceof CdrError) {
				throw new MessageTypeError(`${this.name} has no JSON Schema (${error.code})`, { cause: error });
			}
			throw error;
		}
	}
}

interface BoundedFrame {
	readonly size: number;
	readChunk(): Promise<Uint8Array | undefined>;
}

const EMPTY = new Uint8Array(0);

/** Read one bounded MoQ schema frame chunk-by-chunk up to `limit` bytes, failing closed on overflow or truncation. */
async function readBoundedSchemaFrame(frame: BoundedFrame, limit: number, signal: AbortSignal): Promise<Uint8Array> {
	const declared = frame.size;
	if (!Number.isSafeInteger(declared) || declared < 0 || declared > limit) {
		throw new MessageTypeError(`schema frame is ${declared} bytes, above ${limit}`);
	}
	signal.throwIfAborted();
	const chunks: Uint8Array[] = [];
	let used = 0;
	for (;;) {
		signal.throwIfAborted();
		const chunk = await abortable(frame.readChunk(), signal);
		if (!chunk) break;
		if (chunk.byteLength === 0) continue;
		const next = used + chunk.byteLength;
		if (next > declared) {
			throw new MessageTypeError(`schema frame overflowed declared size of ${declared} bytes`);
		}
		chunks.push(chunk);
		used = next;
	}
	if (used !== declared) {
		throw new MessageTypeError(`schema frame truncated after ${used} of ${declared} bytes`);
	}
	if (chunks.length === 0) return EMPTY;
	if (chunks.length === 1) return chunks[0];
	const out = new Uint8Array(used);
	let offset = 0;
	for (const chunk of chunks) {
		out.set(chunk, offset);
		offset += chunk.byteLength;
	}
	return out;
}

/** Validate raw `schema/<RIHS01>` bytes through Rattle (`ros_catalog` + `ros_schema`/`ros_cdr`) and compile once. @internal */
export function verifyTypeDocumentBytes(
	core: Core,
	bytes: Uint8Array,
	expectedName: string,
	expectedHash: string,
): MessageType {
	let trackName: string;
	try {
		trackName = core.schemaTrack(expectedHash);
	} catch (error) {
		throw new MessageTypeError(`invalid canonical RIHS01 hash for ${expectedName}: ${expectedHash}`, { cause: error });
	}
	if (!trackName) throw new MessageTypeError(`invalid canonical RIHS01 hash for ${expectedName}: ${expectedHash}`);
	let doc: ReturnType<typeof parseTypeDocument>;
	try {
		doc = parseTypeDocument(bytes);
	} catch (error) {
		throw new MessageTypeError(`invalid schema document for ${expectedName} (${expectedHash})`, { cause: error });
	}
	if (doc.type_hash !== expectedHash) {
		throw new MessageTypeError(
			`schema track RIHS01 mismatch for ${expectedName}: document ${doc.type_hash} != expected ${expectedHash}`,
		);
	}
	if (doc.type_name !== expectedName) {
		throw new MessageTypeError(
			`schema type_name mismatch for ${expectedHash}: document ${doc.type_name} != catalog ${expectedName}`,
		);
	}
	return new MessageType(core, doc);
}

/** Transient transport or timeout error while fetching a `schema/<RIHS01>` track. @internal */
export class SchemaFetchError extends Error {
	constructor(message: string, options?: ErrorOptions) {
		super(message, options);
		this.name = "SchemaFetchError";
	}
}

interface CacheEntry {
	type: MessageType;
	weight: number;
}

/**
 * Shared bounded LRU cache of RIHS01-verified schemas keyed by canonical RIHS01 hash,
 * reusable across topics, services, actions, and robots in the same process/browser session.
 *
 * @internal
 */
export class SchemaStore {
	readonly #maxEntries: number;
	readonly #maxBytes: number;
	readonly #timeout: Duration;
	// Map preserves insertion order; delete+set on hit keeps LRU at the front.
	readonly #cache = new Map<string, CacheEntry>();
	readonly #inFlight = new WeakMap<Broadcast.Consumer, Map<string, Promise<MessageType>>>();
	#bytes = 0;

	constructor(options: { maxEntries?: number; maxBytes?: number; timeout?: Duration } = {}) {
		this.#maxEntries = options.maxEntries ?? MAX_CACHED_SCHEMAS;
		this.#maxBytes = options.maxBytes ?? MAX_CACHED_SCHEMA_BYTES;
		this.#timeout = options.timeout ?? DEFAULT_SCHEMA_FETCH_TIMEOUT;
	}

	get size(): number {
		return this.#cache.size;
	}

	get bytes(): number {
		return this.#bytes;
	}

	/** Resolve a schema by `(name, hash)` from cache or by subscribing once to `schema/<RIHS01>` on `broadcast`. */
	async resolve(
		core: Core,
		broadcast: Broadcast.Consumer,
		name: string,
		hash: string,
		signal?: AbortSignal,
	): Promise<MessageType> {
		let trackName: string;
		try {
			trackName = core.schemaTrack(hash);
		} catch (error) {
			throw new MessageTypeError(`invalid canonical RIHS01 hash for ${name}: ${hash}`, { cause: error });
		}
		const cached = this.#get(hash);
		if (cached) {
			if (cached.name !== name) {
				throw new MessageTypeError(`schema type_name mismatch for ${hash}: cached ${cached.name} != catalog ${name}`);
			}
			return cached;
		}
		signal?.throwIfAborted();
		let pending = this.#inFlight.get(broadcast);
		if (!pending) {
			pending = new Map();
			this.#inFlight.set(broadcast, pending);
		}
		let flight = pending.get(hash);
		if (!flight) {
			flight = this.#fetchAndVerify(core, broadcast, trackName, hash).finally(() => {
				if (pending?.get(hash) === flight) pending.delete(hash);
			});
			pending.set(hash, flight);
		}
		const resolved = signal ? await abortable(flight, signal) : await flight;
		if (resolved.name !== name) {
			throw new MessageTypeError(`schema type_name mismatch for ${hash}: document ${resolved.name} != catalog ${name}`);
		}
		return resolved;
	}

	#get(hash: string): MessageType | undefined {
		const entry = this.#cache.get(hash);
		if (!entry) return undefined;
		this.#cache.delete(hash);
		this.#cache.set(hash, entry);
		return entry.type;
	}

	#put(hash: string, type: MessageType, rawBytes: number): void {
		const weight = Math.max(1, rawBytes);
		if (this.#maxEntries <= 0 || weight > this.#maxBytes) return;
		const existing = this.#cache.get(hash);
		if (existing) {
			this.#bytes -= existing.weight;
			this.#cache.delete(hash);
		}
		while (this.#cache.size >= this.#maxEntries || this.#bytes + weight > this.#maxBytes) {
			const oldest = this.#cache.keys().next();
			if (oldest.done) break;
			const removed = this.#cache.get(oldest.value);
			this.#cache.delete(oldest.value);
			if (removed) this.#bytes -= removed.weight;
		}
		this.#cache.set(hash, { type, weight });
		this.#bytes += weight;
	}

	async #fetchAndVerify(
		core: Core,
		broadcast: Broadcast.Consumer,
		trackName: string,
		expectedHash: string,
	): Promise<MessageType> {
		const done = new AbortController();
		const limit = timeoutSignal(this.#timeout, { signal: done.signal });
		const track = broadcast
			.track(trackName)
			.subscribe({ ranges: [{ order: "ascending" }] })
			.ordered();
		const close = () => track.close();
		limit.addEventListener("abort", close, { once: true });
		try {
			const group = await abortable(track.nextGroup(), limit);
			if (!group) throw new SchemaFetchError(`schema track ${trackName} is empty`);
			try {
				const frame = await abortable(group.nextFrame(), limit);
				if (!frame) throw new SchemaFetchError(`schema track ${trackName} has no frame`);
				const bytes = await readBoundedSchemaFrame(frame, MAX_SCHEMA_BYTES, limit);
				let doc: ReturnType<typeof parseTypeDocument>;
				try {
					doc = parseTypeDocument(bytes);
				} catch (error) {
					throw new MessageTypeError(`invalid schema document on ${trackName}`, { cause: error });
				}
				if (doc.type_hash !== expectedHash) {
					throw new MessageTypeError(
						`schema track RIHS01 mismatch: document ${doc.type_hash} != expected ${expectedHash}`,
					);
				}
				const type = new MessageType(core, doc);
				this.#put(expectedHash, type, bytes.byteLength);
				return type;
			} finally {
				group.close();
			}
		} catch (error) {
			if (error instanceof MessageTypeError || error instanceof SchemaFetchError) throw error;
			if (limit.aborted) {
				throw new SchemaFetchError(`timed out fetching schema track ${trackName}`, { cause: limit.reason });
			}
			throw new SchemaFetchError(`failed to read schema track ${trackName}`, { cause: error });
		} finally {
			done.abort();
			limit.removeEventListener("abort", close);
			track.close();
		}
	}
}

/** Process/browser-session-wide shared bounded schema cache, reusable across robots. @internal */
export const DEFAULT_SCHEMA_STORE = new SchemaStore();

/**
 * Resolves `schema/<RIHS01>` tracks on one broadcast through a shared {@link SchemaStore}.
 *
 * @internal
 */
export class MessageTypes {
	readonly #core: Core;
	readonly #broadcast: Broadcast.Consumer;
	readonly #store: SchemaStore;

	constructor(core: Core, broadcast: Broadcast.Consumer, store: SchemaStore = DEFAULT_SCHEMA_STORE) {
		this.#core = core;
		this.#broadcast = broadcast;
		this.#store = store;
	}

	/** Resolve and RIHS01-verify `name` at `hash` (from cache or `schema/<RIHS01>`). */
	get(name: string, hash: string, signal?: AbortSignal): Promise<MessageType> {
		return this.#store.resolve(this.#core, this.#broadcast, name, hash, signal);
	}
}

const vector = { type_id: 1, capacity: 0, string_capacity: 0, nested_type_name: "geometry_msgs/msg/Vector3" };
const float64 = { type_id: 11, capacity: 0, string_capacity: 0, nested_type_name: "" };

/**
 * `geometry_msgs/msg/Twist`, the one type that a robot always accepts on `cmd_vel`. It is bundled since a catalog lists
 * only the types of live topics. Rattle still hashes and compiles it.
 *
 * @internal
 */
export const TWIST: CatalogType = {
	type_name: "geometry_msgs/msg/Twist",
	type_hash: "RIHS01_9c45bf16fe0983d80e3cfe750d6835843d265a9a6c46bd2e609fcddde6fb8d2a",
	definition: {
		type_description: {
			type_name: "geometry_msgs/msg/Twist",
			fields: [
				{ name: "linear", type: vector },
				{ name: "angular", type: vector },
			],
		},
		referenced_type_descriptions: [
			{
				type_name: "geometry_msgs/msg/Vector3",
				fields: ["x", "y", "z"].map((name) => ({ name, type: float64 })),
			},
		],
	},
};
