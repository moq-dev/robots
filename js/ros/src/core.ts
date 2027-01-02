import * as core from "#core";

type Crates = {
	[K in "ros_schema" | "ros_cdr" | "ros_bridge" | "ros_catalog"]: Awaited<ReturnType<(typeof core)[K]>>;
};

/** The JSON Schema that every peer's `ros/catalog` has to satisfy. */
export const catalogSchema = core.catalogSchema;

/** The JSON Schema that every peer's `schema/<RIHS01>` track has to satisfy. */
export const typeSchema = core.typeSchema;

/** The names of `ros_cdr::CdrError`. */
export type CdrErrorCode = ReturnType<Crates["ros_cdr"]["ros_cdr"]["CdrError"]["split"]>["tag"];

/** A schema, frame, or value that the Rattle codec refused. */
export class CdrError extends Error {
	override readonly name = "CdrError";
	constructor(
		readonly code: CdrErrorCode,
		context: string,
	) {
		super(`${context}: ${code}`);
	}
}

/** The authorized identity that a command path grants. */
export interface CommandPath {
	prefix: string;
	rank: number;
	operator: string;
}

/** How a decoded frame shows its `uint8`, `int8`, `byte`, and `char` sequences. */
export type ByteMode = "numbers" | "base64" | "metadata";

const DECODE = { numbers: "cdr_to_json", base64: "cdr_to_json_base64", metadata: "cdr_to_json_metadata" } as const;
const ENCODE = { numbers: "json_to_cdr", base64: "json_to_cdr_base64" } as const;

// Synchronous entry points work before Robot.connect. A failed download
// can be retried by Core.load without poisoning the module cache.
let [bridge, catalog] = await Promise.allSettled([core.ros_bridge(), core.ros_catalog()]);

/** @internal */
export function loadedBridge(): Crates["ros_bridge"] {
	if (bridge.status === "rejected") throw bridge.reason;
	return bridge.value;
}

/** @internal */
export function loadedCatalog(): Crates["ros_catalog"] {
	if (catalog.status === "rejected") throw catalog.reason;
	return catalog.value;
}

const encoder = new TextEncoder();
const decoder = new TextDecoder("utf-8", { fatal: true });

/**
 * Regions live until the surrounding `arena` ends, so nothing outlives a call in WASM memory.
 * @internal
 */
export function lend<R>(
	api: { reserve(length: number): R & { write(bytes: Uint8Array): void } },
	value: string | Uint8Array,
) {
	const bytes = typeof value === "string" ? encoder.encode(value) : value;
	const region = api.reserve(bytes.byteLength);
	region.write(bytes);
	return region;
}

/**
 * The proven Rattle crates: RIHS01 hashing and JSON Schema (`ros_schema`), CDR and JSON (`ros_cdr`), and paths and
 * ranks (`ros_bridge`), and envelope validation (`ros_catalog`). No other module in this package parses a ROS schema, a CDR frame, or an escaped path.
 */
export class Core {
	static #shared?: Promise<Core>;
	readonly #crates: Crates;

	private constructor(crates: Crates) {
		this.#crates = crates;
	}

	/** Load the WASM that ships beside this package, once per realm. A failed load is retried by the next caller. */
	static load(): Promise<Core> {
		Core.#shared ??= Promise.all([
			core.ros_schema(),
			core.ros_cdr(),
			bridge.status === "fulfilled" ? bridge.value : core.ros_bridge(),
			catalog.status === "fulfilled" ? catalog.value : core.ros_catalog(),
		])
			.then(([ros_schema, ros_cdr, ros_bridge, ros_catalog]) => {
				bridge = { status: "fulfilled", value: ros_bridge };
				catalog = { status: "fulfilled", value: ros_catalog };
				return new Core({ ros_schema, ros_cdr, ros_bridge, ros_catalog });
			})
			.catch((error) => {
				Core.#shared = undefined;
				throw error;
			});
		return Core.#shared;
	}

	/** Compile a definition and its `name\ndefinition` references, joined by `\n===\n` lines, for {@link decode}. */
	compile(typeName: string, definition: string, references: string): Uint8Array {
		return this.#bytes(typeName, (api) =>
			api.ros_cdr.compile_schema_text(lend(api, typeName), lend(api, definition), lend(api, references)),
		);
	}

	/** Compile an `.idl` definition and its references, preserving IDL `char` (`type_id = 13`). */
	compileIdl(typeName: string, definition: string, references: string): Uint8Array {
		return this.#bytes(typeName, (api) =>
			api.ros_cdr.compile_idl_text(lend(api, typeName), lend(api, definition), lend(api, references)),
		);
	}

	/** Compile a canonical REP-2011 `TypeDescription` JSON document directly for {@link decode}. */
	compileTypeDescription(definitionJson: string): Uint8Array {
		return this.#bytes("TypeDescription", (api) => api.ros_cdr.compile_type_description(lend(api, definitionJson)));
	}

	/** Decode a CDR frame to JSON text. `metadata` shows each byte sequence as its `offset` and `length` in the frame. */
	decode(schema: Uint8Array, frame: Uint8Array, bytes: ByteMode = "numbers"): string {
		const api = this.#crates.ros_cdr;
		return api.arena(() => {
			const { tag, fields } = api.types.Result_String_ros_cdr_error_CdrError.split(
				api.ros_cdr[DECODE[bytes]](lend(api, schema), lend(api, frame)),
			);
			if (tag === "Err") throw new CdrError(api.ros_cdr.CdrError.split(fields._0).tag, "CDR frame");
			return api.copyText(fields._0);
		});
	}

	/** Encode JSON text as a CDR frame. */
	encode(schema: Uint8Array, json: string, bytes: Exclude<ByteMode, "metadata"> = "numbers"): Uint8Array {
		return this.#bytes("JSON value", (api) => api.ros_cdr[ENCODE[bytes]](lend(api, schema), lend(api, json)));
	}

	/** Encode JSON text whose byte sequences are `{ offset, length }` spans of `blobs`, as `metadata` decodes them. */
	encodeWithBlobs(schema: Uint8Array, json: string, blobs: Uint8Array): Uint8Array {
		return this.#bytes("JSON value", (api) =>
			api.ros_cdr.json_to_cdr_with_blobs(lend(api, schema), lend(api, json), lend(api, blobs)),
		);
	}

	/** The RIHS01 hash of a definition, or an empty string when it doesn't parse. */
	hash(typeName: string, definition: string, references: string): string {
		const api = this.#crates.ros_schema;
		return api.arena(() =>
			api.copyText(
				api.ros_schema.hash_msg_with_references_text(lend(api, typeName), lend(api, definition), lend(api, references)),
			),
		);
	}

	/** The JSON Schema document of a definition, or an empty string when it doesn't parse. */
	jsonSchema(typeName: string, definition: string, references: string): string {
		const api = this.#crates.ros_schema;
		return api.arena(() =>
			api.copyText(
				api.ros_schema.json_schema_with_references_text(
					lend(api, typeName),
					lend(api, definition),
					lend(api, references),
				),
			),
		);
	}

	/** The RIHS01 hash of a canonical REP-2011 `TypeDescription` JSON document. Throws {@link CdrError} when invalid. */
	hashTypeDescription(definitionJson: string): string {
		return this.#cdrText("TypeDescription", (api) => api.ros_cdr.hash_type_description(lend(api, definitionJson)));
	}

	/** Verified `ros2msg` schema text rendered from a canonical REP-2011 `TypeDescription` JSON document. */
	ros2msgFromTypeDescription(definitionJson: string): string {
		return this.#cdrText("TypeDescription", (api) =>
			api.ros_cdr.ros2msg_from_type_description(lend(api, definitionJson)),
		);
	}

	/** Draft 2020-12 JSON Schema rendered from a canonical REP-2011 `TypeDescription` JSON document. */
	jsonSchemaFromTypeDescription(definitionJson: string): string {
		return this.#cdrText("TypeDescription", (api) =>
			api.ros_cdr.json_schema_from_type_description(lend(api, definitionJson)),
		);
	}

	/** One path segment that holds a whole name, slashes included. */
	escape(name: string): string {
		return this.#path(name, (api) => api.ros_bridge.escape_topic(lend(api, name)));
	}

	/** The name that a path segment holds, or `undefined` if no name escapes to it. */
	unescape(segment: string): string | undefined {
		const api = this.#crates.ros_bridge;
		return api.arena(() => api.copyText(api.ros_bridge.unescape_topic(lend(api, segment)))) || undefined;
	}

	/** The robot broadcast that carries `catalog`, `lease`, and every topic. */
	broadcastPath(prefix: string): string {
		return this.#path(prefix, (api) => api.ros_bridge.broadcast_path(lend(api, prefix)));
	}

	/** The track of a topic in {@link broadcastPath}. */
	topicTrack(topic: string): string {
		return this.#path(topic, (api) => api.ros_bridge.track_path(lend(api, ""), lend(api, topic))).slice("ros/".length);
	}

	/** The listed content-addressed schema track `schema/<RIHS01>` for a canonical RIHS01 hash. */
	schemaTrack(hash: string): string {
		return this.#path(hash, (api) => api.ros_bridge.schema_track_name(lend(api, hash)));
	}

	/** The endpoint that a service's `moq-socket` roles rendezvous under. */
	servicePath(prefix: string, name: string): string {
		return this.#path(name, (api) => api.ros_bridge.service_path(lend(api, prefix), lend(api, name)));
	}

	/** The endpoint that an action's `moq-socket` roles rendezvous under. */
	actionPath(prefix: string, name: string): string {
		return this.#path(name, (api) => api.ros_bridge.action_path(lend(api, prefix), lend(api, name)));
	}

	/** Split a command path into what it grants. Throws unless it is `<prefix>/.ros/cmd/[rank-<n>/]<operator>`. */
	parseCommandPath(path: string): CommandPath {
		const marker = ".ros/cmd/";
		const at = path.startsWith(marker) ? 0 : path.indexOf(`/${marker}`);
		const prefix = path.slice(0, at);
		this.broadcastPath(prefix);
		const suffix = path.slice(at + marker.length + (at === 0 ? 0 : 1));
		const api = this.#crates.ros_bridge;
		return api.arena(() => {
			const { fields } = api.ros_bridge.CommandPath.split(api.ros_bridge.parse_command_path(lend(api, suffix)));
			const segment = suffix.slice(suffix.lastIndexOf("/") + 1);
			const operator = at < 0 ? "" : api.copyText(api.ros_bridge.unescape_topic(lend(api, segment)));
			if (!fields.valid || operator === "") throw new TypeError(`invalid command path ${JSON.stringify(path)}`);
			return { prefix, rank: fields.rank, operator };
		});
	}

	/** Build the command path that grants `rank`, which is unranked for rank 0. */
	commandPath({ prefix, rank, operator }: CommandPath): string {
		return this.#path(operator, (api) => api.ros_bridge.command_path(lend(api, prefix), rank, lend(api, operator)));
	}

	/** The lower of a requested rank and the verified one. */
	clampRank(requested: number, verified: number): number {
		if (!Number.isInteger(requested) || requested < 0 || requested > 255) {
			throw new RangeError(`rank ${requested} is not an integer from 0 to 255`);
		}
		return this.#crates.ros_bridge.ros_bridge.clamp_rank(requested, verified);
	}

	#path(
		input: string,
		build: (api: Crates["ros_bridge"]) => ReturnType<Crates["ros_bridge"]["ros_bridge"]["escape_topic"]>,
	) {
		const api = this.#crates.ros_bridge;
		const path = api.arena(() => api.copyText(build(api)));
		// The crate has no path for an input that could leave its namespace.
		if (path === "") throw new TypeError(`no path for ${JSON.stringify(input)}`);
		return path;
	}

	#cdrText(
		context: string,
		run: (api: Crates["ros_cdr"]) => ReturnType<Crates["ros_cdr"]["ros_cdr"]["hash_type_description"]>,
	): string {
		const api = this.#crates.ros_cdr;
		return api.arena(() => {
			const { tag, fields } = api.types.Result_String_ros_cdr_error_CdrError.split(run(api));
			if (tag === "Err") throw new CdrError(api.ros_cdr.CdrError.split(fields._0).tag, context);
			return api.copyText(fields._0);
		});
	}

	#bytes(
		context: string,
		run: (api: Crates["ros_cdr"]) => ReturnType<Crates["ros_cdr"]["ros_cdr"]["json_to_cdr"]>,
	): Uint8Array {
		const api = this.#crates.ros_cdr;
		return api.arena(() => {
			const { tag, fields } = api.types.Result_Vec_u8_ros_cdr_error_CdrError.split(run(api));
			if (tag === "Err") throw new CdrError(api.ros_cdr.CdrError.split(fields._0).tag, context);
			return api.copyBytes(fields._0);
		});
	}
}

/** Parse bytes as strict UTF-8. */
export function utf8(bytes: Uint8Array): string {
	return decoder.decode(bytes);
}

/**
 * JSON text for {@link Core.encode}: a `bigint` becomes the decimal string that the codec reads 64-bit fields from, and
 * a typed array or `ArrayBuffer` becomes its elements. A value that JSON would silently change is refused.
 */
export function toJson(value: unknown): string {
	const json = JSON.stringify(value, function (this: Record<string, unknown>, key, given: unknown) {
		// A Node `Buffer` has a `toJSON`, which already ran on `given`.
		const item = ArrayBuffer.isView(this[key]) ? this[key] : given;
		if (typeof item === "bigint") return item.toString();
		if (typeof item === "number" && !Number.isFinite(item)) {
			throw new TypeError(`${key || "value"} is ${item}, which JSON cannot carry`);
		}
		if (item instanceof ArrayBuffer) return Array.from(new Uint8Array(item));
		if (ArrayBuffer.isView(item) && !(item instanceof DataView)) return Array.from(item as Uint8Array);
		return item;
	});
	if (json === undefined) throw new TypeError("value has no JSON form");
	return json;
}
