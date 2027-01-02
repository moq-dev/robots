import type { Catalog, CatalogDescription, CatalogType } from "./catalog.js";
import { CdrError, type Core, toJson } from "./core.js";

/** A catalog type cannot be used: it is missing, or doesn't hash to what the catalog claims. */
export class MessageTypeError extends Error {
	override readonly name = "MessageTypeError";
}

type Field = CatalogDescription["fields"][number];
/** Replaces some fields of a message's JSON form, at any depth. */
type Bytes = (value: unknown, base: number, field: string) => unknown;
type Project = (value: unknown, bytes: Bytes) => unknown;

// ros_cdr/src/wire.rt bounds the entire metadata-mode CDR frame, including its header.
/** @internal */
export const MAX_BULK_PAYLOAD_BYTES = 64 * 1024 * 1024;

/** `rcl_interfaces` type IDs are a shape times 48 plus a base: a scalar, a fixed, a bounded, or an unbounded sequence. */
const SHAPE = 48;
const NESTED = 1;
const PRIMITIVES: Record<number, string> = {
	2: "int8",
	3: "uint8",
	4: "int16",
	5: "uint16",
	6: "int32",
	7: "uint32",
	8: "int64",
	9: "uint64",
	10: "float32",
	11: "float64",
	13: "char",
	14: "wchar",
	15: "bool",
	16: "byte",
	17: "string",
	18: "wstring",
	21: "string",
	22: "wstring",
};
/** The one-byte bases, whose sequences the codec describes by position instead of copying. */
const BYTES = new Set([2, 3, 13, 16]);
const INT8 = 2;

function fieldText({ name, type }: Field): string {
	const base = type.type_id % SHAPE;
	let text = base === NESTED ? type.nested_type_name : PRIMITIVES[base];
	if (!text || type.type_id >= SHAPE * 4) throw new MessageTypeError(`${name} has unsupported type ID ${type.type_id}`);
	if (base === 21 || base === 22 || type.string_capacity !== 0) text += `<=${type.string_capacity}`;
	const suffix = ["", `[${type.capacity}]`, `[<=${type.capacity}]`, "[]"][Math.floor(type.type_id / SHAPE)];
	return `${text}${suffix} ${name}\n`;
}

const definitionText = (description: CatalogDescription) => description.fields.map(fieldText).join("");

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
		else if (value instanceof Int8Array) {
			if (base !== INT8) throw new CdrError("InvalidJson", field);
			bytes = new Uint8Array(value.buffer, value.byteOffset, value.byteLength);
		} else if (value instanceof Uint8Array) {
			if (base === INT8) throw new CdrError("InvalidJson", field);
			bytes = new Uint8Array(value.buffer, value.byteOffset, value.byteLength);
		} else {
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
	readonly #references: string;

	constructor(core: Core, type: CatalogType) {
		const { type_description: root, referenced_type_descriptions: references } = type.definition;
		this.#core = core;
		this.name = type.type_name;
		this.#definition = definitionText(root);
		this.#references = [...references]
			.sort((a, b) => (a.type_name < b.type_name ? -1 : a.type_name > b.type_name ? 1 : 0))
			.map((reference) => `${reference.type_name}\n${definitionText(reference)}`)
			.join("\n===\n");
		this.hash = core.hash(this.name, this.#definition, this.#references);
		if (this.hash !== type.type_hash) {
			throw new MessageTypeError(`${this.name} hashes to ${this.hash || "nothing"}, not ${type.type_hash}`);
		}
		this.#schema = core.compile(this.name, this.#definition, this.#references);
		const types = new Map([...references, { ...root, type_name: this.name }].map((entry) => [entry.type_name, entry]));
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
		const text = this.#core.jsonSchema(this.name, this.#definition, this.#references);
		if (text === "") throw new MessageTypeError(`${this.name} has no JSON Schema`);
		return JSON.parse(text);
	}
}

/**
 * The types of one catalog, each verified and compiled when first used.
 *
 * @internal
 */
export class MessageTypes {
	readonly #core: Core;
	readonly #entries: Map<string, CatalogType>;
	readonly #types = new Map<string, MessageType>();

	constructor(core: Core, catalog: Catalog) {
		this.#core = core;
		this.#entries = new Map(catalog.types.map((type) => [type.type_name, type]));
	}

	/** The type with this name, which has to match the hash that its topic, service, or action names. */
	get(name: string, hash: string): MessageType {
		let type = this.#types.get(name);
		if (!type) {
			const entry = this.#entries.get(name);
			if (!entry) throw new MessageTypeError(`the catalog does not describe ${name}`);
			type = new MessageType(this.#core, entry);
			this.#types.set(name, type);
		}
		if (type.hash !== hash) throw new MessageTypeError(`${name} is ${type.hash} in the catalog, not ${hash}`);
		return type;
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
