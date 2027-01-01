import { catalogSchema, utf8 } from "./core.js";

/** The peer-controlled catalog is refused above this size, before it is parsed. */
export const MAX_CATALOG_BYTES = 1024 * 1024;
/** The most entries any one catalog collection holds. */
export const MAX_CATALOG_ENTRIES = 4096;

/** A `ros/catalog` document, as `schemas/ros-catalog.v1.schema.json` describes it. */
export interface Catalog {
	version: 1;
	/** Maps the robot's clock to Unix time. Absent while the robot's wall clock is unset. */
	clock?: { unix_origin_us: number };
	types: CatalogType[];
	topics: CatalogTopic[];
	services: CatalogService[];
	actions: CatalogAction[];
	cameras: CatalogCamera[];
	audio?: CatalogAudio[];
	qos_profiles: string[];
}

/** A type's RIHS01 hash and the description it covers. */
export interface CatalogType {
	type_name: string;
	type_hash: string;
	definition: {
		type_description: CatalogDescription;
		referenced_type_descriptions: CatalogDescription[];
	};
}

/** The fields of one message type. */
export interface CatalogDescription {
	type_name: string;
	fields: {
		name: string;
		type: { type_id: number; capacity: number; string_capacity: number; nested_type_name: string };
	}[];
}

/** A topic the robot bridges. */
export interface CatalogTopic {
	name: string;
	type_name: string;
	type_hash: string;
	qos_profile: string;
	publishable?: boolean;
}

/** A service the robot serves. */
export interface CatalogService {
	name: string;
	request_type: string;
	response_type: string;
	request_hash: string;
	response_hash: string;
}

/** An action the robot serves. */
export interface CatalogAction {
	name: string;
	goal_type: string;
	result_type: string;
	feedback_type: string;
	goal_hash: string;
	result_hash: string;
	feedback_hash: string;
}

/** A camera and the sibling `.hang` broadcast that carries it, whose own catalog describes the codec and size. */
export interface CatalogCamera {
	name: string;
	track: string;
	source_kind?: string;
	source?: string;
}

/** A microphone and the sibling `.hang` broadcast that carries it, whose own catalog describes the codec and format. */
export interface CatalogAudio {
	name: string;
	track: string;
	source_kind?: string;
	source?: string;
}

/** A peer's catalog broke a bound or the schema. */
export class CatalogError extends Error {
	override readonly name = "CatalogError";
}

type Check = (value: unknown, at: string) => void;
type Node = Record<string, unknown>;

const isObject = (value: unknown): value is Node =>
	typeof value === "object" && value !== null && !Array.isArray(value);

const TYPES: Record<string, (value: unknown) => boolean> = {
	object: isObject,
	array: Array.isArray,
	string: (value) => typeof value === "string",
	boolean: (value) => typeof value === "boolean",
	// A number past 2^53 already lost its value in `JSON.parse`.
	integer: Number.isSafeInteger,
};

const encoder = new TextEncoder();

/**
 * Compile the keywords that the catalog schema uses, so the schema file stays the one source of truth. An unknown
 * keyword throws: a later schema cannot add a rule that this silently skips.
 * @internal
 */
export function compile(root: Node): Check {
	const definitions = new Map<string, Check>();

	const reference = (ref: string): Check => {
		const name = ref.startsWith("#/$defs/") ? ref.slice("#/$defs/".length) : "";
		const node = (root.$defs as Record<string, Node>)[name];
		if (!node) throw new Error(`catalog schema: unresolved ${ref}`);
		return (value, at) => {
			let check = definitions.get(name);
			if (!check) {
				check = visit(node);
				definitions.set(name, check);
			}
			check(value, at);
		};
	};

	const visit = (node: Node): Check => {
		const checks: Check[] = [];
		const rule = (test: (value: never) => boolean, message: string) =>
			checks.push((value, at) => {
				if (!test(value as never)) throw new CatalogError(`ros/catalog${at} ${message}`);
			});
		// `type` guards the keywords that read a value of that type, so it goes first.
		if (node.type !== undefined) {
			const test = TYPES[node.type as string];
			if (!test) throw new Error(`catalog schema: unsupported type ${node.type}`);
			rule(test, `is not ${node.type === "string" ? "a string" : `of type ${node.type}`}`);
			// Rust strings hold no lone surrogate.
			if (node.type === "string") rule((value: string) => value.isWellFormed(), "is not valid Unicode");
		}
		for (const [keyword, argument] of Object.entries(node)) {
			const limit = argument as number;
			switch (keyword) {
				case "type":
				case "description":
				case "title":
				case "$schema":
				case "$id":
				case "$defs":
					break;
				case "properties":
					if (node.additionalProperties !== false) throw new Error("catalog schema: open objects are unsupported");
					break;
				case "$ref":
					checks.push(reference(argument as string));
					break;
				case "const":
					rule((value) => value === argument, `is not ${JSON.stringify(argument)}`);
					break;
				case "minimum":
					rule((value: number) => value >= limit, `is below ${limit}`);
					break;
				case "maximum":
					rule((value: number) => value <= limit, `is above ${limit}`);
					break;
				case "minLength":
					rule((value: string) => value.length >= limit, "is empty");
					break;
				case "maxLength":
					// The Rust reader, `validate_text` in `rs/moq-ros-dds/src/catalog.rs`, counts bytes, which is never fewer than the
					// characters the schema counts. So this refuses exactly what the other side does.
					rule((value: string) => encoder.encode(value).byteLength <= limit, `is longer than ${limit} bytes`);
					break;
				case "pattern": {
					const pattern = new RegExp(argument as string, "u");
					rule((value: string) => pattern.test(value), `does not match ${argument}`);
					break;
				}
				case "maxItems":
					rule((value: unknown[]) => value.length <= limit, `has more than ${limit} items`);
					break;
				case "items": {
					const check = visit(argument as Node);
					checks.push((value, at) => {
						for (const [index, item] of (value as unknown[]).entries()) check(item, `${at}/${index}`);
					});
					break;
				}
				case "required":
					for (const name of argument as string[]) {
						rule((value: Node) => Object.hasOwn(value, name), `has no ${name}`);
					}
					break;
				case "additionalProperties": {
					if (argument !== false) throw new Error("catalog schema: open objects are unsupported");
					const properties = new Map(
						Object.entries((node.properties ?? {}) as Record<string, Node>).map(([k, v]) => [k, visit(v)]),
					);
					checks.push((value, at) => {
						for (const [name, item] of Object.entries(value as Node)) {
							const check = properties.get(name);
							if (!check) throw new CatalogError(`ros/catalog${at} has an unknown property`);
							check(item, `${at}/${name}`);
						}
					});
					break;
				}
				default:
					throw new Error(`catalog schema: unsupported keyword ${keyword}`);
			}
		}
		return (value, at) => {
			for (const check of checks) check(value, at);
		};
	};
	return visit(root);
}

let check: Check | undefined;

/** Parse a peer's `ros/catalog` frame: the byte bound first, then JSON, then the whole schema. Throws {@link CatalogError}. */
export function parseCatalog(bytes: Uint8Array): Catalog {
	if (bytes.byteLength > MAX_CATALOG_BYTES) {
		throw new CatalogError(`ros/catalog is ${bytes.byteLength} bytes, above the ${MAX_CATALOG_BYTES} byte bound`);
	}
	let value: unknown;
	try {
		value = JSON.parse(utf8(bytes));
	} catch (cause) {
		throw new CatalogError("ros/catalog is not JSON", { cause });
	}
	check ??= compile(catalogSchema as Node);
	check(value, "");
	return value as Catalog;
}
