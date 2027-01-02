import { lend, loadedCatalog, utf8 } from "./core.js";

/** The peer-controlled catalog is refused above this size, before it is parsed. */
export const MAX_CATALOG_BYTES = 1024 * 1024;
/** A standalone `schema/<RIHS01>` track document is refused above this size, before it is parsed. */
export const MAX_SCHEMA_BYTES = 256 * 1024;
/** The most entries any one catalog collection holds. */
export const MAX_CATALOG_ENTRIES = 4096;

/** A `ros/catalog` document, as `schemas/ros-catalog.v1.schema.json` describes it. */
export interface Catalog {
	version: 1;
	/** Maps the robot's clock to Unix time. Absent while the robot's wall clock is unset. */
	clock?: { unix_origin_us: number };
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

/** A standalone `schema/<RIHS01>` wire document, as `schemas/ros-type.v1.schema.json` describes it. */
export interface TypeDocument extends CatalogType {
	version: 1;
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

/** A peer's catalog or schema document broke a bound or the schema. */
export class CatalogError extends Error {
	override readonly name = "CatalogError";
}

/** Parse a peer's complete v1 catalog snapshot. Bound the copy into WASM before lending it. */
export function parseCatalog(bytes: Uint8Array): Catalog {
	if (bytes.byteLength > MAX_CATALOG_BYTES) {
		throw new CatalogError(`ros/catalog is ${bytes.byteLength} bytes, above the ${MAX_CATALOG_BYTES} byte bound`);
	}
	const api = loadedCatalog();
	const status = api.arena(
		() => api.ros_catalog.CatalogStatus.split(api.ros_catalog.catalog_status(lend(api, bytes))).tag,
	);
	if (status !== "Valid") throw new CatalogError(`invalid ros/catalog v1 document (${status})`);
	// Project the validated JSON. Every integer in it is exactly representable.
	return JSON.parse(utf8(bytes)) as Catalog;
}

/** Parse a peer's complete v1 `schema/<RIHS01>` document. Bound the copy into WASM before lending it. */
export function parseTypeDocument(bytes: Uint8Array): TypeDocument {
	if (bytes.byteLength > MAX_SCHEMA_BYTES) {
		throw new CatalogError(`ros/type is ${bytes.byteLength} bytes, above the ${MAX_SCHEMA_BYTES} byte bound`);
	}
	const api = loadedCatalog();
	const status = api.arena(
		() => api.ros_catalog.CatalogStatus.split(api.ros_catalog.type_status(lend(api, bytes))).tag,
	);
	if (status !== "Valid") throw new CatalogError(`invalid ros-type v1 document (${status})`);
	// Project the validated JSON. Every integer in it is exactly representable.
	return JSON.parse(utf8(bytes)) as TypeDocument;
}
