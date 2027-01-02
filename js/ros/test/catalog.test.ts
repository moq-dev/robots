import { expect, test } from "bun:test";
import { Ajv2020 } from "ajv/dist/2020.js";
import { catalogSchema, loadedCatalog, typeSchema } from "../src/core.js";
import {
	CatalogError,
	MAX_CATALOG_BYTES,
	MAX_CATALOG_ENTRIES,
	MAX_SCHEMA_BYTES,
	parseCatalog,
	parseTypeDocument,
} from "../src/index.js";
import { random } from "./random.js";

const fixture = async (dir: "ros_catalog" | "ros_type", name: string) =>
	new Uint8Array(await Bun.file(new URL(`../../../tests/fixtures/${dir}/${name}.json`, import.meta.url)).bytes());
const valid = await fixture("ros_catalog", "valid");
const validType = await fixture("ros_type", "valid");
const bytes = (value: unknown) => new TextEncoder().encode(typeof value === "string" ? value : JSON.stringify(value));
// biome-ignore lint/suspicious/noExplicitAny: each case breaks the document's type on purpose.
type Loose = any;
const document = (): Loose => JSON.parse(new TextDecoder().decode(valid));
const typeDocument = (): Loose => JSON.parse(new TextDecoder().decode(validType));

test("reads the fixtures as the Rust reader does", async () => {
	expect(parseCatalog(valid)).toEqual(document());
	for (const name of ["malformed", "unknown-clock-field", "unknown-root-field"]) {
		const malformed = await fixture("ros_catalog", name);
		expect(() => parseCatalog(malformed)).toThrow(CatalogError);
	}
	expect(() => parseCatalog(bytes({ ...document(), types: [] }))).toThrow(CatalogError);

	expect(parseTypeDocument(validType)).toEqual(typeDocument());
	for (const name of ["malformed", "uppercase-hash", "unknown-root-field", "missing-version"]) {
		const malformed = await fixture("ros_type", name);
		expect(() => parseTypeDocument(malformed)).toThrow(CatalogError);
	}
});

test("pre-copy bounds are the core bounds", () => {
	const api = loadedCatalog();
	expect(Number(api.ros_catalog.catalog_bytes())).toBe(MAX_CATALOG_BYTES);
	expect(Number(api.ros_catalog.schema_bytes())).toBe(MAX_SCHEMA_BYTES);
	expect(Number(api.ros_catalog.catalog_entries())).toBe(MAX_CATALOG_ENTRIES);
});

test("the byte bound holds before anything is parsed", () => {
	const padded = (source: Uint8Array, length: number) => {
		const output = new Uint8Array(length).fill(0x20);
		output.set(source);
		return output;
	};
	expect(parseCatalog(padded(valid, MAX_CATALOG_BYTES))).toEqual(document());
	expect(() => parseCatalog(padded(valid, MAX_CATALOG_BYTES + 1))).toThrow("byte bound");
	// Not even JSON, so the bound has to come first.
	expect(() => parseCatalog(new Uint8Array(MAX_CATALOG_BYTES + 1))).toThrow("byte bound");

	expect(parseTypeDocument(padded(validType, MAX_SCHEMA_BYTES))).toEqual(typeDocument());
	expect(() => parseTypeDocument(padded(validType, MAX_SCHEMA_BYTES + 1))).toThrow("byte bound");
	expect(() => parseTypeDocument(new Uint8Array(MAX_SCHEMA_BYTES + 1))).toThrow("byte bound");
});

test("the entry bound holds for every collection", () => {
	expect(MAX_CATALOG_ENTRIES).toBe(4096);
	const many = (length: number) => {
		const value = document();
		value.qos_profiles = Array.from({ length }, () => "q");
		return bytes(value);
	};
	expect(parseCatalog(many(MAX_CATALOG_ENTRIES)).qos_profiles).toHaveLength(MAX_CATALOG_ENTRIES);
	expect(() => parseCatalog(many(MAX_CATALOG_ENTRIES + 1))).toThrow("TooManyEntries");
	for (const key of ["topics", "services", "actions", "cameras", "audio"]) {
		const value = document();
		value[key] = Array(MAX_CATALOG_ENTRIES).fill(value[key][0]);
		const atLimit = bytes(value);
		// Some full arrays already exceed the byte budget, even with a single repeated entry.
		if (atLimit.byteLength <= MAX_CATALOG_BYTES) expect(parseCatalog(atLimit)).toEqual(value);
		value[key].push(value[key][0]);
		const above = bytes(value);
		expect(() => parseCatalog(above), key).toThrow(
			above.byteLength > MAX_CATALOG_BYTES ? "byte bound" : "TooManyEntries",
		);
	}
});

test("everything the schema rules out is refused", () => {
	const cases: [string, (value: Loose) => void][] = [
		["has an unknown property", (value) => (value.extra = 1)],
		["has an unknown property", (value) => (value.types = [])],
		["has an unknown property", (value) => (value.topics[0].extra = 1)],
		["has an unknown property", (value) => (value.cameras[0].codec = "h264")],
		["has an unknown property", (value) => (value.audio[0].codec = "opus")],
		["has no track", (value) => delete value.cameras[0].track],
		["is not 1", (value) => (value.version = 2)],
		["has no topics", (value) => delete value.topics],
		["is not a string", (value) => (value.topics[0].name = 7)],
		["is empty", (value) => (value.topics[0].name = "")],
		["is not valid Unicode", (value) => (value.topics[0].name = "\ud800")],
		["does not match", (value) => (value.topics[0].type_hash = "RIHS01_0")],
		["is not of type array", (value) => (value.topics = {})],
		["is not of type object", (value) => (value.clock = null)],
		["is not of type integer", (value) => (value.clock.unix_origin_us = 2 ** 60)],
		["is not of type integer", (value) => (value.clock.unix_origin_us = 1.5)],
	];
	const validate = new Ajv2020().compile(catalogSchema as object);
	for (const [message, mutate] of cases) {
		const value = document();
		mutate(value);
		if (message !== "is not valid Unicode") expect(validate(value), message).toBe(false);
		expect(() => parseCatalog(bytes(value)), message).toThrow(CatalogError);
	}
	for (const text of ["", "null", "[]", "1", "{", '{"version":1}', `${"[".repeat(500_000)}`]) {
		expect(() => parseCatalog(bytes(text))).toThrow(CatalogError);
	}
	expect(() => parseCatalog(bytes('{"__proto__":{"version":1}}'))).toThrow(CatalogError);
	expect(() => parseCatalog(Uint8Array.of(0xff, 0xfe))).toThrow(CatalogError);

	const validateType = new Ajv2020().compile(typeSchema as object);
	const typeCases: [string, (value: Loose) => void][] = [
		["has an unknown property", (value) => (value.extra = 1)],
		["is not 1", (value) => (value.version = 2)],
		["missing version", (value) => delete value.version],
		["uppercase hash", (value) => (value.type_hash = value.type_hash.toUpperCase())],
		["capacity above safe max", (value) => (value.definition.type_description.fields[0].type.capacity = 2 ** 53)],
		[
			"string_capacity above safe max",
			(value) => (value.definition.type_description.fields[0].type.string_capacity = 2 ** 53),
		],
	];
	for (const [message, mutate] of typeCases) {
		const value = typeDocument();
		mutate(value);
		expect(validateType(value), message).toBe(false);
		expect(() => parseTypeDocument(bytes(value)), message).toThrow(CatalogError);
	}
});

test("a mutated catalog or type either parses whole or throws a CatalogError", () => {
	const next = random(7);
	let parsed = 0;
	for (let round = 0; round < 5000; round++) {
		const mutated = valid.slice(0, next(20) === 0 ? next(valid.length) : valid.length);
		for (let flips = 1 + next(3); flips > 0 && mutated.length > 0; flips--) mutated[next(mutated.length)] = next(256);
		try {
			const catalog = parseCatalog(mutated);
			expect(Object.keys(catalog).sort()).toEqual(Object.keys(document()).sort());
			parsed++;
		} catch (error) {
			expect(error).toBeInstanceOf(CatalogError);
		}
	}
	expect(parsed).toBeGreaterThan(100);

	let parsedType = 0;
	for (let round = 0; round < 5000; round++) {
		const mutated = validType.slice(0, next(20) === 0 ? next(validType.length) : validType.length);
		for (let flips = 1 + next(3); flips > 0 && mutated.length > 0; flips--) mutated[next(mutated.length)] = next(256);
		try {
			const doc = parseTypeDocument(mutated);
			expect(Object.keys(doc).sort()).toEqual(Object.keys(typeDocument()).sort());
			parsedType++;
		} catch (error) {
			expect(error).toBeInstanceOf(CatalogError);
		}
	}
	expect(parsedType).toBeGreaterThan(50);
});
