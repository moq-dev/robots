import { expect, test } from "bun:test";
import { Ajv2020 } from "ajv/dist/2020.js";
import { catalogSchema, loadedCatalog } from "../src/core.js";
import { CatalogError, MAX_CATALOG_BYTES, MAX_CATALOG_ENTRIES, parseCatalog, ready } from "../src/index.js";
import { random } from "./random.js";

await ready();

const fixture = async (name: string) =>
	new Uint8Array(await Bun.file(new URL(`../../../tests/fixtures/ros_catalog/${name}.json`, import.meta.url)).bytes());
const valid = await fixture("valid");
const bytes = (value: unknown) => new TextEncoder().encode(typeof value === "string" ? value : JSON.stringify(value));
// biome-ignore lint/suspicious/noExplicitAny: each case breaks the document's type on purpose.
type Loose = any;
const document = (): Loose => JSON.parse(new TextDecoder().decode(valid));

test("reads the fixtures as the Rust reader does", async () => {
	expect(parseCatalog(valid)).toEqual(document());
	for (const name of ["malformed", "unknown-clock-field", "unknown-root-field"]) {
		const malformed = await fixture(name);
		expect(() => parseCatalog(malformed)).toThrow(CatalogError);
	}
});

test("pre-copy bounds are the core bounds", () => {
	const api = loadedCatalog();
	expect(Number(api.ros_catalog.catalog_bytes())).toBe(MAX_CATALOG_BYTES);
	expect(Number(api.ros_catalog.catalog_entries())).toBe(MAX_CATALOG_ENTRIES);
});

test("the byte bound holds before anything is parsed", () => {
	const padded = (length: number) => {
		const output = new Uint8Array(length).fill(0x20);
		output.set(valid);
		return output;
	};
	expect(parseCatalog(padded(MAX_CATALOG_BYTES))).toEqual(document());
	expect(() => parseCatalog(padded(MAX_CATALOG_BYTES + 1))).toThrow("byte bound");
	// Not even JSON, so the bound has to come first.
	expect(() => parseCatalog(new Uint8Array(MAX_CATALOG_BYTES + 1))).toThrow("byte bound");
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
	for (const key of ["types", "topics", "services", "actions", "cameras", "audio"]) {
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
		[
			"is not of type integer",
			(value) => (value.types[0].definition.type_description.fields[0].type.capacity = 2 ** 53),
		],
		[
			"is not of type integer",
			(value) => (value.types[0].definition.type_description.fields[0].type.string_capacity = 2 ** 53),
		],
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
});

test("a mutated catalog either parses whole or throws a CatalogError", () => {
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
});
