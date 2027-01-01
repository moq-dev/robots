import { expect, test } from "bun:test";
import { compile } from "../src/catalog.js";
import { CatalogError, MAX_CATALOG_BYTES, MAX_CATALOG_ENTRIES, parseCatalog } from "../src/index.js";
import { random } from "./random.js";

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

test("a closed object without properties accepts only the empty object", () => {
	const check = compile({ type: "object", additionalProperties: false });
	check({}, "");
	expect(() => check({ extra: true }, "")).toThrow(CatalogError);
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
	expect(() => parseCatalog(many(MAX_CATALOG_ENTRIES + 1))).toThrow("more than 4096 items");
	for (const key of ["types", "topics", "services", "actions", "cameras", "audio"]) {
		const value = document();
		value[key] = Array.from({ length: MAX_CATALOG_ENTRIES + 1 }, () => 0);
		expect(() => parseCatalog(bytes(value))).toThrow(`/${key} has more than 4096 items`);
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
	];
	for (const [message, mutate] of cases) {
		const value = document();
		mutate(value);
		expect(() => parseCatalog(bytes(value))).toThrow(message);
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
