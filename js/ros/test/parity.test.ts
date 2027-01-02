import { expect, test } from "bun:test";
import { parseCatalog } from "../src/catalog.js";
import { type ByteMode, CdrError, Core } from "../src/core.js";
import { MessageType, MessageTypeError, MessageTypes } from "../src/message.js";

/**
 * Every codec call of `tests/ros_cdr.rs`, which runs the `mir2rs` build over the golden ROS 2 frames and seeded byte
 * mutations of them, as `operation, inputs..., tag, output` in hex.
 */
const path = process.env.ROS_CDR_PARITY;
if (!path) throw new Error("ROS_CDR_PARITY is not set: run this with `just test-js-ros`");
const calls = (await Bun.file(path).text())
	.split("\n")
	.slice(0, -1)
	.map((line) => {
		const [operation, ...rest] = line.split("\t");
		const output = Uint8Array.fromHex(rest.pop() as string);
		const tag = rest.pop() as string;
		return { operation, inputs: rest.map((input) => Uint8Array.fromHex(input)), tag, output };
	});

const core = await Core.load();
const text = new TextDecoder("utf-8", { ignoreBOM: true });
const MODES: Record<string, ByteMode> = {
	cdr_to_json: "numbers",
	cdr_to_json_base64: "base64",
	cdr_to_json_metadata: "metadata",
};

function run(operation: string, inputs: Uint8Array[]): string | Uint8Array {
	const [first, second, third] = inputs;
	if (operation === "compile_schema_text")
		return core.compile(text.decode(first), text.decode(second), text.decode(third));
	if (operation === "compile_idl_text")
		return core.compileIdl(text.decode(first), text.decode(second), text.decode(third));
	if (operation === "compile_type_description") return core.compileTypeDescription(text.decode(first));
	if (operation === "hash_type_description") return core.hashTypeDescription(text.decode(first));
	if (operation === "ros2msg_from_type_description") return core.ros2msgFromTypeDescription(text.decode(first));
	if (operation === "json_schema_from_type_description") return core.jsonSchemaFromTypeDescription(text.decode(first));
	if (operation in MODES) return core.decode(first, second, MODES[operation]);
	if (operation === "json_to_cdr") return core.encode(first, text.decode(second));
	if (operation === "json_to_cdr_base64") return core.encode(first, text.decode(second), "base64");
	if (operation === "json_to_cdr_with_blobs") return core.encodeWithBlobs(first, text.decode(second), third);
	throw new Error(`unknown operation ${operation}`);
}

test("the packaged WASM gives the same CDR and JSON as mir2rs for every golden and mutated frame", () => {
	const seen = new Map<string, number>();
	let skipped = 0;
	for (const { operation, inputs, tag, output } of calls) {
		// This package hands the codec JavaScript strings, which can't be malformed UTF-8.
		const strings =
			operation === "compile_schema_text" ||
			operation === "compile_idl_text" ||
			operation === "compile_type_description" ||
			operation === "hash_type_description" ||
			operation === "ros2msg_from_type_description" ||
			operation === "json_schema_from_type_description"
				? inputs
				: operation.startsWith("json")
					? inputs.slice(1, 2)
					: [];
		if (strings.some((input) => Buffer.compare(new TextEncoder().encode(text.decode(input)), input) !== 0)) {
			skipped++;
			continue;
		}
		let result: string;
		try {
			const value = run(operation, inputs);
			result = typeof value === "string" ? value : value.toHex();
			const expected = typeof value === "string" ? text.decode(output) : output.toHex();
			if (result !== expected || tag !== "Ok") throw new Error(`${operation} gave ${result}, not ${tag} ${expected}`);
		} catch (error) {
			if (!(error instanceof CdrError) || error.code !== tag) throw error;
		}
		seen.set(`${operation} ${tag}`, (seen.get(`${operation} ${tag}`) ?? 0) + 1);
	}
	for (const operation of [
		...Object.keys(MODES),
		"compile_idl_text",
		"compile_type_description",
		"hash_type_description",
		"ros2msg_from_type_description",
		"json_schema_from_type_description",
		"json_to_cdr",
		"json_to_cdr_base64",
		"json_to_cdr_with_blobs",
	]) {
		expect(seen.get(`${operation} Ok`), operation).toBeGreaterThan(0);
	}
	expect(seen.get("cdr_to_json InvalidFrame")).toBeGreaterThan(100);
	expect(skipped).toBeLessThan(calls.length / 10);
});

test("the position of each byte sequence finds the bytes that the other forms copy", () => {
	/** Replace every `{ offset, length }` beside an array of numbers by the elements it points at. */
	const expand = (metadata: unknown, numbers: unknown, frame: Uint8Array): unknown => {
		if (Array.isArray(numbers)) {
			if (Array.isArray(metadata)) return metadata.map((item, index) => expand(item, numbers[index], frame));
			const { offset, length } = metadata as { offset: number; length: number };
			expect(length).toBe(numbers.length);
			return [...frame.subarray(offset, offset + length)];
		}
		if (typeof numbers !== "object" || numbers === null) return metadata;
		return Object.fromEntries(
			Object.entries(numbers).map(([key, value]) => [
				key,
				expand((metadata as Record<string, unknown>)[key], value, frame),
			]),
		);
	};
	/** An `int8` is signed in JSON and a byte in a view. */
	const unsigned = (value: unknown): unknown =>
		Array.isArray(value)
			? value.map((item) =>
					typeof item === "number" && Number.isInteger(item) && item < 0 && item >= -128 ? item + 256 : unsigned(item),
				)
			: typeof value === "object" && value !== null
				? Object.fromEntries(Object.entries(value).map(([key, item]) => [key, unsigned(item)]))
				: value;
	let views = 0;
	for (const { operation, inputs, tag, output } of calls) {
		if (operation !== "cdr_to_json") continue;
		const [schema, frame] = inputs;
		if (tag !== "Ok") {
			let code: string | undefined;
			try {
				core.decode(schema, frame, "metadata");
			} catch (error) {
				code = (error as CdrError).code;
			}
			// The positions take less room than the elements, so only the size bound can tell the two apart.
			if (tag !== "PayloadTooLarge") expect(code as string).toBe(tag);
			continue;
		}
		const metadata = core.decode(schema, frame, "metadata");
		if (metadata.includes('"offset"')) views++;
		expect(unsigned(expand(JSON.parse(metadata), JSON.parse(text.decode(output)), frame))).toEqual(
			unsigned(JSON.parse(text.decode(output))),
		);
	}
	expect(views).toBeGreaterThan(10);
});

const field = (name: string, type_id: number, rest: object = {}) => ({
	name,
	type: { type_id, capacity: 0, string_capacity: 0, nested_type_name: "", ...rest },
});

/** A catalog type with the hash that the proven crate gives its definition. */
function typeOf(definition: string, fields: ReturnType<typeof field>[], references: [string, string, typeof fields][]) {
	const type_name = "example/msg/Blob";
	return {
		type_name,
		type_hash: core.hash(type_name, definition, references.map(([name, text]) => `${name}\n${text}`).join("\n===\n")),
		definition: {
			type_description: { type_name, fields },
			referenced_type_descriptions: references.map(([type_name, , fields]) => ({ type_name, fields })),
		},
	};
}

test("byte sequences decode to views of the frame's own memory, at any depth", () => {
	const part = { nested_type_name: "example/msg/Part" };
	const type = new MessageType(
		core,
		typeOf(
			"uint8[] data\nint8[3] fixed\nexample/msg/Part[] parts\nuint16[] words\nuint8 one\n",
			[
				field("data", 3 + 144),
				field("fixed", 2 + 48, { capacity: 3 }),
				field("parts", 1 + 144, part),
				field("words", 5 + 144),
				field("one", 3),
			],
			[["example/msg/Part", "string name\nbyte[] body\n", [field("name", 17), field("body", 16 + 144)]]],
		),
	);
	const encoded = type.encode({
		data: Uint8Array.of(1, 2, 3, 255),
		fixed: [-1, 0, 1],
		parts: [
			{ name: "a", body: [9, 8] },
			{ name: "b", body: [] },
		],
		words: Uint16Array.of(7, 65535),
		one: 5,
	});
	// What was decoded can be sent back, and a Node Buffer works for unsigned byte sequences.
	const decoded = type.decode(encoded) as { data: Uint8Array; fixed: Int8Array };
	expect(type.encode(decoded)).toEqual(encoded);
	expect(decoded.fixed).toEqual(Int8Array.of(-1, 0, 1));
	expect(type.encode({ ...decoded, data: Buffer.from(decoded.data) })).toEqual(encoded);
	// Signed/unsigned typed-array mismatches are rejected instead of reinterpreting two's-complement bytes.
	for (const mismatch of [
		{ ...decoded, fixed: Uint8Array.of(255, 0, 1) },
		{ ...decoded, fixed: Uint8Array.of(0, 1, 2) },
		{ ...decoded, fixed: Buffer.from(decoded.fixed) },
		{ ...decoded, data: Int8Array.of(-1, 0, 1) },
		{ ...decoded, data: Int8Array.of(1, 2, 3) },
	]) {
		expect(() => type.encode(mismatch)).toThrow(CdrError);
	}
	for (const parts of [null, 1, {}, [null], [[]]]) expect(() => type.encode({ ...decoded, parts })).toThrow(CdrError);
	// A frame inside a larger buffer, as the transport hands them over.
	const buffer = new Uint8Array(encoded.length + 32);
	buffer.set(encoded, 13);
	const frame = buffer.subarray(13, 13 + encoded.length);
	const value = type.decode(frame) as {
		data: Uint8Array;
		fixed: Int8Array;
		parts: { name: string; body: Uint8Array }[];
	};
	expect(value as unknown).toEqual({
		data: Uint8Array.of(1, 2, 3, 255),
		fixed: Int8Array.of(255, 0, 1),
		parts: [
			{ name: "a", body: Uint8Array.of(9, 8) },
			{ name: "b", body: new Uint8Array() },
		],
		words: [7, 65535],
		one: 5,
	});
	for (const view of [value.data, value.fixed, value.parts[0].body]) expect(view.buffer).toBe(buffer.buffer);
	buffer[value.data.byteOffset] = 42;
	expect(value.data[0]).toBe(42);
});

test("a full bulk frame preserves signed occupancy values and rejects overflow", () => {
	const type = new MessageType(core, typeOf("int8[] data\n", [field("data", 146)], []));
	const data = new Int8Array(64 * 1024 * 1024 - 8);
	data[0] = -1;
	data[data.length - 1] = -128;
	const encoded = type.encode({ data });
	expect(encoded.length).toBe(64 * 1024 * 1024);
	const decoded = type.decode(encoded) as { data: Int8Array };
	expect(decoded.data).toBeInstanceOf(Int8Array);
	expect(decoded.data.buffer).toBe(encoded.buffer);
	expect(decoded.data[0]).toBe(-1);
	expect(decoded.data.at(-1)).toBe(-128);
	expect(type.encode({ data: Uint8Array.of(255).buffer })).toEqual(type.encode({ data: [-1] }));
	for (const invalid of [
		[128],
		[-129],
		[0.5],
		{ offset: 0, length: 0 },
		new Uint8Array(data.length + 1),
		new Int8Array(data.length + 1),
	])
		expect(() => type.encode({ data: invalid })).toThrow(CdrError);
});

test("a reference can be a service or action message", () => {
	for (const name of ["example/srv/Part_Request", "example/action/Part_Goal"]) {
		const type = new MessageType(
			core,
			typeOf(
				`${name} part\n`,
				[field("part", 1, { nested_type_name: name })],
				[[name, "int8[] data\n", [field("data", 146)]]],
			),
		);
		const value = { part: { data: Int8Array.of(-1) } };
		expect(type.decode(type.encode(value))).toEqual(value);
	}
});

test("a definition has to hash to what the catalog says", () => {
	const type = typeOf("uint8[] data\n", [field("data", 3 + 144)], []);
	expect(new MessageType(core, type).hash).toBe(type.type_hash);
	expect(() => new MessageType(core, { ...type, type_hash: `RIHS01_${"0".repeat(64)}` })).toThrow("hashes to");
	const renamed = structuredClone(type);
	renamed.definition.type_description.fields[0].name = "other";
	expect(() => new MessageType(core, renamed)).toThrow("hashes to");
	const unknown = structuredClone(type);
	unknown.definition.type_description.fields[0].type.type_id = 250;
	expect(() => new MessageType(core, unknown)).toThrow(MessageTypeError);
	const mismatched = structuredClone(type);
	mismatched.definition.type_description.type_name = "example/msg/Other";
	expect(() => new MessageType(core, mismatched)).toThrow(MessageTypeError);
});

test("IDL char (type_id = 13) preserves its IDL RIHS01 hash and encodes/decodes end-to-end", () => {
	const definition = {
		type_description: {
			type_name: "example/msg/IdlChar",
			fields: [
				field("single", 13),
				field("fixed", 13 + 48, { capacity: 3 }),
				field("bounded", 13 + 96, { capacity: 4 }),
				field("stream", 13 + 144),
			],
		},
		referenced_type_descriptions: [],
	};
	const json = JSON.stringify(definition);
	const idlHash = core.hashTypeDescription(json);
	const msgHash = core.hash(
		"example/msg/IdlChar",
		"char single\nchar[3] fixed\nchar[<=4] bounded\nchar[] stream\n",
		"",
	);
	expect(idlHash).toMatch(/^RIHS01_[0-9a-f]{64}$/);
	expect(idlHash).not.toBe(msgHash);
	expect(core.ros2msgFromTypeDescription(json)).toBe("char single\nchar[3] fixed\nchar[<=4] bounded\nchar[] stream\n");

	const catalogBytes = new TextEncoder().encode(
		JSON.stringify({
			version: 1,
			types: [{ type_name: "example/msg/IdlChar", type_hash: idlHash, definition }],
			topics: [
				{
					name: "/idl_char",
					type_name: "example/msg/IdlChar",
					type_hash: idlHash,
					qos_profile: "reliable",
				},
			],
			services: [],
			actions: [],
			cameras: [],
			qos_profiles: ["reliable"],
		}),
	);
	const remoteCatalog = parseCatalog(catalogBytes);
	const type = new MessageTypes(core, remoteCatalog).get("example/msg/IdlChar", idlHash);
	const encoded = type.encode({
		single: 65,
		fixed: Uint8Array.of(66, 67, 68),
		bounded: [69, 70],
		stream: Uint8Array.of(71, 72, 73),
	});
	const decoded = type.decode(encoded) as {
		single: number;
		fixed: Uint8Array;
		bounded: Uint8Array;
		stream: Uint8Array;
	};
	expect(decoded.single).toBe(65);
	expect(decoded.fixed).toEqual(Uint8Array.of(66, 67, 68));
	expect(decoded.bounded).toEqual(Uint8Array.of(69, 70));
	expect(decoded.stream).toEqual(Uint8Array.of(71, 72, 73));
	expect(decoded.stream.buffer).toBe(encoded.buffer);
	expect((type.jsonSchema() as { properties: Record<string, { type: string }> }).properties.single.type).toBe(
		"integer",
	);
	// Tampered hash (e.g. .msg type_id = 3 hash) must be refused.
	expect(
		() =>
			new MessageType(core, {
				type_name: "example/msg/IdlChar",
				type_hash: msgHash,
				definition,
			}),
	).toThrow(MessageTypeError);
});

test("values that JSON would change are refused", () => {
	const type = new MessageType(core, typeOf("float64 x\nuint64 id\n", [field("x", 11), field("id", 9)], []));
	const id = (1n << 64n) - 1n;
	expect(type.decode(type.encode({ x: 0.1, id }))).toEqual({ x: 0.1, id: id.toString() });
	for (const x of [Number.NaN, Number.POSITIVE_INFINITY]) expect(() => type.encode({ x, id: 0 })).toThrow(TypeError);
	expect(() => type.encode({ x: 0, id: 0, extra: 1 })).toThrow(CdrError);
	expect(() => type.encode({ x: 0 })).toThrow(CdrError);
	expect(() => type.encode(undefined)).toThrow(TypeError);
});

test("paths come from the proven namespace", () => {
	expect(core.topicTrack("/camera/front")).toBe("t/%2Fcamera%2Ffront");
	expect(core.broadcastPath("fleet/r1")).toBe("fleet/r1/ros");
	expect(core.unescape(core.escape("/a b%é"))).toBe("/a b%é");
	expect(core.parseCommandPath("fleet/r1/.ros/cmd/rank-5/alice")).toEqual({
		prefix: "fleet/r1",
		rank: 5,
		operator: "alice",
	});
	expect(core.commandPath({ prefix: "fleet/r1", rank: 0, operator: "alice" })).toBe("fleet/r1/.ros/cmd/alice");
	for (const prefix of ["..", "a/../b", "a%2fb", "a//b"])
		expect(() => core.parseCommandPath(`${prefix}/.ros/cmd/bob`)).toThrow(TypeError);
	for (const bad of ["", "alice", "a/../b", "fleet/r1"])
		expect(() => core.parseCommandPath(bad)).toThrow(/invalid command path/);
	expect(() => core.escape("")).toThrow(TypeError);
});
