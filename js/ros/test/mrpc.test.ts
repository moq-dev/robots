import { expect, test } from "bun:test";
import fc from "fast-check";
import { LeaseError, ready } from "../src/index.js";
import { decodeFrame, encodeFrame, MAX_RPC_BODY_BYTES, MrpcError, type RpcFrame } from "../src/mrpc.js";
import { random } from "./random.js";

await ready();

interface Golden {
	valid: {
		name: string;
		hex: string;
		kind: string;
		type_hash: string;
		identity: string;
		epoch: string;
		payload: string;
		status: null | { code: string; message: string; lease_epoch: string | null; owner: string | null };
	}[];
	invalid: { name: string; hex: string }[];
}

// `rs/moq-ros/src/rpc/test.rs` holds the Rust codec to the same file.
const golden: Golden = await Bun.file(new URL("../../../tests/fixtures/ros_rpc/mrpc.json", import.meta.url)).json();
const unhex = (hex: string) => Uint8Array.fromHex(hex);

test("golden frames decode and encode to the bytes that Rust reads and writes", () => {
	expect(golden.valid.length).toBeGreaterThan(8);
	for (const entry of golden.valid) {
		const bytes = unhex(entry.hex);
		const frame = decodeFrame(bytes);
		expect(frame.kind as string, entry.name).toBe(entry.kind);
		expect(frame.typeHash).toBe(entry.type_hash);
		expect(frame.fence).toEqual({ identity: entry.identity, epoch: BigInt(entry.epoch) });
		expect(frame.payload.toHex()).toBe(entry.payload);
		expect(frame.payload.buffer).toBe(bytes.buffer);
		expect(frame.status?.code as string | undefined).toBe(entry.status?.code);
		expect(frame.status?.message).toBe(entry.status?.message);
		expect(frame.status?.lease?.lease_epoch.toString()).toBe(entry.status?.lease_epoch ?? undefined);
		expect(frame.status?.lease?.owner.toString()).toBe(entry.status?.owner ?? undefined);
		expect(encodeFrame(frame).toHex(), entry.name).toBe(entry.hex);
	}
});

const refused = (error: unknown) => error instanceof MrpcError || error instanceof LeaseError;

test("golden malformed frames are refused", () => {
	expect(golden.invalid.length).toBeGreaterThan(8);
	for (const { name, hex } of golden.invalid) {
		let error: unknown;
		try {
			decodeFrame(unhex(hex));
		} catch (caught) {
			error = caught;
		}
		expect(refused(error), name).toBe(true);
	}
});

test("every truncation is refused, and a mutated frame never decodes to what Rust would not write", () => {
	const next = random(11);
	let decoded = 0;
	for (const { hex } of golden.valid) {
		const bytes = unhex(hex);
		for (let length = 0; length < bytes.length; length++) {
			expect(() => decodeFrame(bytes.subarray(0, length))).toThrow(MrpcError);
		}
		for (let round = 0; round < 1000; round++) {
			const mutated = bytes.slice();
			for (let flips = 1 + next(3); flips > 0; flips--) mutated[next(mutated.length)] = next(256);
			try {
				const frame = decodeFrame(mutated);
				expect(decodeFrame(encodeFrame(frame))).toEqual(frame);
				decoded++;
			} catch (error) {
				expect(refused(error)).toBe(true);
			}
		}
	}
	expect(decoded).toBeGreaterThan(100);
});

test("any frame that encodes decodes to itself", () => {
	const u64 = fc.bigInt({ min: 0n, max: (1n << 64n) - 1n });
	const u8 = fc.nat(255);
	const text = fc.string({ unit: "binary", maxLength: 40 });
	const identity = text.filter((value) => value.length > 0 && !value.includes("\0"));
	const lease = fc.record({
		broadcast_identity: identity,
		lease_epoch: u64,
		owner: u64,
		rank: u8,
		estop: fc.boolean(),
		estop_rank: u8,
		changed_at: u64,
		ttl_ms: u64,
	});
	const payload = fc.uint8Array({ maxLength: 200 });
	const body = fc.oneof(
		fc.record({
			kind: fc.constantFrom("ServiceRequest", "ServiceResponse", "ActionGoal", "ActionFeedback", "ActionResult"),
			payload,
		}),
		fc.record({
			kind: fc.constant("Status"),
			payload: fc.constant(new Uint8Array()),
			status: fc.record(
				{ code: fc.constantFrom("OK", "BUSY", "STALE_FENCE"), message: text, lease },
				{ requiredKeys: ["code", "message"] },
			),
		}),
	);
	fc.assert(
		fc.property(body, identity, u64, (body, identity, epoch) => {
			const frame = { ...body, typeHash: `RIHS01_${"a".repeat(64)}`, fence: { identity, epoch } } as RpcFrame;
			expect(decodeFrame(encodeFrame(frame))).toEqual(frame);
		}),
		{ seed: 1, numRuns: 500 },
	);
});

test("a body above the bound is refused on both sides", () => {
	const frame: RpcFrame = {
		kind: "ServiceRequest",
		typeHash: `RIHS01_${"0".repeat(64)}`,
		fence: { identity: "r", epoch: 0n },
		payload: new Uint8Array(MAX_RPC_BODY_BYTES),
	};
	expect(() => encodeFrame(frame)).toThrow("above");
	expect(() => decodeFrame(new Uint8Array(MAX_RPC_BODY_BYTES + 5))).toThrow("wrong length");
});

test("a leading U+FEFF is part of a causal identity", () => {
	const frame = decodeFrame(unhex(golden.valid[0].hex));
	for (const identity of ["\ufeff", "\ufeffrobot"]) {
		frame.fence.identity = identity;
		expect(decodeFrame(encodeFrame(frame))).toEqual(frame);
	}
});
