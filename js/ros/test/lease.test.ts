import { expect, test } from "bun:test";
import { LeaseError, operatorKey, parseLease, Robot } from "../src/index.js";
import { decodeFrame, encodeFrame } from "../src/mrpc.js";

const text =
	'{"broadcast_identity":"robot-1","lease_epoch":9007199254740993,"owner":12291101616808316325,"rank":5,"estop":false,"estop_rank":0,"changed_at":18446744073709551615,"ttl_ms":2000}';
const parse = (json: string) => parseLease(new TextEncoder().encode(json));

test("64-bit fields keep every digit", () => {
	expect(parse(text)).toEqual({
		broadcast_identity: "robot-1",
		lease_epoch: 9007199254740993n,
		owner: 12291101616808316325n,
		rank: 5,
		estop: false,
		estop_rank: 0,
		changed_at: (1n << 64n) - 1n,
		ttl_ms: 2000n,
	});
	expect(operatorKey("alice")).toBe(12291101616808316325n);
});

test("only the lease's own numeric fields require unquoted u64 tokens", () => {
	expect(parse(text.replace("}", ',"extra":{"owner":"1","ttl_ms":1e3,"lease_epoch":-1}}'))).toEqual(parse(text));
	for (const key of ["lease_epoch", "owner", "changed_at", "ttl_ms"] as const) {
		const field = new RegExp(`"${key}":[0-9]+`);
		const withValue = (token: string) => parse(text.replace(field, `"${key}":${token}`));
		expect(withValue("18446744073709551615")[key]).toBe(18446744073709551615n);
		for (const token of ['"1"', "-1", "-0", "1.5", "1.0000000000000001", "1e3", "18446744073709551616"]) {
			expect(() => withValue(token), `${key} = ${token}`).toThrow(LeaseError);
		}
	}
});

test("escaped keys and duplicates use the last JSON member's original token", () => {
	expect(parse(text.replace("owner", "o\\u0077ner"))).toEqual(parse(text));
	expect(() => parse(text.replace('"owner":12291101616808316325', '"o\\u0077ner":"0"'))).toThrow(LeaseError);
	// These adjacent integers would be the same Number.
	expect(parse(text.replace("}", ',"lease_epoch":9007199254740992}')).lease_epoch).toBe(9007199254740992n);
	expect(parse(text.replace("}", ',"o\\u0077ner":9007199254740993}')).owner).toBe(9007199254740993n);
	expect(() => parse(text.replace("}", ',"owner":"0"}'))).toThrow(LeaseError);
});

test("a runtime without reviver context.source fails before connecting or returning any lease", async () => {
	const lease = parse(text);
	const frame = encodeFrame({
		kind: "Status",
		typeHash: `RIHS01_${"a".repeat(64)}`,
		fence: { identity: lease.broadcast_identity, epoch: lease.lease_epoch },
		payload: new Uint8Array(),
		status: { code: "STALE_FENCE", message: "stale", lease },
	});
	const missing = "JSON.parse reviver context.source";
	const native = JSON.parse;
	let connecting: Promise<Robot>;
	try {
		JSON.parse = (json, revive) => native(json, revive && ((key, value) => revive(key, value)));
		expect(() => parse(text)).toThrow(missing);
		expect(() => decodeFrame(frame)).toThrow(missing);
		connecting = Robot.connect({ url: "https://relay.example.org/robot" });
	} finally {
		JSON.parse = native;
	}
	await expect(connecting).rejects.toThrow(missing);
});

test("a lease that is not exactly one is refused", () => {
	for (const broken of [
		"",
		"null",
		"[]",
		"{}",
		text.replace("9007199254740993", "01"),
		text.replace('"rank":5', '"rank":256'),
		text.replace("false", "0"),
		text.replace("robot-1", ""),
		text.replace("robot-1", "a\\u0000"),
		text.replace("robot-1", "a".repeat(257)),
		text.replace("robot-1", "a".repeat(5000)),
	]) {
		expect(() => parse(broken)).toThrow(LeaseError);
	}
	// An identity can look like a field without becoming one.
	const quoted = text.replace("robot-1", '\\"owner\\":1,');
	expect(parse(quoted)).toMatchObject({ broadcast_identity: '"owner":1,', owner: 12291101616808316325n });
});
