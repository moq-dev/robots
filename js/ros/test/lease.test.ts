import { expect, test } from "bun:test";
import { LeaseError, operatorKey, parseLease } from "../src/index.js";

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

test("a lease that is not exactly one is refused", () => {
	for (const broken of [
		"",
		"null",
		"[]",
		"{}",
		text.replace("9007199254740993", "18446744073709551616"),
		text.replace("9007199254740993", "-1"),
		text.replace("9007199254740993", "1.5"),
		text.replace("9007199254740993", "1e3"),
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
