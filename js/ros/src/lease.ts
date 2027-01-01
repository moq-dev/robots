import { utf8 } from "./core.js";

/** A lease frame is a handful of integers and one identity. */
export const MAX_LEASE_BYTES = 4096;
const U64 = (1n << 64n) - 1n;

/**
 * Who may move the robot, as the robot last echoed it on `ros/lease`. The robot decides every transition, so this is
 * the only proof that a claim, release, or E-stop took effect.
 */
export interface Lease {
	/** The robot process that echoed this. It changes when the robot restarts. */
	broadcast_identity: string;
	/** Goes up by one on every transition. Motion, calls, and goals carry it as their fence. */
	lease_epoch: bigint;
	/** The {@link operatorKey} of the operator in control, or zero for none. */
	owner: bigint;
	/** The rank that the owner claimed with. */
	rank: number;
	/** Whether the E-stop is latched. Nothing moves until an operator of `estop_rank` or higher clears it. */
	estop: boolean;
	estop_rank: number;
	/** The robot clock, in milliseconds, at the last transition. */
	changed_at: bigint;
	/** The robot stops and latches the E-stop after this long without a heartbeat of the owner. */
	ttl_ms: bigint;
}

/** A peer's lease broke its shape. */
export class LeaseError extends Error {
	override readonly name = "LeaseError";
}

const INTEGERS = ["lease_epoch", "owner", "changed_at", "ttl_ms"] as const;
const isRank = (value: unknown): value is number =>
	Number.isInteger(value) && (value as number) >= 0 && (value as number) <= 255;

/**
 * Check a lease inside a document that {@link reviveLease} read.
 *
 * @internal
 */
export function checkLease(value: unknown): Lease {
	const fields = value as Record<string, unknown>;
	if (typeof value !== "object" || value === null) throw new LeaseError("lease is not an object");
	const wide = {} as Record<(typeof INTEGERS)[number], bigint>;
	for (const name of INTEGERS) {
		const integer = fields[name];
		if (typeof integer !== "bigint" || integer < 0n || integer > U64)
			throw new LeaseError(`lease.${name} is not a u64`);
		wide[name] = integer;
	}
	const { broadcast_identity, rank, estop, estop_rank } = fields;
	if (typeof broadcast_identity !== "string" || !isIdentity(broadcast_identity)) {
		throw new LeaseError("lease.broadcast_identity is invalid");
	}
	if (!isRank(rank) || !isRank(estop_rank)) throw new LeaseError("lease rank is not a u8");
	if (typeof estop !== "boolean") throw new LeaseError("lease.estop is not a boolean");
	return { broadcast_identity, rank, estop, estop_rank, ...wide };
}

const NO_SOURCE = "Exact lease integers require JSON.parse reviver context.source";

/** @internal */
export function wideIntegerReviver(...fields: string[]) {
	return (key: string, value: unknown, context?: { source?: string }) => {
		if (typeof value !== "number" || !fields.includes(key)) return value;
		const token = context?.source;
		if (typeof token !== "string") throw new LeaseError(NO_SOURCE);
		// Only decimal u64 candidates become bigints. Let checkLease reject other forms
		// on the lease itself, since an unknown extension can reuse any of these names.
		return /^\d{1,20}$/.test(token) ? BigInt(token) : value;
	};
}

/** @internal */
export const reviveLease = wideIntegerReviver(...INTEGERS);

/** Check before connecting, even if the robot is offline. @internal */
export function requireLeaseSupport(): void {
	if (JSON.parse('{"owner":9007199254740993}', reviveLease).owner !== 9007199254740993n) {
		throw new LeaseError(NO_SOURCE);
	}
}

/** Whether the causal fence can carry this broadcast identity. */
export function isIdentity(value: string): boolean {
	const bytes = new TextEncoder().encode(value).byteLength;
	return bytes >= 1 && bytes <= 256 && !value.includes("\0");
}

/** Parse a peer's `ros/lease` frame. Throws {@link LeaseError}. */
export function parseLease(bytes: Uint8Array): Lease {
	if (bytes.byteLength > MAX_LEASE_BYTES) throw new LeaseError(`lease is ${bytes.byteLength} bytes`);
	let value: unknown;
	try {
		value = JSON.parse(utf8(bytes), reviveLease);
	} catch (cause) {
		if (cause instanceof LeaseError) throw cause;
		throw new LeaseError("lease is not JSON", { cause });
	}
	return checkLease(value);
}

/** The lease `owner` of an operator ID: its FNV-1a hash, never zero. */
export function operatorKey(operator: string): bigint {
	let hash = 1469598103934665603n;
	for (const byte of new TextEncoder().encode(operator)) {
		hash = ((hash ^ BigInt(byte)) * 1099511628211n) & U64;
	}
	return hash === 0n ? 1n : hash;
}
