/**
 * MRPC v1, the envelope that carries one service, action, or publish message, byte for byte as
 * `rs/moq-ros/src/rpc/mod.rs` writes it. Payloads stay opaque CDR. `tests/fixtures/ros_rpc/` holds both sides to it.
 *
 * @internal
 */
import { utf8 } from "./core.js";
import { checkLease, isIdentity, type Lease, LeaseError, reviveLease } from "./lease.js";

/** The largest frame body. Its four byte length comes on top. */
export const MAX_RPC_BODY_BYTES = 4 * 1024 * 1024;
/** The largest MoQ frame that can hold an MRPC frame. */
export const MAX_RPC_FRAME_BYTES = MAX_RPC_BODY_BYTES + 4;

const MAGIC = 0x4d525043;
const VERSION = 1;
const HASH = /^RIHS01_[0-9a-fA-F]{64}$/;

const KINDS = {
	ServiceRequest: 1,
	ServiceResponse: 2,
	ActionGoal: 3,
	ActionAccepted: 4,
	ActionFeedback: 5,
	ActionResult: 6,
	ActionCancel: 7,
	TopicPublish: 8,
	Status: 9,
} as const;

export type RpcKind = keyof typeof KINDS;
const KIND_NAMES = new Map(Object.entries(KINDS).map(([name, value]) => [value as number, name as RpcKind]));

const CODES = [
	"OK",
	"CANCELLED",
	"REJECTED",
	"ABORTED",
	"BUSY",
	"UNKNOWN_SERVICE",
	"UNKNOWN_ACTION",
	"TIMEOUT",
	"REPLAY",
	"MISSING_FENCE",
	"STALE_FENCE",
	"ESTOP_ACTIVE",
	"LEASE_HELD",
	"ROBOT_RESTARTED",
	"TOPIC_NOT_PUBLISHABLE",
	"TYPE_MISMATCH",
	"MALFORMED",
] as const;

/** Why the robot ended a call. */
export type RpcStatusCode = (typeof CODES)[number];

/** The robot's verdict on a call, with the lease it judged by when that was the reason. */
export interface RpcStatus {
	code: RpcStatusCode;
	message: string;
	lease?: Lease;
}

/** The robot state that a call was made against. The robot refuses the call once either part moved on. */
export interface Fence {
	identity: string;
	epoch: bigint;
}

export interface RpcFrame {
	kind: RpcKind;
	typeHash: string;
	fence: Fence;
	payload: Uint8Array;
	status?: RpcStatus;
}

/** A frame that is not MRPC v1. */
export class MrpcError extends Error {
	override readonly name = "MrpcError";
}

const encoder = new TextEncoder();

function statusText(status: RpcStatus | undefined): string {
	if (!status) return "null";
	const { code, message, lease } = status;
	if (!lease) return JSON.stringify({ code, message, lease: null });
	// `JSON.stringify` has no form for a bigint, so the integers go in by hand in the field order of the Rust struct.
	const text =
		`{"broadcast_identity":${JSON.stringify(lease.broadcast_identity)},"lease_epoch":${lease.lease_epoch}` +
		`,"owner":${lease.owner},"rank":${lease.rank},"estop":${lease.estop},"estop_rank":${lease.estop_rank}` +
		`,"changed_at":${lease.changed_at},"ttl_ms":${lease.ttl_ms}}`;
	return `{"code":"${code}","message":${JSON.stringify(message)},"lease":${text}}`;
}

export function encodeFrame(frame: RpcFrame): Uint8Array {
	if (!HASH.test(frame.typeHash)) throw new MrpcError("invalid RIHS01 type hash");
	if (!isIdentity(frame.fence.identity)) throw new MrpcError("invalid causal fence");
	const hash = encoder.encode(frame.typeHash);
	const identity = encoder.encode(frame.fence.identity);
	const status = encoder.encode(statusText(frame.status));
	const body = 8 + 2 + hash.length + 2 + identity.length + 8 + 4 + frame.payload.length + 4 + status.length;
	if (body > MAX_RPC_BODY_BYTES) throw new MrpcError(`RPC frame is ${body} bytes, above ${MAX_RPC_BODY_BYTES}`);

	const output = new Uint8Array(4 + body);
	const view = new DataView(output.buffer);
	let at = 0;
	const u8 = (value: number) => view.setUint8(at++, value);
	const u16 = (value: number) => {
		view.setUint16(at, value);
		at += 2;
	};
	const u32 = (value: number) => {
		view.setUint32(at, value);
		at += 4;
	};
	const bytes = (value: Uint8Array) => {
		output.set(value, at);
		at += value.length;
	};
	u32(body);
	u32(MAGIC);
	u8(VERSION);
	u8(KINDS[frame.kind]);
	u8(frame.status ? 1 : 0);
	u8(0);
	u16(hash.length);
	bytes(hash);
	u16(identity.length);
	bytes(identity);
	view.setBigUint64(at, frame.fence.epoch);
	at += 8;
	u32(frame.payload.length);
	bytes(frame.payload);
	u32(status.length);
	bytes(status);
	return output;
}

function decodeStatus(bytes: Uint8Array): RpcStatus | undefined {
	let value: unknown;
	try {
		value = JSON.parse(utf8(bytes), reviveLease);
	} catch (cause) {
		if (cause instanceof LeaseError) throw cause;
		throw new MrpcError("RPC status is not JSON", { cause });
	}
	if (value === null) return undefined;
	const { code, message, lease } = value as Record<string, unknown>;
	if (typeof message !== "string" || !CODES.includes(code as RpcStatusCode)) throw new MrpcError("invalid RPC status");
	return {
		code: code as RpcStatusCode,
		message,
		...(lease === null || lease === undefined ? {} : { lease: checkLease(lease) }),
	};
}

function statusFits({ kind, payload, status }: RpcFrame): boolean {
	if (kind === "Status") return status !== undefined && payload.length === 0;
	if (kind === "ActionCancel") return payload.length === 0;
	if (kind === "ActionResult" && status) return status.code === "CANCELLED" || status.code === "ABORTED";
	return status === undefined;
}

/** Decode one whole frame. Its payload is a view of `input`. */
export function decodeFrame(input: Uint8Array): RpcFrame {
	const view = new DataView(input.buffer, input.byteOffset, input.byteLength);
	if (input.byteLength < 4) throw new MrpcError("truncated RPC frame");
	if (input.byteLength > MAX_RPC_FRAME_BYTES || view.getUint32(0) !== input.byteLength - 4) {
		throw new MrpcError("RPC frame has the wrong length");
	}
	let at = 4;
	const take = (length: number) => {
		if (length > input.byteLength - at) throw new MrpcError("truncated RPC frame");
		at += length;
		return at - length;
	};
	const bytes = (length: number) => {
		const start = take(length);
		return input.subarray(start, start + length);
	};
	const text = (length: number) => {
		try {
			return utf8(bytes(length));
		} catch (cause) {
			throw new MrpcError("RPC text is not UTF-8", { cause });
		}
	};
	if (view.getUint32(take(4)) !== MAGIC || view.getUint8(take(1)) !== VERSION) {
		throw new MrpcError("unsupported RPC frame");
	}
	const kind = KIND_NAMES.get(view.getUint8(take(1)));
	if (!kind) throw new MrpcError("unknown RPC frame kind");
	const hasStatus = view.getUint8(take(1));
	if (hasStatus > 1 || view.getUint8(take(1)) !== 0) throw new MrpcError("invalid RPC flags");
	const typeHash = text(view.getUint16(take(2)));
	const identity = text(view.getUint16(take(2)));
	const epoch = view.getBigUint64(take(8));
	const payload = bytes(view.getUint32(take(4)));
	const status = decodeStatus(bytes(view.getUint32(take(4))));
	if (at !== input.byteLength) throw new MrpcError("trailing RPC bytes");

	const frame: RpcFrame = { kind, typeHash, fence: { identity, epoch }, payload, ...(status ? { status } : {}) };
	if (!HASH.test(typeHash)) throw new MrpcError("invalid RIHS01 type hash");
	if (!isIdentity(identity)) throw new MrpcError("invalid causal fence");
	if (hasStatus !== (status ? 1 : 0) || !statusFits(frame)) throw new MrpcError("inconsistent RPC status");
	return frame;
}
