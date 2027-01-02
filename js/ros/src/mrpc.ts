/**
 * MRPC v1, the envelope that carries one service, action, or publish message, byte for byte as
 * `ros_bridge` writes it. Payloads stay opaque CDR. `tests/fixtures/ros_rpc/` holds both sides to it.
 *
 * @internal
 */
import { lend, loadedBridge, utf8 } from "./core.js";
import { checkLease, type Lease, LeaseError, reviveLease } from "./lease.js";

/** The largest frame body. Its four byte length comes on top. */
export const MAX_RPC_BODY_BYTES = 4 * 1024 * 1024;
/** The largest MoQ frame that can hold an MRPC frame. */
export const MAX_RPC_FRAME_BYTES = MAX_RPC_BODY_BYTES + 4;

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
	const { kind, typeHash, fence, payload, status } = frame;
	const json = statusText(status);
	// Bound the copies into WASM before lending any large buffers.
	if (
		payload.length > MAX_RPC_BODY_BYTES ||
		json.length > MAX_RPC_BODY_BYTES ||
		typeHash.length > 71 ||
		fence.identity.length > 256
	) {
		throw new MrpcError("RPC frame above size limit");
	}
	const bridge = loadedBridge();
	return bridge.arena(() => {
		const result = bridge.ros_bridge.encode_frame(
			KINDS[kind],
			lend(bridge, typeHash),
			lend(bridge, fence.identity),
			fence.epoch,
			lend(bridge, payload),
			lend(bridge, json),
			lend(bridge, status?.code ?? ""),
		);
		const { tag, fields } = bridge.types.Result_Vec_u8_ros_bridge_mrpc_FrameError.split(result);
		if (tag === "Err") {
			const error = bridge.ros_bridge.FrameError.split(fields._0).tag;
			throw new MrpcError(error === "TooLarge" ? "RPC frame above size limit" : `invalid RPC frame: ${error}`);
		}
		return bridge.copyBytes(fields._0);
	});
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

// An identity is an opaque UTF-8 string, including any initial U+FEFF.
const identityDecoder = new TextDecoder("utf-8", { fatal: true, ignoreBOM: true });

/** Decode one whole frame. Its payload is a view of `input`. */
export function decodeFrame(input: Uint8Array): RpcFrame {
	if (input.length > MAX_RPC_FRAME_BYTES) throw new MrpcError("RPC frame has the wrong length");
	const bridge = loadedBridge();
	return bridge.arena(() => {
		const r = bridge.ros_bridge;
		const result = bridge.types.Result_ros_bridge_mrpc_Frame_ros_bridge_mrpc_FrameError.split(
			r.decode_frame(lend(bridge, input)),
		);
		if (result.tag === "Err") throw new MrpcError(`invalid RPC frame: ${r.FrameError.split(result.fields._0).tag}`);
		const { fields: frame } = r.Frame.split(result.fields._0);
		const kind = KIND_NAMES.get(frame.kind);
		if (!kind) throw new MrpcError("unknown RPC frame kind");
		const status = decodeStatus(input.subarray(Number(frame.status_start)));
		if (!r.decode_status(frame.kind, frame.has_status, lend(bridge, status?.code ?? ""))) {
			throw new MrpcError("inconsistent RPC status");
		}
		return {
			kind,
			typeHash: utf8(input.subarray(Number(frame.hash_start), Number(frame.hash_end))),
			fence: {
				identity: identityDecoder.decode(input.subarray(Number(frame.identity_start), Number(frame.identity_end))),
				epoch: frame.epoch,
			},
			payload: input.subarray(Number(frame.payload_start), Number(frame.payload_end)),
			...(status ? { status } : {}),
		};
	});
}
