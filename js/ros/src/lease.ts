import { lend, loadedBridge, loadedCatalog, utf8 } from "./core.js";

/** A lease frame is a handful of integers and one identity. */
export const MAX_LEASE_BYTES = 4096;

/**
 * Who may move the robot, as the robot last echoed it on `ros/lease`. The robot decides every transition, so this is
 * the only proof that a claim, release, or E-stop took effect.
 */
export interface Lease {
	/** The robot process that echoed this. It changes when the robot restarts. */
	broadcast_identity: string;
	/** Goes up by one on every transition. Motion, calls, and goals carry it as their fence. */
	lease_epoch: bigint;
	/** The active claim's non-zero nonce, or zero when unowned, released, or E-stopped. */
	grant_id: bigint;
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

/** Whether the causal fence can carry this broadcast identity. */
export function isIdentity(value: string): boolean {
	const api = loadedBridge();
	return api.arena(() => api.ros_bridge.valid_identity(lend(api, value)));
}

/** @internal */
export function readLease(bytes: Uint8Array, status: boolean): Lease {
	const api = loadedCatalog();
	return api.arena(() => {
		const r = api.ros_catalog;
		const raw = lend(api, bytes);
		const result = api.types.Option_ros_catalog_envelope_LeaseSnapshot.split(
			status ? r.status_lease(raw) : r.decode_lease(raw),
		);
		if (result.tag === "None") throw new LeaseError("invalid ros/lease v1 snapshot");
		const { broadcast_identity, ...fields } = r.LeaseSnapshot.split(result.fields._0).fields;
		return { broadcast_identity: api.copyText(broadcast_identity), ...fields };
	});
}

/** @internal */
export function leaseText(lease: Lease): string {
	const api = loadedCatalog();
	return api.arena(() => {
		const snapshot = api.ros_catalog.LeaseSnapshot.make({
			...lease,
			broadcast_identity: api.types.String.make(lease.broadcast_identity),
		});
		const result = api.types.Option_Vec_u8.split(api.ros_catalog.encode_lease(snapshot));
		if (result.tag === "None") throw new LeaseError("invalid ros/lease v1 snapshot");
		return utf8(api.copyBytes(result.fields._0));
	});
}

/** Parse a peer's `ros/lease` frame. Throws {@link LeaseError}. */
export function parseLease(bytes: Uint8Array): Lease {
	if (bytes.byteLength > MAX_LEASE_BYTES) throw new LeaseError(`lease is ${bytes.byteLength} bytes`);
	return readLease(bytes, false);
}

/** The lease `owner` of an operator ID: truncated SHA-256 (big-endian first 8 bytes), never zero. */
export function operatorKey(operator: string): bigint {
	const bridge = loadedBridge();
	return bridge.arena(() => bridge.ros_bridge.operator_key(lend(bridge, operator)));
}
