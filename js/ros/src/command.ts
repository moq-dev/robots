/** Command v1 with the wire's unsigned integers represented losslessly. @internal */
export function validCommand(value: unknown): boolean {
	if (value === null || typeof value !== "object" || Array.isArray(value)) return false;
	const fields = value as Record<string, unknown>;
	if (!Object.hasOwn(fields, "kind")) return false;
	for (const [key, field] of Object.entries(fields)) {
		switch (key) {
			case "kind":
				if (
					typeof field !== "string" ||
					!["claim", "heartbeat", "release", "takeover", "estop", "clear_estop"].includes(field)
				)
					return false;
				break;
			case "expected_broadcast_identity":
				if (typeof field !== "string" || field.length === 0 || [...field].length > 256) return false;
				break;
			case "expected_lease_epoch":
			case "grant_id":
				if (
					field !== null &&
					(typeof field !== "bigint" || field < (key === "grant_id" ? 1n : 0n) || field >= 1n << 64n)
				)
					return false;
				break;
			default:
				return false;
		}
	}
	return true;
}
