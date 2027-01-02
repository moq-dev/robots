/** Independent JSON.parse oracle for exact integer fixtures. */
export function wideIntegerReviver(...fields: string[]) {
	return (key: string, value: unknown, context?: { source?: string }) => {
		if (typeof value !== "number" || !fields.includes(key)) return value;
		if (!context?.source) throw new Error("test oracle needs JSON.parse context.source");
		return /^\d+$/.test(context.source) ? BigInt(context.source) : value;
	};
}
