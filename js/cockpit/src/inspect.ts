import { node } from "./dom.js";

// One ROS message's field budget, even after expanding nested objects and arrays
// (ros_schema/src/ast.rt MAX_FIELDS, MAX_TEXT_BYTES). Never enumerate a whole point cloud.
export const FIELD_LIMIT = 512;
export const DEPTH_LIMIT = 64; // ros_cdr/src/wire.rt MAX_NESTING
const TEXT_LIMIT = 4096;

export function preview(value: unknown) {
	let remaining = FIELD_LIMIT;
	const numbers = new Map<string, number>();
	function visit(item: unknown, path: string, depth: number): unknown {
		if (typeof item === "number") numbers.set(path, item);
		if (typeof item === "string" && item.length > TEXT_LIMIT) return `${item.slice(0, TEXT_LIMIT)}…`;
		if (!item || typeof item !== "object") return item;
		if (depth >= DEPTH_LIMIT) return "…";
		if (item instanceof Uint8Array)
			return { bytes: item.length, data: Array.from(item.subarray(0, Math.min(remaining, 16))) };
		const result: Record<string, unknown> | unknown[] = Array.isArray(item) ? [] : Object.create(null);
		// for-in can materialize every array key before the first iteration.
		const keys = Array.isArray(item)
			? Array.from({ length: Math.min(item.length, remaining + 1) }, (_, i) => String(i))
			: Object.keys(item);
		for (const key of keys) {
			if (remaining-- <= 0) {
				if (Array.isArray(result)) result.push("…");
				else result["…"] = "More fields";
				break;
			}
			const field = visit((item as Record<string, unknown>)[key], path ? `${path}.${key}` : key, depth + 1);
			if (Array.isArray(result)) result.push(field);
			else result[key] = field;
		}
		return result;
	}
	return { json: JSON.stringify(visit(value, "", 0), null, 2), numbers };
}

export function inspector(parent: HTMLElement) {
	const tree = node("pre");
	const charts = node("div", undefined, "charts");
	parent.replaceChildren(tree, charts);
	const series = new Map<string, number[]>();
	return (value: unknown) => {
		const { json, numbers } = preview(value);
		tree.textContent = json;
		for (const name of series.keys()) if (!numbers.has(name)) series.delete(name);
		const plots = [];
		for (const [name, current] of numbers) {
			// One row per visible scalar, up to a dozen rows before scrolling the inspector.
			if (plots.length === 12) break;
			const history = series.get(name) ?? [];
			series.set(name, history);
			const row = node("div");
			const canvas = node("canvas");
			canvas.width = 160;
			canvas.height = 32;
			history.push(current);
			if (history.length > canvas.width) history.shift();
			const ctx = canvas.getContext("2d");
			if (ctx) {
				const min = Math.min(...history);
				const span = Math.max(...history) - min;
				ctx.strokeStyle = getComputedStyle(parent).getPropertyValue("--_accent");
				ctx.lineWidth = 2;
				history.forEach((v, i) => void ctx.lineTo(i, span ? 30 - (28 * (v - min)) / span : 16));
				ctx.stroke();
			}
			row.append(node("span", name), canvas, node("b", String(current)));
			plots.push(row);
		}
		charts.replaceChildren(...plots);
	};
}
