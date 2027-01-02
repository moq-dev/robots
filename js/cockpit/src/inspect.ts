import { node } from "./dom.js";

// One ROS message's field budget, even after expanding nested objects and arrays
// (ros_schema/src/ast.rt MAX_FIELDS, MAX_TEXT_BYTES). Never enumerate a whole point cloud.
export const FIELD_LIMIT = 512;
export const DEPTH_LIMIT = 64; // ros_cdr/src/wire.rt MAX_NESTING
const TEXT_LIMIT = 4096;
const CHART_LIMIT = 12;
const CHART_WIDTH = 160;
const CHART_HEIGHT = 32;
const ACCENT_REFRESH_MS = 1000;

function collectPreview(value: unknown, maxNumbers: number) {
	let remaining = FIELD_LIMIT;
	const numbers = new Map<string, number>();
	function visit(item: unknown, path: string, depth: number): unknown {
		if (typeof item === "number") {
			if (numbers.size < maxNumbers) numbers.set(path, item);
			return item;
		}
		if (typeof item === "string") return item.length > TEXT_LIMIT ? `${item.slice(0, TEXT_LIMIT)}…` : item;
		if (!item || typeof item !== "object") return item;
		if (depth >= DEPTH_LIMIT) return "…";
		if (item instanceof Uint8Array || item instanceof Int8Array) {
			return { bytes: item.length, data: Array.from(item.subarray(0, Math.min(remaining, 16))) };
		}
		if (Array.isArray(item)) {
			const result: unknown[] = [];
			for (let i = 0; i < item.length; i++) {
				if (remaining-- <= 0) {
					result.push("…");
					break;
				}
				const nextPath = numbers.size < maxNumbers ? (path ? `${path}.${i}` : `${i}`) : "";
				result.push(visit(item[i], nextPath, depth + 1));
			}
			return result;
		}
		const result: Record<string, unknown> = Object.create(null);
		const record = item as Record<string, unknown>;
		for (const key in record) {
			if (!Object.hasOwn(record, key)) continue;
			if (remaining-- <= 0) {
				result["…"] = "More fields";
				break;
			}
			const nextPath = numbers.size < maxNumbers ? (path ? `${path}.${key}` : key) : "";
			result[key] = visit(record[key], nextPath, depth + 1);
		}
		return result;
	}
	return { json: JSON.stringify(visit(value, "", 0), null, 2), numbers };
}

export function preview(value: unknown) {
	return collectPreview(value, FIELD_LIMIT);
}

interface Chart {
	row: HTMLElement;
	label: HTMLElement;
	ctx: CanvasRenderingContext2D | null;
	history: Float64Array;
	write: number;
	count: number;
	lastLabel: string;
}

export function inspector(parent: HTMLElement, now: () => number = () => performance.now()) {
	const readAccent = () => getComputedStyle(parent).getPropertyValue("--_accent").trim();
	// Read before mutating parent so mount never forces a read-after-write layout flush.
	let accent = readAccent();
	let accentAt = now();
	let connected = parent.isConnected;
	const tree = node("pre");
	const charts = node("div", undefined, "charts");
	parent.replaceChildren(tree, charts);
	let lastJson = "";
	function plot(name: string): Chart {
		const row = node("div");
		const canvas = node("canvas");
		canvas.width = CHART_WIDTH;
		canvas.height = CHART_HEIGHT;
		const ctx = canvas.getContext("2d");
		const label = node("b");
		row.append(node("span", name), canvas, label);
		return {
			row,
			label,
			ctx,
			history: new Float64Array(CHART_WIDTH),
			write: 0,
			count: 0,
			lastLabel: "",
		};
	}
	const series = new Map<string, Chart>();
	return (value: unknown) => {
		const currentNow = now();
		const isConnected = parent.isConnected;
		// Refresh once a second (and on first connect) before any DOM writes so ancestor
		// theme changes reach sparklines without forcing a synchronous layout flush.
		if ((isConnected && !connected) || currentNow - accentAt >= ACCENT_REFRESH_MS) {
			accent = readAccent();
			accentAt = currentNow;
		}
		connected = isConnected;

		// One row per visible scalar, up to a dozen rows before scrolling the inspector.
		const { json, numbers } = collectPreview(value, CHART_LIMIT);
		const text = json ?? "";
		if (text !== lastJson) {
			tree.textContent = text;
			lastJson = text;
		}
		for (const [name, { row }] of series) {
			if (numbers.has(name)) continue;
			row.remove();
			series.delete(name);
		}
		let cursor = charts.firstElementChild;
		for (const [name, current] of numbers) {
			let chart = series.get(name);
			if (!chart) {
				chart = plot(name);
				series.set(name, chart);
			}
			if (cursor !== chart.row) charts.insertBefore(chart.row, cursor);
			cursor = chart.row.nextElementSibling;
			const labelText = String(current);
			if (labelText !== chart.lastLabel) {
				chart.label.textContent = labelText;
				chart.lastLabel = labelText;
			}
			const { history, ctx } = chart;
			history[chart.write] = current;
			chart.write = chart.write + 1 < CHART_WIDTH ? chart.write + 1 : 0;
			if (chart.count < CHART_WIDTH) chart.count++;
			if (ctx) {
				const count = chart.count;
				const start = count === CHART_WIDTH ? chart.write : 0;
				const firstEnd = Math.min(count, CHART_WIDTH);
				let min = Number.POSITIVE_INFINITY;
				let max = Number.NEGATIVE_INFINITY;
				for (let i = start; i < firstEnd; i++) {
					const v = history[i];
					if (v < min) min = v;
					if (v > max) max = v;
				}
				for (let i = 0; i < start; i++) {
					const v = history[i];
					if (v < min) min = v;
					if (v > max) max = v;
				}
				const span = max - min;
				const scale = Number.isFinite(span) && span > 0 ? 28 / span : 0;
				ctx.clearRect(0, 0, CHART_WIDTH, CHART_HEIGHT);
				ctx.beginPath();
				ctx.strokeStyle = accent;
				ctx.lineWidth = 2;
				if (scale) {
					let x = 0;
					for (let i = start; i < firstEnd; i++) ctx.lineTo(x++, 30 - scale * (history[i] - min));
					for (let i = 0; i < start; i++) ctx.lineTo(x++, 30 - scale * (history[i] - min));
				} else {
					ctx.moveTo(0, 16);
					ctx.lineTo(count - 1, 16);
				}
				ctx.stroke();
			}
		}
	};
}
