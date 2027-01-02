/**
 * Repeatable Bun (and optional Chromium) microbenchmark for cockpit `preview()` and sparkline/`inspector()` tick cost.
 *
 * Usage:
 *   bun js/cockpit/scripts/bench.ts
 *   bun js/cockpit/scripts/bench.ts --compare origin/main --pairs 7
 *   RIG_CHROME=$(which chromium) bun js/cockpit/scripts/bench.ts --compare origin/main --pairs 7 --browser
 */
import { execFileSync } from "node:child_process";
import { mkdtempSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join, resolve } from "node:path";
import { fileURLToPath } from "node:url";

const REPO = fileURLToPath(new URL("../../../", import.meta.url));
const INSPECT_REL = "js/cockpit/src/inspect.ts";
const INSPECT_ABS = resolve(REPO, INSPECT_REL);

interface BunMetrics {
	previewOdomUs: number;
	previewScanUs: number;
	inspectorOdom60Ms: number;
	inspectorStatic60Ms: number;
	getComputedStyleCalls: number;
	getContextCalls: number;
	treeTextWrites: number;
}

interface BrowserMetrics {
	inspectorOdom60Ms: number;
	inspectorStatic60Ms: number;
	inspectorScan60Ms: number;
	getComputedStyleCalls: number;
	getContextCalls: number;
	treeTextWrites: number;
}

function arg(flag: string): string | undefined {
	const index = process.argv.indexOf(flag);
	return index >= 0 ? process.argv[index + 1] : undefined;
}

function hasFlag(flag: string): boolean {
	return process.argv.includes(flag);
}

function summary(values: number[]) {
	const sorted = [...values].sort((a, b) => a - b);
	const mid = Math.floor(sorted.length / 2);
	const median = sorted.length % 2 === 1 ? sorted[mid] : (sorted[mid - 1] + sorted[mid]) / 2;
	return { median, min: sorted[0], max: sorted[sorted.length - 1] };
}

function formatStats(values: number[], unit: string) {
	const { median, min, max } = summary(values);
	return `median=${median.toFixed(3)}${unit} range=[${min.toFixed(3)}, ${max.toFixed(3)}]${unit}`;
}

function makeOdom(tick: number) {
	return {
		header: { stamp: { sec: 100, nanosec: tick * 16666 }, frame_id: "odom" },
		child_frame_id: "base_link",
		pose: {
			pose: {
				position: { x: Math.sin(tick * 0.1), y: Math.cos(tick * 0.1), z: 0.0 },
				orientation: { x: 0.01 * tick, y: -0.01 * tick, z: Math.SQRT1_2, w: Math.SQRT1_2 },
			},
			covariance: Array.from({ length: 36 }, (_, i) => i * 0.01),
		},
		twist: {
			twist: {
				linear: { x: 0.5 + 0.1 * Math.sin(tick), y: 0, z: 0 },
				angular: { x: 0, y: 0, z: 0.1 * Math.cos(tick) },
			},
			covariance: Array.from({ length: 36 }, (_, i) => i * 0.01),
		},
	};
}

function makeScan(tick: number) {
	return {
		header: { stamp: { sec: 100, nanosec: tick * 16666 }, frame_id: "laser" },
		angle_min: -3.14,
		angle_max: 3.14,
		ranges: Array.from({ length: 1080 }, (_, i) => 1.5 + Math.sin((i + tick) * 0.01)),
	};
}

/** Minimal DOM/Canvas stub for headless Bun measurement of `inspector()` JS/allocation/DOM-call cost. */
function installStubDom() {
	let getComputedStyleCalls = 0;
	let getContextCalls = 0;
	let treeTextWrites = 0;

	class StubElement {
		tagName: string;
		className = "";
		width = 0;
		height = 0;
		isConnected = true;
		parentNode: StubElement | null = null;
		childNodes: StubElement[] = [];
		#text = "";
		#ctx: Record<string, unknown> | undefined;

		constructor(tag: string) {
			this.tagName = tag.toUpperCase();
		}

		get textContent() {
			return this.#text;
		}
		set textContent(value: string) {
			if (this.tagName === "PRE") treeTextWrites++;
			this.#text = String(value ?? "");
		}
		get firstElementChild(): StubElement | null {
			return this.childNodes[0] ?? null;
		}
		get nextElementSibling(): StubElement | null {
			if (!this.parentNode) return null;
			const siblings = this.parentNode.childNodes;
			const i = siblings.indexOf(this);
			return i >= 0 ? (siblings[i + 1] ?? null) : null;
		}
		get children() {
			const list = this.childNodes;
			return {
				item(index: number) {
					return list[index] ?? null;
				},
			};
		}
		append(...nodes: StubElement[]) {
			for (const child of nodes) {
				child.remove();
				child.parentNode = this;
				this.childNodes.push(child);
			}
		}
		replaceChildren(...nodes: StubElement[]) {
			for (const child of this.childNodes) child.parentNode = null;
			this.childNodes = [];
			this.append(...nodes);
		}
		insertBefore(node: StubElement, ref: StubElement | null) {
			node.remove();
			node.parentNode = this;
			if (!ref) {
				this.childNodes.push(node);
				return node;
			}
			const idx = this.childNodes.indexOf(ref);
			if (idx < 0) this.childNodes.push(node);
			else this.childNodes.splice(idx, 0, node);
			return node;
		}
		remove() {
			if (!this.parentNode) return;
			const siblings = this.parentNode.childNodes;
			const idx = siblings.indexOf(this);
			if (idx >= 0) siblings.splice(idx, 1);
			this.parentNode = null;
		}
		getContext(kind: string) {
			if (kind !== "2d") return null;
			getContextCalls++;
			this.#ctx ??= {
				strokeStyle: "",
				lineWidth: 1,
				clearRect() {},
				beginPath() {},
				moveTo() {},
				lineTo() {},
				stroke() {},
			};
			return this.#ctx;
		}
	}

	const g = globalThis as Record<string, unknown>;
	g.document = {
		createElement(tag: string) {
			return new StubElement(tag);
		},
	};
	g.getComputedStyle = () => {
		getComputedStyleCalls++;
		return {
			getPropertyValue() {
				return "#4ade80";
			},
		};
	};

	return {
		createParent: () => new StubElement("div") as unknown as HTMLElement,
		resetCounters: () => {
			getComputedStyleCalls = 0;
			getContextCalls = 0;
			treeTextWrites = 0;
		},
		counters: () => ({ getComputedStyleCalls, getContextCalls, treeTextWrites }),
	};
}

async function runBunWorker(modulePath: string): Promise<BunMetrics> {
	const dom = installStubDom();
	const { preview, inspector } = (await import(modulePath)) as typeof import("../src/inspect.js");
	const odomSamples = Array.from({ length: 60 }, (_, i) => makeOdom(i));
	const scanSamples = Array.from({ length: 60 }, (_, i) => makeScan(i));
	const staticOdom = odomSamples[0];

	// Warmup preview
	for (let i = 0; i < 60; i++) {
		preview(odomSamples[i]);
		preview(scanSamples[i]);
	}
	const previewOdomStart = performance.now();
	for (let r = 0; r < 10; r++) for (let i = 0; i < 60; i++) preview(odomSamples[i]);
	const previewOdomUs = ((performance.now() - previewOdomStart) * 1000) / 600;

	const previewScanStart = performance.now();
	for (let r = 0; r < 5; r++) for (let i = 0; i < 60; i++) preview(scanSamples[i]);
	const previewScanUs = ((performance.now() - previewScanStart) * 1000) / 300;

	// Warmup inspector past 160-point sparkline history
	const draw = inspector(dom.createParent());
	for (let i = 0; i < 200; i++) draw(odomSamples[i % 60]);

	dom.resetCounters();
	const odomStart = performance.now();
	for (let i = 0; i < 60; i++) draw(odomSamples[i]);
	const inspectorOdom60Ms = performance.now() - odomStart;
	const { getComputedStyleCalls, getContextCalls } = dom.counters();

	draw(staticOdom);
	dom.resetCounters();
	const staticStart = performance.now();
	for (let i = 0; i < 60; i++) draw(staticOdom);
	const inspectorStatic60Ms = performance.now() - staticStart;
	const { treeTextWrites } = dom.counters();

	return {
		previewOdomUs,
		previewScanUs,
		inspectorOdom60Ms,
		inspectorStatic60Ms,
		getComputedStyleCalls,
		getContextCalls,
		treeTextWrites,
	};
}

async function bundleInspect(outFile: string, target: "bun" | "browser", gitRef?: string): Promise<void> {
	const override = gitRef
		? execFileSync("git", ["show", `${gitRef}:${INSPECT_REL}`], { cwd: REPO, encoding: "utf8" })
		: undefined;
	const built = await Bun.build({
		entrypoints: [INSPECT_ABS],
		target,
		plugins: override
			? [
					{
						name: "git-ref-override",
						setup(build) {
							build.onLoad({ filter: /js\/cockpit\/src\/inspect\.ts$/ }, () => ({
								contents: override,
								loader: "ts",
							}));
						},
					},
				]
			: [],
	});
	if (!built.success) {
		throw new Error(`Bun.build failed: ${built.logs.map((l) => l.message).join("\n")}`);
	}
	writeFileSync(outFile, await built.outputs[0].text());
}

function invokeBunWorker(modulePath: string): BunMetrics {
	const out = execFileSync(process.execPath, [fileURLToPath(import.meta.url), "--worker", modulePath], {
		cwd: REPO,
		encoding: "utf8",
	});
	return JSON.parse(out.trim()) as BunMetrics;
}

async function runBrowserBenchmark(headBundlePath: string, baseBundlePath: string | undefined, pairs: number) {
	const { chromium } = await import("playwright-core");
	const { style } = await import("../src/style.js");
	const headUrl = `data:text/javascript;base64,${Buffer.from(await Bun.file(headBundlePath).arrayBuffer()).toString("base64")}`;
	const baseUrl = baseBundlePath
		? `data:text/javascript;base64,${Buffer.from(await Bun.file(baseBundlePath).arrayBuffer()).toString("base64")}`
		: undefined;

	const browser = await chromium.launch({ executablePath: process.env.RIG_CHROME });
	try {
		async function measureOnce(url: string): Promise<BrowserMetrics> {
			const page = await browser.newPage();
			try {
				return await page.evaluate(
					async ({ url, style }) => {
						const { inspector } = await import(url);
						let getComputedStyleCalls = 0;
						let getContextCalls = 0;
						let treeTextWrites = 0;
						const origGcs = window.getComputedStyle.bind(window);
						window.getComputedStyle = ((...args: Parameters<typeof getComputedStyle>) => {
							getComputedStyleCalls++;
							return origGcs(...args);
						}) as typeof getComputedStyle;
						const origGetContext = HTMLCanvasElement.prototype.getContext;
						HTMLCanvasElement.prototype.getContext = function (this: HTMLCanvasElement, ...args: unknown[]) {
							if (args[0] === "2d") getContextCalls++;
							return (origGetContext as (...a: unknown[]) => unknown).apply(this, args);
						} as typeof HTMLCanvasElement.prototype.getContext;

						const host = document.createElement("div");
						document.body.append(host);
						const shadow = host.attachShadow({ mode: "open" });
						const st = document.createElement("style");
						st.textContent = style;
						const article = document.createElement("article");
						const main = document.createElement("main");
						const grid = document.createElement("div");
						grid.className = "grid";
						for (let i = 0; i < 6; i++) {
							const fig = document.createElement("figure");
							fig.append(document.createElement("figcaption"), document.createElement("canvas"));
							grid.append(fig);
						}
						const aside = document.createElement("aside");
						const topics = document.createElement("div");
						topics.className = "topics";
						for (let i = 0; i < 60; i++) {
							const b = document.createElement("button");
							b.textContent = `/robot/topic_${i}`;
							topics.append(b);
						}
						const output = document.createElement("div");
						aside.append(topics, output);
						main.append(grid, aside);
						article.append(main);
						shadow.append(st, article);

						const draw = inspector(output);
						const pre = output.querySelector("pre");
						if (pre) {
							const desc = Object.getOwnPropertyDescriptor(Node.prototype, "textContent");
							if (desc?.set && desc.get) {
								Object.defineProperty(pre, "textContent", {
									get() {
										return desc.get?.call(this);
									},
									set(v) {
										treeTextWrites++;
										desc.set?.call(this, v);
									},
								});
							}
						}

						const odoms = Array.from({ length: 60 }, (_, tick) => ({
							header: { stamp: { sec: 100, nanosec: tick * 16666 }, frame_id: "odom" },
							child_frame_id: "base_link",
							pose: {
								pose: {
									position: { x: Math.sin(tick * 0.1), y: Math.cos(tick * 0.1), z: 0.0 },
									orientation: { x: 0.01 * tick, y: -0.01 * tick, z: Math.SQRT1_2, w: Math.SQRT1_2 },
								},
								covariance: Array.from({ length: 36 }, (_, i) => i * 0.01),
							},
							twist: {
								twist: {
									linear: { x: 0.5 + 0.1 * Math.sin(tick), y: 0, z: 0 },
									angular: { x: 0, y: 0, z: 0.1 * Math.cos(tick) },
								},
								covariance: Array.from({ length: 36 }, (_, i) => i * 0.01),
							},
						}));
						const scans = Array.from({ length: 60 }, (_, tick) => ({
							header: { stamp: { sec: 100, nanosec: tick * 16666 }, frame_id: "laser" },
							angle_min: -3.14,
							angle_max: 3.14,
							ranges: Array.from({ length: 1080 }, (_, i) => 1.5 + Math.sin((i + tick) * 0.01)),
						}));

						for (let i = 0; i < 200; i++) draw(odoms[i % 60]);
						getComputedStyleCalls = 0;
						getContextCalls = 0;
						const t0 = performance.now();
						for (let i = 0; i < 60; i++) draw(odoms[i]);
						const inspectorOdom60Ms = performance.now() - t0;
						const gcsCount = getComputedStyleCalls;
						const ctxCount = getContextCalls;

						draw(odoms[0]);
						treeTextWrites = 0;
						const t1 = performance.now();
						for (let i = 0; i < 60; i++) draw(odoms[0]);
						const inspectorStatic60Ms = performance.now() - t1;
						const staticWrites = treeTextWrites;

						for (let i = 0; i < 200; i++) draw(scans[i % 60]);
						const t2 = performance.now();
						for (let i = 0; i < 60; i++) draw(scans[i]);
						const inspectorScan60Ms = performance.now() - t2;

						return {
							inspectorOdom60Ms,
							inspectorStatic60Ms,
							inspectorScan60Ms,
							getComputedStyleCalls: gcsCount,
							getContextCalls: ctxCount,
							treeTextWrites: staticWrites,
						};
					},
					{ url, style },
				);
			} finally {
				await page.close();
			}
		}

		if (!baseUrl) {
			const runs: BrowserMetrics[] = [];
			for (let i = 0; i < pairs; i++) runs.push(await measureOnce(headUrl));
			console.log(`Cockpit inspector Chromium benchmark (${pairs} runs):`);
			console.log(
				`  odom 60 frames:   ${formatStats(
					runs.map((r) => r.inspectorOdom60Ms),
					"ms",
				)}`,
			);
			console.log(
				`  static 60 frames: ${formatStats(
					runs.map((r) => r.inspectorStatic60Ms),
					"ms",
				)}`,
			);
			console.log(
				`  scan 60 frames:   ${formatStats(
					runs.map((r) => r.inspectorScan60Ms),
					"ms",
				)}`,
			);
			console.log(
				`  counters/60f:     getComputedStyle=${runs[0].getComputedStyleCalls}, getContext=${runs[0].getContextCalls}, static tree writes=${runs[0].treeTextWrites}`,
			);
			return;
		}
		const baseRuns: BrowserMetrics[] = [];
		const headRuns: BrowserMetrics[] = [];
		for (let i = 0; i < pairs; i++) {
			const firstBase = i % 2 === 0;
			const a = await measureOnce(firstBase ? baseUrl : headUrl);
			const b = await measureOnce(firstBase ? headUrl : baseUrl);
			baseRuns.push(firstBase ? a : b);
			headRuns.push(firstBase ? b : a);
		}
		console.log(`Cockpit inspector Chromium benchmark (${pairs} alternating pairs vs ${compareRef}):`);
		for (const [label, key] of [
			["odom 60 frames", "inspectorOdom60Ms"],
			["static 60 frames", "inspectorStatic60Ms"],
			["scan 60 frames", "inspectorScan60Ms"],
		] as const) {
			const bVals = baseRuns.map((r) => r[key]);
			const hVals = headRuns.map((r) => r[key]);
			const speedup = summary(bVals).median / summary(hVals).median;
			console.log(`  ${label}:`);
			console.log(`    base (${compareRef}): ${formatStats(bVals, "ms")}`);
			console.log(`    head:               ${formatStats(hVals, "ms")}  (${speedup.toFixed(2)}x)`);
		}
		console.log(
			`  counters/60f base: getComputedStyle=${baseRuns[0].getComputedStyleCalls}, getContext=${baseRuns[0].getContextCalls}, static tree writes=${baseRuns[0].treeTextWrites}`,
		);
		console.log(
			`  counters/60f head: getComputedStyle=${headRuns[0].getComputedStyleCalls}, getContext=${headRuns[0].getContextCalls}, static tree writes=${headRuns[0].treeTextWrites}`,
		);
	} finally {
		await browser.close();
	}
}

const workerPath = arg("--worker");
if (workerPath) {
	console.log(JSON.stringify(await runBunWorker(workerPath)));
	process.exit(0);
}

const compareRef = arg("--compare");
const pairs = Math.max(5, Number(arg("--pairs") ?? 7));
const scratch = mkdtempSync(join(tmpdir(), "moq-cockpit-bench-"));
try {
	const headBun = join(scratch, "inspect-head.mjs");
	await bundleInspect(headBun, "bun");
	if (!compareRef) {
		const runs: BunMetrics[] = [];
		for (let i = 0; i < pairs; i++) runs.push(invokeBunWorker(headBun));
		console.log(`Cockpit preview/inspector Bun benchmark (${pairs} runs):`);
		console.log(
			`  preview(odom):      ${formatStats(
				runs.map((r) => r.previewOdomUs),
				"us",
			)}`,
		);
		console.log(
			`  preview(scan):      ${formatStats(
				runs.map((r) => r.previewScanUs),
				"us",
			)}`,
		);
		console.log(
			`  inspector odom 60f: ${formatStats(
				runs.map((r) => r.inspectorOdom60Ms),
				"ms",
			)}`,
		);
		console.log(
			`  inspector stat 60f: ${formatStats(
				runs.map((r) => r.inspectorStatic60Ms),
				"ms",
			)}`,
		);
		console.log(
			`  counters/60f:       getComputedStyle=${runs[0].getComputedStyleCalls}, getContext=${runs[0].getContextCalls}, static tree writes=${runs[0].treeTextWrites}`,
		);
	} else {
		const baseBun = join(scratch, "inspect-base.mjs");
		await bundleInspect(baseBun, "bun", compareRef);
		const baseRuns: BunMetrics[] = [];
		const headRuns: BunMetrics[] = [];
		for (let i = 0; i < pairs; i++) {
			const firstBase = i % 2 === 0;
			const a = invokeBunWorker(firstBase ? baseBun : headBun);
			const b = invokeBunWorker(firstBase ? headBun : baseBun);
			baseRuns.push(firstBase ? a : b);
			headRuns.push(firstBase ? b : a);
		}
		console.log(`Cockpit preview/inspector Bun benchmark (${pairs} alternating pairs vs ${compareRef}):`);
		for (const [label, key, unit] of [
			["preview(odom)", "previewOdomUs", "us"],
			["preview(scan)", "previewScanUs", "us"],
			["inspector odom 60f", "inspectorOdom60Ms", "ms"],
			["inspector static 60f", "inspectorStatic60Ms", "ms"],
		] as const) {
			const bVals = baseRuns.map((r) => r[key]);
			const hVals = headRuns.map((r) => r[key]);
			const speedup = summary(bVals).median / summary(hVals).median;
			console.log(`  ${label}:`);
			console.log(`    base (${compareRef}): ${formatStats(bVals, unit)}`);
			console.log(`    head:               ${formatStats(hVals, unit)}  (${speedup.toFixed(2)}x)`);
		}
		console.log(
			`  counters/60f base: getComputedStyle=${baseRuns[0].getComputedStyleCalls}, getContext=${baseRuns[0].getContextCalls}, static tree writes=${baseRuns[0].treeTextWrites}`,
		);
		console.log(
			`  counters/60f head: getComputedStyle=${headRuns[0].getComputedStyleCalls}, getContext=${headRuns[0].getContextCalls}, static tree writes=${headRuns[0].treeTextWrites}`,
		);
	}

	if (hasFlag("--browser")) {
		const headBrowser = join(scratch, "inspect-head-browser.mjs");
		await bundleInspect(headBrowser, "browser");
		let baseBrowser: string | undefined;
		if (compareRef) {
			baseBrowser = join(scratch, "inspect-base-browser.mjs");
			await bundleInspect(baseBrowser, "browser", compareRef);
		}
		await runBrowserBenchmark(headBrowser, baseBrowser, pairs);
	}
} finally {
	rmSync(scratch, { recursive: true, force: true });
}
