/**
 * Repeatable Bun microbenchmark for 10 MiB `transient_local` snapshot deduplication (`SnapshotDiff`).
 *
 * Usage:
 *   bun js/ros/scripts/bench.ts
 *   bun js/ros/scripts/bench.ts --compare origin/main --pairs 7
 */
import { execFileSync } from "node:child_process";
import { mkdtempSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join, resolve } from "node:path";
import { fileURLToPath } from "node:url";

const REPO = fileURLToPath(new URL("../../../", import.meta.url));
const TOPIC_REL = "js/ros/src/topic.ts";
const TOPIC_ABS = resolve(REPO, TOPIC_REL);
const PAYLOAD_BYTES = 10 * 1024 * 1024;

interface Metrics {
	single10MiBMs: number;
	multiWriter2x10MiBMs: number;
	misaligned10MiBMs: number;
}

function arg(flag: string): string | undefined {
	const index = process.argv.indexOf(flag);
	return index >= 0 ? process.argv[index + 1] : undefined;
}

function summary(values: number[]) {
	const sorted = [...values].sort((a, b) => a - b);
	const mid = Math.floor(sorted.length / 2);
	const median = sorted.length % 2 === 1 ? sorted[mid] : (sorted[mid - 1] + sorted[mid]) / 2;
	return { median, min: sorted[0], max: sorted[sorted.length - 1] };
}

function formatStats(values: number[], unit = "ms") {
	const { median, min, max } = summary(values);
	return `median=${median.toFixed(3)}${unit} range=[${min.toFixed(3)}, ${max.toFixed(3)}]${unit}`;
}

async function runWorker(modulePath: string): Promise<Metrics> {
	const { SnapshotDiff } = (await import(modulePath)) as typeof import("../src/topic.js");
	const a = new Uint8Array(PAYLOAD_BYTES);
	const b = new Uint8Array(PAYLOAD_BYTES);
	for (let i = 0; i < PAYLOAD_BYTES; i += 4096) {
		a[i] = (i * 31) & 0xff;
		b[i] = (i * 37 + 1) & 0xff;
	}
	// Identical payload bytes at a 1-byte misaligned offset.
	const unalignedBacking = new Uint8Array(PAYLOAD_BYTES + 3);
	unalignedBacking.set(a, 1);
	const misaligned = unalignedBacking.subarray(1, 1 + PAYLOAD_BYTES);

	// Warmup JIT
	for (let i = 0; i < 4; i++) {
		const d = new SnapshotDiff();
		d.push({ stamp: 1n, payload: a });
		d.finish();
		d.push({ stamp: 2n, payload: misaligned });
		d.finish();
	}

	const singleRuns = 5;
	let singleStart = performance.now();
	for (let i = 0; i < singleRuns; i++) {
		const diff = new SnapshotDiff();
		diff.push({ stamp: BigInt(i), payload: a });
		diff.finish();
	}
	const single10MiBMs = (performance.now() - singleStart) / singleRuns;

	// Two-writer retained group: group 1 = [a], group 2 = [a, b] (dedup a, yield b).
	const multiRuns = 3;
	const multiStart = performance.now();
	for (let i = 0; i < multiRuns; i++) {
		const diff = new SnapshotDiff();
		if (!diff.push({ stamp: 1n, payload: a })) throw new Error("expected fresh a");
		diff.finish();
		if (diff.push({ stamp: 2n, payload: a })) throw new Error("expected duplicate a");
		if (!diff.push({ stamp: 3n, payload: b })) throw new Error("expected fresh b");
		diff.finish();
	}
	const multiWriter2x10MiBMs = (performance.now() - multiStart) / multiRuns;

	singleStart = performance.now();
	for (let i = 0; i < singleRuns; i++) {
		const diff = new SnapshotDiff();
		diff.push({ stamp: BigInt(i), payload: misaligned });
		diff.finish();
	}
	const misaligned10MiBMs = (performance.now() - singleStart) / singleRuns;

	return { single10MiBMs, multiWriter2x10MiBMs, misaligned10MiBMs };
}

async function bundleTopic(outFile: string, gitRef?: string): Promise<void> {
	const override = gitRef
		? execFileSync("git", ["show", `${gitRef}:${TOPIC_REL}`], { cwd: REPO, encoding: "utf8" })
		: undefined;
	const built = await Bun.build({
		entrypoints: [TOPIC_ABS],
		target: "bun",
		plugins: override
			? [
					{
						name: "git-ref-override",
						setup(build) {
							build.onLoad({ filter: /js\/ros\/src\/topic\.ts$/ }, () => ({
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

function invokeWorker(modulePath: string): Metrics {
	const out = execFileSync(process.execPath, [fileURLToPath(import.meta.url), "--worker", modulePath], {
		cwd: REPO,
		encoding: "utf8",
	});
	return JSON.parse(out.trim()) as Metrics;
}

const workerPath = arg("--worker");
if (workerPath) {
	console.log(JSON.stringify(await runWorker(workerPath)));
	process.exit(0);
}

const compareRef = arg("--compare");
const pairs = Math.max(5, Number(arg("--pairs") ?? 7));
const scratch = mkdtempSync(join(tmpdir(), "moq-ros-bench-"));
try {
	const headBundle = join(scratch, "topic-head.mjs");
	await bundleTopic(headBundle);
	if (!compareRef) {
		const single: number[] = [];
		const multi: number[] = [];
		const misaligned: number[] = [];
		for (let i = 0; i < pairs; i++) {
			const m = invokeWorker(headBundle);
			single.push(m.single10MiBMs);
			multi.push(m.multiWriter2x10MiBMs);
			misaligned.push(m.misaligned10MiBMs);
		}
		console.log(`SnapshotDiff 10 MiB benchmark (${pairs} runs, Bun):`);
		console.log(`  single 10 MiB push:         ${formatStats(single)}`);
		console.log(`  2-writer [a] -> [a, b]:     ${formatStats(multi)}`);
		console.log(`  misaligned 10 MiB push:     ${formatStats(misaligned)}`);
	} else {
		const baseBundle = join(scratch, "topic-base.mjs");
		await bundleTopic(baseBundle, compareRef);
		const base = { single: [] as number[], multi: [] as number[], misaligned: [] as number[] };
		const head = { single: [] as number[], multi: [] as number[], misaligned: [] as number[] };
		// Alternate base/head across pairs to cancel drift.
		for (let i = 0; i < pairs; i++) {
			const firstBase = i % 2 === 0;
			const a = invokeWorker(firstBase ? baseBundle : headBundle);
			const b = invokeWorker(firstBase ? headBundle : baseBundle);
			const bm = firstBase ? a : b;
			const hm = firstBase ? b : a;
			base.single.push(bm.single10MiBMs);
			base.multi.push(bm.multiWriter2x10MiBMs);
			base.misaligned.push(bm.misaligned10MiBMs);
			head.single.push(hm.single10MiBMs);
			head.multi.push(hm.multiWriter2x10MiBMs);
			head.misaligned.push(hm.misaligned10MiBMs);
		}
		console.log(`SnapshotDiff 10 MiB benchmark (${pairs} alternating pairs vs ${compareRef}, Bun):`);
		for (const [label, bArr, hArr] of [
			["single 10 MiB push", base.single, head.single],
			["2-writer [a] -> [a, b]", base.multi, head.multi],
			["misaligned 10 MiB push", base.misaligned, head.misaligned],
		] as const) {
			const bMed = summary(bArr).median;
			const hMed = summary(hArr).median;
			console.log(`  ${label}:`);
			console.log(`    base (${compareRef}): ${formatStats(bArr)}`);
			console.log(`    head:               ${formatStats(hArr)}  (${(bMed / hMed).toFixed(2)}x)`);
		}
	}
} finally {
	rmSync(scratch, { recursive: true, force: true });
}
