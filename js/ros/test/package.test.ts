import { afterAll, beforeAll, expect, test } from "bun:test";
import { execFileSync } from "node:child_process";
import { mkdirSync, mkdtempSync, readFileSync, rmSync, symlinkSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { fileURLToPath } from "node:url";

const root = fileURLToPath(new URL("..", import.meta.url));
const temporary = mkdtempSync(join(tmpdir(), "moq-ros-"));
const installed = join(temporary, "node_modules/@moq/ros");
const run = (command: string, ...args: string[]) =>
	execFileSync(command, args, { cwd: temporary, encoding: "utf8", stdio: ["ignore", "pipe", "pipe"] });

afterAll(() => rmSync(temporary, { recursive: true, force: true }));

beforeAll(() => {
	execFileSync("bun", ["pm", "pack", "--ignore-scripts", "--quiet", "--destination", temporary], { cwd: root });
	mkdirSync(installed, { recursive: true });
	run("tar", "-xzf", "moq-ros-0.1.0.tgz", "--strip-components=1", "-C", installed);

	// Only what the package declares is there to import.
	const manifest = JSON.parse(readFileSync(join(installed, "package.json"), "utf8"));
	for (const name of Object.keys(manifest.dependencies)) {
		symlinkSync(join(root, "node_modules", name), join(temporary, "node_modules", name));
	}
	writeFileSync(join(temporary, "package.json"), '{"type":"module"}');
	writeFileSync(
		join(temporary, "use.ts"),
		`import { Origin } from "@moq/net";
import { Signal } from "@moq/signals";
import { Robot, type Catalog, type Teleop } from "@moq/ros";
const origin = new Signal<Origin.Table | undefined>(new Origin.Producer());
const robot = await Robot.connect({ connection: { origin } });
const teleop: Teleop = robot.teleop({ commandPath: ".ros/cmd/rank-5/alice", maxRank: 3 });
const catalog: Catalog | undefined = robot.catalog.peek();
console.log(teleop.commandPath, catalog);
await robot.close();
`,
	);
});

test("the npm tarball ships all four WASM modules and no tests", () => {
	const files = run("find", installed, "-type", "f");
	for (const crate of ["ros_schema", "ros_cdr", "ros_bridge", "ros_catalog"]) {
		expect(files).toContain(`/dist/core/${crate}/index.wasm`);
	}
	expect(files).not.toContain("/test/");
});

test("the npm tarball runs in Node and closes without keeping a timer alive", () => {
	const output = run(
		"node",
		"--input-type=module",
		"--eval",
		`
import assert from "node:assert/strict";
import "./use.ts";
assert(!process.getActiveResourcesInfo().includes("Timeout"), "Robot.close() left a timer running");
`,
	);
	expect(output.trim()).toBe(".ros/cmd/rank-3/alice undefined");
});

test("the npm tarball has no top-level await and recovers from a failed WASM load", () => {
	writeFileSync(
		join(temporary, "retry.mjs"),
		`
import assert from "node:assert/strict";
import { renameSync } from "node:fs";
import { createRequire } from "node:module";
import { Origin } from "@moq/net";
import { Signal } from "@moq/signals";
const wasm = "node_modules/@moq/ros/dist/core/ros_bridge/index.wasm";
const origin = new Signal(new Origin.Producer());
let sdk;
const connect = () => sdk.Robot.connect({ connection: { origin } });
renameSync(wasm, wasm + ".offline");
try {
	// Node's require(esm) throws ERR_REQUIRE_ASYNC_MODULE if any module in the graph uses top-level await.
	const syncSdk = createRequire(import.meta.url)("@moq/ros");
	assert.equal(typeof syncSdk.ready, "function");
	// Importing @moq/ros does not fetch or read any WASM file.
	sdk = await import("@moq/ros");
	assert.throws(() => sdk.operatorKey("alice"), /not loaded/);
	assert.throws(() => sdk.parseCatalog(new Uint8Array()), /not loaded/);
	assert.throws(() => sdk.parseLease(new Uint8Array()), /not loaded/);
	await assert.rejects(sdk.ready(), { code: "ENOENT" });
	await assert.rejects(connect(), { code: "ENOENT" });
} finally {
	renameSync(wasm + ".offline", wasm);
}
await sdk.ready();
assert.equal(sdk.operatorKey("alice"), 5803779529149266183n);
const robot = await connect();
await robot.close();
`,
	);
	run("node", "retry.mjs");
});

test("the npm declarations stand alone without the stripped internals", () => {
	writeFileSync(
		join(temporary, "tsconfig.json"),
		JSON.stringify({
			compilerOptions: {
				noEmit: true,
				strict: true,
				module: "nodenext",
				target: "es2024",
				lib: ["es2024", "esnext.disposable", "dom", "dom.iterable"],
				types: [],
			},
			files: ["use.ts"],
		}),
	);
	run("tsc", "-p", temporary);
	expect(readFileSync(join(installed, "dist/teleop.d.ts"), "utf8")).not.toContain("teleopStep");
});
