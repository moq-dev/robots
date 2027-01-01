import { afterAll, expect, test } from "bun:test";
import { execFileSync } from "node:child_process";
import { mkdirSync, mkdtempSync, readFileSync, rmSync, symlinkSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { fileURLToPath } from "node:url";

const root = fileURLToPath(new URL("..", import.meta.url));
const temporary = mkdtempSync(join(tmpdir(), "moq-ros-"));
afterAll(() => rmSync(temporary, { recursive: true, force: true }));

test("the npm tarball works in a project of its own", () => {
	const run = (command: string, ...args: string[]) =>
		execFileSync(command, args, { cwd: temporary, encoding: "utf8", stdio: ["ignore", "pipe", "pipe"] });
	execFileSync("bun", ["pm", "pack", "--ignore-scripts", "--quiet", "--destination", temporary], { cwd: root });
	const installed = join(temporary, "node_modules/@moq/ros");
	mkdirSync(installed, { recursive: true });
	run("tar", "-xzf", "moq-ros-0.1.0.tgz", "--strip-components=1", "-C", installed);
	const manifest = JSON.parse(readFileSync(join(installed, "package.json"), "utf8"));
	const files = run("find", installed, "-type", "f");
	for (const crate of ["ros_schema", "ros_cdr", "ros_bridge"]) {
		expect(files).toContain(`/dist/core/${crate}/index.wasm`);
	}
	expect(files).not.toContain("/test/");

	// Only what the package declares is there to import.
	for (const name of Object.keys(manifest.dependencies)) {
		symlinkSync(join(root, "node_modules", name), join(temporary, "node_modules", name));
	}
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
	expect(run("node", "use.ts").trim()).toBe(".ros/cmd/rank-3/alice undefined");
	// The declarations have to stand alone as well, without the internals they strip.
	writeFileSync(join(temporary, "package.json"), '{"type":"module"}');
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
