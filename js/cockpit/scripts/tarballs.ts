/**
 * Use the packed `@moq/ros` and `@moq/ros-cockpit` the way their users do: installed by npm into a project of its own,
 * type-checked, imported by Node, and bundled by Vite for Chromium.
 *
 *     bun js/cockpit/scripts/tarballs.ts <folder of both .tgz>
 *
 * `release/npm.sh` runs it on what a release publishes. `RIG_CHROME` is the browser.
 */
import { execFileSync } from "node:child_process";
import { mkdtempSync, readdirSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join, resolve } from "node:path";
import { chromium } from "playwright-core";
import { build } from "vite";

const folder = process.argv[2];
if (!folder) throw new Error("usage: tarballs.ts <folder>");
const tarballs = readdirSync(folder).filter((file) => file.endsWith(".tgz"));
const { version } = await Bun.file(new URL("../package.json", import.meta.url)).json();
const cockpit = `moq-ros-cockpit-${version}.tgz`;
expect("tarballs", tarballs.sort().join(" "), [`moq-ros-${version}.tgz`, cockpit].sort().join(" "));
const files = execFileSync("tar", ["-tzf", resolve(folder, cockpit)], { encoding: "utf8" });
for (const file of files.split("\n")) {
	if (/\.wasm$|\.html$|\/(page|assets)([./]|$)/.test(file)) throw new Error(`unexpected cockpit bundle file ${file}`);
}

// Loads the WASM, and has every crate of it run: a robot's paths, ranks, and catalog are all parsed there.
const use = `import { Origin } from "@moq/net";
import { Signal } from "@moq/signals";
import { type Catalog, Robot, type Teleop } from "@moq/ros";

export async function use(): Promise<string> {
	const origin = new Signal<Origin.Table | undefined>(new Origin.Producer());
	const robot = await Robot.connect({ connection: { origin } });
	const teleop: Teleop = robot.teleop({ commandPath: ".ros/cmd/rank-5/alice", maxRank: 3 });
	const catalog: Catalog | undefined = robot.catalog.peek();
	await robot.close();
	return \`\${teleop.commandPath} \${catalog}\`;
}
`;
const node = `import { Cockpit, type View } from "@moq/ros-cockpit/embed";
import { use } from "./use.ts";

const cockpit = new Cockpit({ url: "https://relay.example.com/bot" });
const view: Promise<View | undefined> = cockpit.play();
await cockpit.close();
console.log(await use(), await view);
`;
const browser = `import "@moq/ros-cockpit/element";
import { use } from "./use.ts";

const element = document.createElement("moq-ros");
element.paused = true;
document.body.append(element);
document.title = \`\${await use()} \${customElements.get("moq-ros") === element.constructor} \${!!element.shadowRoot}\`;
`;
const robot = ".ros/cmd/rank-3/alice undefined";

function expect(what: string, found: string, expected: string) {
	if (found !== expected) throw new Error(`${what}: expected ${expected}, found ${found}`);
}

const project = mkdtempSync(join(tmpdir(), "moq-ros-tarballs-"));
try {
	const write = (name: string, text: string) => writeFileSync(join(project, name), text);
	const run = (command: string, ...args: string[]) =>
		execFileSync(command, args, { cwd: project, encoding: "utf8", stdio: ["ignore", "pipe", "inherit"] });
	write("package.json", '{ "private": true, "type": "module" }');
	run("npm", "install", "--ignore-scripts", "--no-audit", "--no-fund", ...tarballs.map((it) => resolve(folder, it)));
	const manifest = (name: string) =>
		JSON.parse(readFileSync(join(project, "node_modules/@moq", name, "package.json"), "utf8"));
	// An older release of the SDK would satisfy every check below.
	expect("the cockpit's @moq/ros", manifest("ros-cockpit").dependencies["@moq/ros"], `^${manifest("ros").version}`);

	write("use.ts", use);
	write("node.ts", node);
	write("browser.ts", browser);
	write("index.html", '<!doctype html><body><script type="module" src="./browser.ts"></script></body>');
	write(
		"tsconfig.json",
		JSON.stringify({
			compilerOptions: {
				noEmit: true,
				strict: true,
				module: "nodenext",
				target: "es2024",
				lib: ["es2024", "esnext.disposable", "dom", "dom.iterable"],
				allowImportingTsExtensions: true,
				types: [],
			},
			files: ["node.ts", "browser.ts"],
		}),
	);
	run("tsc", "-p", project);
	expect("Node", run("node", "node.ts").trim(), `${robot} undefined`);

	await build({ root: project, configFile: false, logLevel: "warn", build: { target: "esnext" } });
	console.log(`${tarballs.join(" and ")} work in Node, TypeScript, and Vite`);
	if (process.platform === "linux" || process.env.RIG_CHROME) {
		using server = Bun.serve({
			hostname: "127.0.0.1",
			port: 0,
			fetch(request) {
				const { pathname } = new URL(request.url);
				if (pathname === "/favicon.ico") return new Response(null, { status: 404 });
				return new Response(Bun.file(join(project, "dist", pathname === "/" ? "index.html" : pathname)));
			},
		});
		const chrome = await chromium.launch({ executablePath: process.env.RIG_CHROME });
		try {
			const page = await chrome.newPage();
			const errors: string[] = [];
			page.on("pageerror", (error) => errors.push(error.message));
			await page.goto(server.url.href);
			// A page that throws sets no title.
			await page.waitForFunction(() => document.title !== "", undefined, { timeout: 15_000 }).catch(() => {});
			expect("Chromium", [await page.title(), ...errors].join("\n"), `${robot} true true`);
		} finally {
			await chrome.close();
		}
		console.log("Chromium passed");
	}
} finally {
	rmSync(project, { recursive: true, force: true });
}
