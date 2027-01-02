/**
 * Generate `dist/core/`, the WASM builds of the proven Rattle crates and the module that loads them.
 *
 * Needs `snek` from `nix develop`. The output is gitignored: it ships in the npm tarball and never in Git.
 */
import { execFileSync } from "node:child_process";
import { mkdirSync, readFileSync, renameSync, rmSync, writeFileSync } from "node:fs";
import { fileURLToPath } from "node:url";

const repo = fileURLToPath(new URL("../../../", import.meta.url));
const core = fileURLToPath(new URL("../dist/core/", import.meta.url));
// Build beside the target, then swap, so a concurrent reader never loads half a core.
const staging = fileURLToPath(new URL(`../dist/.core-${process.pid}/`, import.meta.url));
const crates = ["ros_schema", "ros_cdr", "ros_bridge", "ros_catalog"];

const snek = (...args: string[]) => execFileSync("snek", args, { cwd: repo, stdio: "inherit" });

rmSync(staging, { recursive: true, force: true });
mkdirSync(staging, { recursive: true });
try {
	for (const crate of crates) {
		snek("fetch", crate);
		snek("js", "--out", `${staging}${crate}`, crate);
	}

	const schema = JSON.parse(readFileSync(`${repo}schemas/ros-catalog.v1.schema.json`, "utf8"));
	const typeSchema = JSON.parse(readFileSync(`${repo}schemas/ros-type.v1.schema.json`, "utf8"));
	// Each asset has its own literal `new URL`, the form bundlers find and emit.
	const loaders = crates.map(
		(crate) => `export const ${crate} = async () =>
	(await import("./${crate}/index.mjs")).instantiate(
		await read(new URL("./${crate}/index.wasm", import.meta.url)),
		${JSON.stringify(readFileSync(`${staging}${crate}/index.json`, "utf8"))},
	);
`,
	);
	writeFileSync(
		`${staging}index.mjs`,
		`async function read(url) {
	if (url.protocol === "file:") {
		const fs = "node:fs/promises";
		return (await import(/* webpackIgnore: true */ /* @vite-ignore */ fs)).readFile(url);
	}
	const response = await fetch(url);
	if (!response.ok) throw new Error(\`\${url}: HTTP \${response.status}\`);
	return response.arrayBuffer();
}

${loaders.join("\n")}
export const catalogSchema = ${JSON.stringify(schema)};
export const typeSchema = ${JSON.stringify(typeSchema)};
`,
	);
	writeFileSync(
		`${staging}index.d.mts`,
		`${crates.map((crate) => `export declare const ${crate}: () => Promise<import("./${crate}/index.mjs").Api>;`).join("\n")}
/** \`schemas/ros-catalog.v1.schema.json\`, the same file the Rust bridge mirrors. */
export declare const catalogSchema: unknown;
/** \`schemas/ros-type.v1.schema.json\`, the same file the Rust bridge mirrors. */
export declare const typeSchema: unknown;
`,
	);

	rmSync(core, { recursive: true, force: true });
	renameSync(staging, core);
} finally {
	rmSync(staging, { recursive: true, force: true });
}
