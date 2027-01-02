// Run from the repository root after exporting fixtures with the Rust bench.
import { readFileSync } from "node:fs";
import { Manual } from "@moq/clock/test";
import { type ByteMode, Core } from "../src/core.js";
import { Robot } from "../src/index.js";
import { connection, FakeRobot } from "../test/fake.js";

const core = await Core.load();
function measure(name: string, run: () => unknown) {
	// Warm the WASM functions before timing and amortize clock reads for small frames.
	run();
	let calls = 1;
	for (;;) {
		const start = Bun.nanoseconds();
		for (let i = 0; i < calls; i++) run();
		const ns = Bun.nanoseconds() - start;
		if (ns >= 10_000_000) {
			console.log(JSON.stringify({ name, ns: ns / calls, calls }));
			return;
		}
		calls *= 2;
	}
}

for (const line of readFileSync(".tmp/frames.jsonl", "utf8").trim().split("\n")) {
	const { name, definition, references, file, mode } = JSON.parse(line) as {
		name: string;
		definition: string;
		references: string;
		file: string;
		mode: ByteMode;
	};
	const schema = core.compile(name, definition, references);
	const frame = readFileSync(`.tmp/frames/${file}`);
	const json = core.decode(schema, frame, mode);
	measure(`decode/${file}`, () => core.decode(schema, frame, mode));
	if (file.endsWith("-cdr1")) {
		measure(`encode/${file}`, () =>
			mode === "metadata" ? core.encodeWithBlobs(schema, json, frame) : core.encode(schema, json, mode),
		);
	}
}

const clock = new Manual();
const installed = clock.install();
const { origin, table } = connection();
const commandPath = ".ros/cmd/rank-5/alice";
const fake = new FakeRobot(core, table, { commands: [commandPath] });
const robot = await Robot.connect({ connection: { origin } });
try {
	const teleop = robot.teleop({ commandPath });
	await clock.drive(teleop.claim());
	const twist = { linear: { x: 0.5, y: 0, z: 0 }, angular: { x: 0, y: 0, z: -0.125 } };
	measure("Teleop.send", () => teleop.send(twist));
} finally {
	await clock.drive(robot.close());
	await clock.drive(fake.stop());
	installed.close();
}
