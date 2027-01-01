import { expect, test } from "bun:test";
import { Connection } from "@moq/net";
import { Cockpit, type View } from "@moq/ros-cockpit/embed";
import fc from "fast-check";
import { chromium } from "playwright-core";
import { motion } from "../src/drive.js";
import { FIELD_LIMIT, preview } from "../src/inspect.js";
import { SILENCE, Timeline } from "../src/timeline.js";

const idle = { progress: () => 0, hold: () => {}, seek: () => {} };

test("latest play wins, pause and close never configure or close the borrowed connection", async () => {
	const connection = new Connection({ url: new URL("https://example.invalid/"), enabled: false });
	const cockpit = new Cockpit({ connection, prefix: "bot", commandPath: "bot/.ros/cmd/alice" });
	try {
		const first = cockpit.play();
		const last = cockpit.play(0n);
		expect(await first).toBeUndefined();
		const replay = await last;
		expect(replay?.connection).toBe(connection);
		expect(replay?.fromTime).toBe(0n);
		expect(() => replay?.control()).toThrow(/read-only/);
		await cockpit.pause();
		expect(replay?.signal.aborted).toBe(true);
		expect(() => replay?.robot.subscribe("/chatter")).toThrow(/closed/);
		const live = await cockpit.play();
		expect(live?.robot.operatorId).toBe("alice");
		expect(live?.control().commandPath).toBe("bot/.ros/cmd/alice");
		await cockpit.pause();
		expect((await cockpit.play())?.robot.operatorId).toBe("alice");
		await Promise.all([cockpit.close(), cockpit.close()]);
		expect(live?.signal.aborted).toBe(true);
		expect(connection.enabled.peek()).toBe(false);
		expect(connection.url.peek()?.href).toBe("https://example.invalid/");
		await expect(cockpit.play()).rejects.toThrow(/closed/);
	} finally {
		await cockpit.close();
		connection.close();
	}
});

test("an archive uses a separate connection and returns to the original on live", async () => {
	const connection = new Connection({ enabled: false });
	const cockpit = new Cockpit({ connection, archive: "http://127.0.0.1:1/log" });
	try {
		const view = await cockpit.play(123n);
		expect(view?.connection).not.toBe(connection);
		expect(view?.connection.url.peek()?.pathname).toBe("/log");
		expect((await cockpit.play())?.connection).toBe(connection);
		expect(view?.signal.aborted).toBe(true);
	} finally {
		await cockpit.close();
		connection.close();
	}
});

test("opposing keys cancel and gamepad needs a dead-man trigger", () => {
	expect(motion(new Set(["KeyW", "ArrowDown", "KeyA", "KeyD"]))).toEqual(motion(new Set()));
	fc.assert(
		fc.property(fc.double(), fc.double(), (x, y) => {
			const pad = (pressed: boolean) => ({
				axes: [x, y],
				buttons: Array.from({ length: 8 }, () => ({ pressed, touched: true, value: 1 })),
			});
			const twist = motion(new Set(), pad(true));
			expect(Math.abs(twist.linear.x)).toBeLessThanOrEqual(0.2);
			expect(Math.abs(twist.angular.z)).toBeLessThanOrEqual(1);
			expect(motion(new Set(), pad(false))).toEqual(motion(new Set()));
		}),
	);
	expect(motion(new Set(["ArrowUp", "KeyA"]))).toMatchObject({ linear: { x: 0.2 }, angular: { z: 1 } });
});

test("bounded JSON preview extracts numeric fields without expanding large blobs", () => {
	const cloud = { imu: { x: 2 }, data: new Uint8Array(1024 * 1024), ranges: Array(10000).fill(0) };
	const { json, numbers } = preview(cloud);
	expect(numbers.get("imu.x")).toBe(2);
	expect(numbers.size).toBeLessThanOrEqual(FIELD_LIMIT);
	expect(JSON.parse(json).data.data).toHaveLength(16);
	expect(JSON.parse(json).ranges.at(-1)).toBe("…");
});

test("video paces the ROS cursor, holding a faster camera until the slower one leaves", () => {
	const time = new Timeline(1000000n);
	time.advance(0);
	let held = false;
	const remove = time.follow({ read: () => 1100000, ...idle });
	time.follow({
		...idle,
		read: () => 1300000,
		hold: (value) => {
			held = value;
		},
	});
	time.advance(16);
	expect(held).toBe(true);
	expect(time.now()).toBe(1100000n);
	remove();
	time.advance(32);
	expect(time.now()).toBe(1300000n);
	expect(held).toBe(false);
});

test("topic-only replay skips expired history and joining video never rewinds rendered data", () => {
	const time = new Timeline(0n);
	time.advance(0);
	time.sample(3600000000n);
	expect(time.now()).toBe(3600000000n);
	time.advance(1000);
	time.sample(4000000000n);
	expect(time.now()).toBe(3601000000n);
	time.follow({ read: () => 3600500000, ...idle });
	time.advance(1016);
	expect(time.now()).toBe(3601000000n);
});

test("a short topic history waits for a visible camera with older footage", () => {
	const time = new Timeline(10_000_000n);
	const loaded = time.waitForVideo();
	time.sample(25_000_000n);
	expect(time.now()).toBe(10_000_000n);
	let position: number | undefined;
	time.follow({ read: () => position, ...idle });
	loaded();
	time.sample(25_000_000n);
	time.advance(0);
	expect(time.now()).toBe(10_000_000n);
	position = 10_016_000;
	time.advance(16);
	time.sample(25_000_000n);
	expect(time.now()).toBe(10_016_000n);
});

test("an offline or unmounted camera lets a pending topic skip expired history", () => {
	const time = new Timeline(0n);
	const remove = time.follow({ read: () => undefined, ...idle });
	time.follow({ read: () => "offline", ...idle });
	time.sample(123n);
	expect(time.now()).toBe(0n);
	remove();
	time.sample(123n);
	expect(time.now()).toBe(123n);
});

test("an announced silent camera stops blocking telemetry, a delivering one keeps blocking", () => {
	const time = new Timeline(10_000_000n);
	let bytes = 0;
	time.follow({ ...idle, read: () => undefined });
	const remove = time.follow({ ...idle, read: () => undefined, progress: () => bytes });
	let now = 0;
	for (; now <= SILENCE * 3; now += 100) {
		bytes++;
		time.advance(now);
		time.sample(25_000_000n);
		expect(time.now()).toBe(10_000_000n);
	}
	remove();
	time.sample(25_000_000n);
	expect(time.now()).toBe(25_000_000n);
	time.advance(now);
	expect(time.now()).toBe(25_100_000n);
});

test("a stalled download counts as silent only after the whole window", () => {
	const time = new Timeline(0n);
	time.follow({ ...idle, read: () => undefined, progress: () => 5000 });
	time.advance(50);
	time.advance(49 + SILENCE);
	time.sample(123n);
	expect(time.now()).toBe(0n);
	time.advance(50 + SILENCE);
	time.sample(123n);
	expect(time.now()).toBe(123n);
});

test("a silent camera that wakes rejoins replay once without holding telemetry back", () => {
	const time = new Timeline(0n);
	let position: number | undefined;
	let bytes = 0;
	const seeks: bigint[] = [];
	time.follow({ ...idle, read: () => position, progress: () => bytes, seek: (to) => seeks.push(to) });
	time.advance(0);
	time.advance(SILENCE);
	time.sample(3_600_000_000n);
	// A real player receives media for a few refreshes before its clock starts.
	for (let i = 1; i <= 3; i++) {
		bytes += 1000;
		time.advance(SILENCE + i * 16);
	}
	position = 0;
	time.advance(SILENCE + 64);
	expect(seeks).toEqual([3_600_048_000n]);
	expect(time.now()).toBe(3_600_064_000n);
	// The seek drops the clock until it buffers. From then on the camera paces telemetry again.
	position = undefined;
	time.advance(SILENCE * 3);
	const cursor = time.now();
	position = 3_600_000_000;
	time.advance(SILENCE * 3 + 16);
	expect(time.now()).toBe(cursor);
	expect(seeks).toHaveLength(1);
});

test("a silent camera that resumes before replay moves on blocks telemetry again", () => {
	const time = new Timeline(10_000_000n);
	let bytes = 0;
	time.follow({ ...idle, read: () => undefined, progress: () => bytes });
	time.advance(0);
	time.advance(SILENCE);
	bytes = 1000;
	time.advance(SILENCE + 16);
	time.sample(25_000_000n);
	expect(time.now()).toBe(10_000_000n);
});

test("fixed arrays, persistent charts and cancelled scrubs in Chromium", async () => {
	const bundle = await Bun.build({ entrypoints: [`${import.meta.dir}/widgets.ts`], target: "browser" });
	const url = `data:text/javascript;base64,${Buffer.from(await bundle.outputs[0].arrayBuffer()).toString("base64")}`;
	const browser = await chromium.launch({ executablePath: process.env.RIG_CHROME });
	try {
		const page = await browser.newPage();
		const result = await page.evaluate(async (url) => {
			const { fields, inspector, scrubber, Timeline, Effect } = (await import(url)) as typeof import("./widgets.js");
			const form = document.createElement("form");
			const read = fields(form, {
				type: "object",
				properties: {
					data: { type: "array", minItems: 3, maxItems: 3, items: { type: "integer" } },
					points: { type: "array", items: { $ref: "#/$defs/geometry_msgs~1msg~1Point" } },
				},
			});
			const strings = document.createElement("form");
			fields(strings, { type: "array", minItems: 2, maxItems: 2, items: { type: "string" } });
			const huge = document.createElement("form");
			fields(huge, { type: "array", minItems: 1e9, items: { type: "number" } });
			const output = document.createElement("div");
			const draw = inspector(output);
			draw({ a: 1, b: 2 });
			const canvas = output.querySelector("canvas");
			draw({ a: 3, bytes: Int8Array.of(-1) });
			const scope = new Effect();
			let tick = () => {};
			scope.interval = (run) => {
				tick = run;
			};
			scope.animate = () => {
				throw new Error("live mode requested an animation frame");
			};
			const origin = Date.now() * 1000 - 10_000_000;
			const view = { robot: { catalog: { peek: () => ({ clock: { unix_origin_us: origin } }) } } } as View;
			const nav = scrubber(scope, view, new Timeline(undefined), () => {
				throw new Error("unexpected seek");
			});
			document.body.append(nav);
			const slider = nav.querySelector<HTMLInputElement>("input[type=range]");
			if (!slider) throw new Error("no scrubber");
			const values = [];
			for (const event of ["pointerup", "pointercancel", "blur"]) {
				slider.value = "1";
				slider.dispatchEvent(new Event("input"));
				tick();
				values.push(slider.valueAsNumber);
				slider.dispatchEvent(new Event(event, { bubbles: true }));
				tick();
				values.push(slider.valueAsNumber);
			}
			scope.close();
			return {
				value: read(),
				labels: form.textContent,
				strings: strings.querySelector("textarea")?.value,
				stringHint: strings.querySelector("textarea")?.placeholder,
				hint: huge.querySelector("textarea")?.placeholder,
				reused: canvas !== null && output.querySelector("canvas") === canvas,
				count: output.querySelectorAll("canvas").length,
				signed: output.querySelector("pre")?.textContent,
				values,
			};
		}, url);
		expect(result.value).toEqual({ data: [0, 0, 0], points: [] });
		expect(result.labels).toContain("geometry_msgs/msg/Point[]");
		expect(result.strings).toBe("");
		expect(result.stringHint).toContain("2 items");
		expect(result.hint).toContain("1000000000");
		expect(result.reused).toBe(true);
		expect(result.count).toBe(1);
		expect(result.signed).toContain("-1");
		expect(result.values.map((v) => v === 1)).toEqual([true, false, true, false, true, false]);
	} finally {
		await browser.close();
	}
});
