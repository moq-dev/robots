import { expect, test } from "bun:test";
import { Duration } from "@moq/clock";
import { Connection, Identity, Origin, Path, Time } from "@moq/net";
import { operatorKey, ready } from "@moq/ros";
import { Cockpit, type View } from "@moq/ros-cockpit/embed";
import { Effect, Signal } from "@moq/signals";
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

/** A robot that grants claims and echoes stops, but never echoes a release. */
async function stalledRelease(run: (cockpit: Cockpit, view: View, seen: string[]) => Promise<void>) {
	await ready();
	const table = new Origin.Producer();
	const origin = new Signal<Origin.Table | undefined>(table);
	const connection = { origin, error: new Signal<Error | undefined>(undefined) } as unknown as Connection;
	const identity = "robot-1";
	const micro = { timescale: Time.Timescale.MICRO, maxAge: null };
	const route = table.route(Path.from("bot", "ros"), {
		identity: { id: Identity.parse(identity), epoch: 0n },
	});
	const catalogTrack = route.broadcast.createTrack("catalog", micro);
	const leaseTrack = route.broadcast.createTrack("lease", micro);
	if (!catalogTrack || !leaseTrack) throw new Error("failed to create tracks");
	let seq = 1;
	const write = (track: typeof leaseTrack, doc: unknown) =>
		track.writeFrame({
			timestamp: Time.Timestamp.fromMicros(seq++),
			payload: new TextEncoder().encode(JSON.stringify(doc)),
		});
	write(catalogTrack, {
		version: 1,
		types: [],
		topics: [],
		services: [],
		actions: [],
		cameras: [],
		qos_profiles: [],
	});
	let epoch = 0;
	const publishLease = (state: { owner: string; rank: number; estop: boolean; estop_rank: number }) =>
		leaseTrack.writeFrame({
			timestamp: Time.Timestamp.fromMicros(seq++),
			payload: new TextEncoder().encode(
				`{"broadcast_identity":"${identity}","lease_epoch":${epoch},"owner":${state.owner},"rank":${state.rank},"estop":${state.estop},"estop_rank":${state.estop_rank},"changed_at":0,"ttl_ms":60000}`,
			),
		});
	publishLease({ owner: "0", rank: 0, estop: false, estop_rank: 0 });
	route.announce();

	const seen: string[] = [];
	const effect = new Effect();
	const cmdPath = "bot/.ros/cmd/alice";
	effect.run((sub) => {
		const following = table.follow(Path.from(cmdPath));
		sub.cleanup(() => following.close());
		sub.run((inner) => {
			const broadcast = inner.get(following.active);
			if (!broadcast) return;
			const live = { live: { min: Duration.ZERO, max: null } };
			const lease = broadcast
				.track("lease")
				.subscribe({ ranges: [{ start: live, order: "ascending" }] })
				.ordered();
			const motion = broadcast.datagrams("cmd_vel");
			inner.cleanup(() => {
				lease.close();
				motion.close();
			});
			inner.spawn(async () => {
				for (let frame = await lease.readFrame(); frame; frame = await lease.readFrame()) {
					const cmd = JSON.parse(new TextDecoder().decode(frame.payload)) as { kind: string };
					seen.push(cmd.kind);
					if (cmd.kind === "claim") {
						epoch++;
						publishLease({ owner: String(operatorKey("alice")), rank: 0, estop: false, estop_rank: 0 });
					} else if (cmd.kind === "estop") {
						epoch++;
						publishLease({ owner: "0", rank: 0, estop: true, estop_rank: 0 });
					}
					// Deliberately drop "release" echoes to simulate a stalled release wait.
				}
			});
		});
	});

	const cockpit = new Cockpit({ connection, prefix: "bot", commandPath: cmdPath });
	try {
		const view = await cockpit.play();
		if (!view) throw new Error("missing view");
		await view.control().claim();
		await run(cockpit, view, seen);
	} finally {
		await cockpit.close();
		effect.close();
		route.close();
	}
}

test(
	"cockpit E-stop preempts a stalled Release immediately instead of waiting for ttl_ms",
	() =>
		stalledRelease(async (_cockpit, view, seen) => {
			const closing = view.control().close();
			const started = performance.now();
			await view.estop();
			const elapsed = performance.now() - started;
			await closing;
			expect(elapsed).toBeLessThan(500);
			expect(seen).toContain("release");
			expect(seen).toContain("estop");
			expect(view.robot.lease.peek()?.estop).toBe(true);
		}),
	5000,
);

test(
	"an E-stop is sent even if the view pauses in the same turn",
	() =>
		stalledRelease(async (cockpit, view, seen) => {
			const closing = view.control().close();
			const stop = view.estop();
			const paused = cockpit.pause();
			await Promise.allSettled([stop, closing, paused]);
			expect(seen).toContain("estop");
		}),
	5000,
);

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

	// Own enumerable properties only; deep nesting and long strings stay bounded.
	const inherited = Object.assign(Object.create({ hidden: 99 }), { visible: 1, text: "a".repeat(5000) });
	const bounded = preview(inherited);
	expect(bounded.numbers.has("hidden")).toBe(false);
	expect(bounded.numbers.get("visible")).toBe(1);
	expect(JSON.parse(bounded.json).text).toHaveLength(4097);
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

test("inspector caches style and canvas context, wraps ring buffer, and follows ancestor theme changes in Chromium", async () => {
	const bundle = await Bun.build({ entrypoints: [`${import.meta.dir}/widgets.ts`], target: "browser" });
	const url = `data:text/javascript;base64,${Buffer.from(await bundle.outputs[0].arrayBuffer()).toString("base64")}`;
	const browser = await chromium.launch({ executablePath: process.env.RIG_CHROME });
	try {
		const page = await browser.newPage();
		const result = await page.evaluate(async (url) => {
			const { inspector, style } = (await import(url)) as typeof import("./widgets.js");
			let gcsCalls = 0;
			let getContextCalls = 0;
			let treeWrites = 0;
			const origGcs = window.getComputedStyle.bind(window);
			window.getComputedStyle = ((...args: Parameters<typeof getComputedStyle>) => {
				gcsCalls++;
				return origGcs(...args);
			}) as typeof getComputedStyle;
			const origGetContext = HTMLCanvasElement.prototype.getContext;
			HTMLCanvasElement.prototype.getContext = function (this: HTMLCanvasElement, ...args: unknown[]) {
				if (args[0] === "2d") getContextCalls++;
				return (origGetContext as (...a: unknown[]) => unknown).apply(this, args);
			} as typeof HTMLCanvasElement.prototype.getContext;

			// Mount inside an ancestor theme wrapper + shadow DOM using the cockpit stylesheet.
			const themeAncestor = document.createElement("div");
			themeAncestor.style.setProperty("--color-accent-ink", "#00ff00");
			const host = document.createElement("div");
			themeAncestor.append(host);
			document.body.append(themeAncestor);
			const shadow = host.attachShadow({ mode: "open" });
			const st = document.createElement("style");
			st.textContent = style;
			const output = document.createElement("div");
			shadow.append(st, output);

			let clock = 0;
			const draw = inspector(output, () => clock);
			const gcsOnMount = gcsCalls;

			const pre = output.querySelector("pre");
			if (!pre) throw new Error("missing pre");
			const desc = Object.getOwnPropertyDescriptor(Node.prototype, "textContent");
			if (desc?.set && desc.get) {
				Object.defineProperty(pre, "textContent", {
					get() {
						return desc.get?.call(this);
					},
					set(value) {
						treeWrites++;
						desc.set?.call(this, value);
					},
				});
			}

			// Draw 200 monotonically increasing points within < 1 second so the 160-point ring buffer wraps.
			for (let i = 0; i < 200; i++) {
				clock = i * 4; // 0..796 ms (< 1000 ms)
				draw({ ramp: i, steady: 5 });
			}
			const gcsDuring200Frames = gcsCalls;
			const ctxDuring200Frames = getContextCalls;

			// Inspect rendered pixel color of the steady horizontal line (y = 16) before theme change.
			const canvases = output.querySelectorAll("canvas");
			const rampCtx = canvases[0]?.getContext("2d");
			const steadyCtx = canvases[1]?.getContext("2d");
			if (!rampCtx || !steadyCtx) throw new Error("missing canvas contexts");
			// Restore spy counter before checking ctx calls (we called getContext twice here for verification).
			const initialSteadyPixel = Array.from(steadyCtx.getImageData(80, 16, 1, 1).data);
			// On a 0..199 ramp after 160-sample wrap (values 40..199), left edge is low (y ~ 30) and right edge is high (y ~ 2).
			const rampLeftLowAlpha = rampCtx.getImageData(2, 29, 1, 2).data[3] + rampCtx.getImageData(2, 30, 1, 1).data[3];
			const rampRightHighAlpha =
				rampCtx.getImageData(157, 2, 1, 2).data[3] + rampCtx.getImageData(157, 3, 1, 1).data[3];

			// Identical formatted preview skips pre.textContent writes.
			treeWrites = 0;
			clock = 850;
			draw({ ramp: 199, steady: 5 });
			draw({ ramp: 199, steady: 5 });
			const writesOnUnchanged = treeWrites;

			// Change theme on an ancestor element above the shadow host.
			themeAncestor.style.setProperty("--color-accent-ink", "#ff00aa");
			clock = 950;
			draw({ ramp: 200, steady: 5 });
			const gcsBefore1s = gcsCalls;

			// Once 1000 ms elapses, the next frame refreshes --_accent from the ancestor and repaints sparklines.
			clock = 1000;
			draw({ ramp: 201, steady: 5 });
			const gcsAt1s = gcsCalls;
			const updatedSteadyPixel = Array.from(steadyCtx.getImageData(80, 16, 1, 1).data);

			return {
				gcsOnMount,
				gcsDuring200Frames,
				ctxDuring200Frames,
				writesOnUnchanged,
				gcsBefore1s,
				gcsAt1s,
				initialSteadyPixel,
				updatedSteadyPixel,
				rampLeftLowAlpha,
				rampRightHighAlpha,
			};
		}, url);

		expect(result.gcsOnMount).toBe(1);
		expect(result.gcsDuring200Frames).toBe(1);
		expect(result.ctxDuring200Frames).toBe(2); // 1 per series, never per frame
		expect(result.writesOnUnchanged).toBe(0);
		expect(result.gcsBefore1s).toBe(1);
		expect(result.gcsAt1s).toBe(2);
		// Initial theme #00ff00 -> high green, low red/blue
		expect(result.initialSteadyPixel[1]).toBeGreaterThan(200);
		expect(result.initialSteadyPixel[0]).toBeLessThan(50);
		// Updated ancestor theme #ff00aa -> high red, low green, high blue
		expect(result.updatedSteadyPixel[0]).toBeGreaterThan(200);
		expect(result.updatedSteadyPixel[1]).toBeLessThan(50);
		expect(result.updatedSteadyPixel[2]).toBeGreaterThan(140);
		// Ring buffer wrapped cleanly in chronological order (low on left, high on right)
		expect(result.rampLeftLowAlpha).toBeGreaterThan(0);
		expect(result.rampRightHighAlpha).toBeGreaterThan(0);
	} finally {
		await browser.close();
	}
});

test("cameraHud throttles per-frame timestamps to 4 Hz, skips unchanged writes, and reacts immediately to errors/config", async () => {
	const bundle = await Bun.build({ entrypoints: [`${import.meta.dir}/widgets.ts`], target: "browser" });
	const url = `data:text/javascript;base64,${Buffer.from(await bundle.outputs[0].arrayBuffer()).toString("base64")}`;
	const browser = await chromium.launch({ executablePath: process.env.RIG_CHROME });
	try {
		const page = await browser.newPage();
		const result = await page.evaluate(async (url) => {
			const { cameraHud, Effect, Signal, Time } = (await import(url)) as typeof import("./widgets.js");
			const flush = () => new Promise((resolve) => setTimeout(resolve, 0));

			const broadcastError = new Signal<unknown>(undefined);
			const broadcastStatus = new Signal<string>("offline");
			const sourceError = new Signal<unknown>(undefined);
			const config = new Signal<{ codec: string } | undefined>(undefined);
			const videoError = new Signal<unknown>(undefined);
			const display = new Signal<{ width: number; height: number } | undefined>(undefined);
			const stats = new Signal<{ bytes: number } | undefined>(undefined);
			const rendererError = new Signal<unknown>(undefined);
			const timestamp = new Signal<ReturnType<typeof Time.Timestamp.fromMicros> | undefined>(undefined);
			const catalog = new Signal<{ clock?: { unix_origin_us: number } } | undefined>({
				clock: { unix_origin_us: 1_000_000 },
			});

			let writes = 0;
			const hud = document.createElement("small");
			const desc = Object.getOwnPropertyDescriptor(Node.prototype, "textContent");
			if (desc?.set && desc.get) {
				Object.defineProperty(hud, "textContent", {
					get() {
						return desc.get?.call(this);
					},
					set(value) {
						writes++;
						desc.set?.call(this, value);
					},
				});
			}

			let mono = 0;
			let wall = 2_000; // 2_000_000 us wall -> 1_000_000 us since origin
			let tick = () => {};
			let intervalMs = 0;
			const scope = new Effect();
			scope.interval = (run, period) => {
				tick = run;
				intervalMs = period.asMillis();
			};

			cameraHud(
				scope,
				hud,
				{
					broadcast: { out: { error: broadcastError, status: broadcastStatus } },
					video: {
						source: { out: { error: sourceError, config } },
						out: { error: videoError, display, stats },
					},
					renderer: { out: { error: rendererError, timestamp } },
					catalog,
				},
				undefined,
				{ monotonic: () => mono, wall: () => wall },
			);

			await flush();
			const initialText = hud.textContent;
			const initialWrites = writes;

			// Status transition updates immediately.
			broadcastStatus.set("live");
			await flush();
			const liveStatusText = hud.textContent;

			// Codec + resolution appear immediately.
			config.set({ codec: "vp8" });
			display.set({ width: 640, height: 480 });
			await flush();
			const configuredText = hud.textContent;

			// 120 decoded video frames (2 s at 60 Hz) trigger ZERO immediate HUD DOM writes.
			const writesBeforeFrames = writes;
			for (let f = 1; f <= 120; f++) {
				timestamp.set(Time.Timestamp.fromMicros(950_000 + f * 100));
			}
			await flush();
			const writesAfter120Frames = writes - writesBeforeFrames;

			// 4 Hz interval tick updates latency using frame arrival time (not adding inter-frame wait);
			// advancing wall clock by 80 ms without a new frame keeps the reported latency steady at 38 ms.
			wall = 2_080;
			mono = 250;
			tick();
			const textAfterTick = hud.textContent;
			const writesBeforeRepeatTick = writes;
			wall = 2_120;
			mono = 500;
			tick();
			const writesOnIdenticalTick = writes - writesBeforeRepeatTick;

			// Once stalled for >= 1 s without a new frame, latency reflects wall-clock staleness.
			wall = 3_500;
			mono = 750;
			tick();
			const textWhenStalled = hud.textContent;

			// A fresh frame resets arrival latency cleanly.
			wall = 3_500;
			timestamp.set(Time.Timestamp.fromMicros(2_462_000));
			await flush();

			// Bitrate updates once >= 1000 ms has elapsed.
			stats.set({ bytes: 125_000 });
			mono = 1000;
			tick();
			const textAfterBitrate = hud.textContent;

			// Resolution change updates immediately without waiting for the interval.
			display.set({ width: 1280, height: 720 });
			await flush();
			const textAfterResize = hud.textContent;

			// Error updates immediately and clearing restores the HUD immediately.
			rendererError.set(new Error("decoder reset"));
			await flush();
			const textOnError = hud.textContent;
			rendererError.set(undefined);
			await flush();
			const textAfterRecovery = hud.textContent;

			// DVR mode shows "Seeking" before the first timestamp, then seconds on the 4 Hz tick.
			const dvrHud = document.createElement("small");
			const dvrTs = new Signal<ReturnType<typeof Time.Timestamp.fromMicros> | undefined>(undefined);
			let dvrTick = () => {};
			const dvrScope = new Effect();
			dvrScope.interval = (run) => {
				dvrTick = run;
			};
			cameraHud(
				dvrScope,
				dvrHud,
				{
					broadcast: { out: { error: broadcastError, status: broadcastStatus } },
					video: {
						source: { out: { error: sourceError, config } },
						out: { error: videoError, display, stats },
					},
					renderer: { out: { error: rendererError, timestamp: dvrTs } },
					catalog,
				},
				0n,
				{ monotonic: () => mono, wall: () => wall },
			);
			await flush();
			const dvrSeekingText = dvrHud.textContent;
			dvrTs.set(Time.Timestamp.fromMicros(1_250_000));
			await flush();
			const dvrBeforeTickText = dvrHud.textContent;
			dvrTick();
			const dvrAfterTickText = dvrHud.textContent;
			dvrScope.close();

			scope.close();
			return {
				intervalMs,
				initialText,
				initialWrites,
				liveStatusText,
				configuredText,
				writesAfter120Frames,
				textAfterTick,
				writesOnIdenticalTick,
				textWhenStalled,
				textAfterBitrate,
				textAfterResize,
				textOnError,
				textAfterRecovery,
				dvrSeekingText,
				dvrBeforeTickText,
				dvrAfterTickText,
			};
		}, url);

		expect(result.intervalMs).toBe(250);
		expect(result.initialText).toBe("offline");
		expect(result.initialWrites).toBe(1);
		expect(result.liveStatusText).toBe("live");
		expect(result.configuredText).toBe("vp8  ·  640×480  ·  — kb/s  ·  — ms");
		expect(result.writesAfter120Frames).toBe(0);
		expect(result.textAfterTick).toBe("vp8  ·  640×480  ·  — kb/s  ·  38 ms");
		expect(result.writesOnIdenticalTick).toBe(0);
		expect(result.textWhenStalled).toBe("vp8  ·  640×480  ·  — kb/s  ·  1538 ms");
		expect(result.textAfterBitrate).toBe("vp8  ·  640×480  ·  1000 kb/s  ·  38 ms");
		expect(result.textAfterResize).toBe("vp8  ·  1280×720  ·  1000 kb/s  ·  38 ms");
		expect(result.textOnError).toBe("decoder reset");
		expect(result.textAfterRecovery).toBe("vp8  ·  1280×720  ·  1000 kb/s  ·  38 ms");
		expect(result.dvrSeekingText).toBe("vp8  ·  1280×720  ·  — kb/s  ·  Seeking");
		expect(result.dvrBeforeTickText).toBe("vp8  ·  1280×720  ·  — kb/s  ·  Seeking");
		expect(result.dvrAfterTickText).toBe("vp8  ·  1280×720  ·  — kb/s  ·  1.25 s");
	} finally {
		await browser.close();
	}
});

test("drive Space shortcut works while monitoring, hides Space cue on interactive focus, and syncs session on preempted Release", async () => {
	const bundle = await Bun.build({ entrypoints: [`${import.meta.dir}/widgets.ts`], target: "browser" });
	const url = `data:text/javascript;base64,${Buffer.from(await bundle.outputs[0].arrayBuffer()).toString("base64")}`;
	const browser = await chromium.launch({ executablePath: process.env.RIG_CHROME });
	try {
		const page = await browser.newPage();
		const result = await page.evaluate(async (url) => {
			const { drive, Effect, Signal } = (await import(url)) as typeof import("./widgets.js");
			const flush = () => new Promise((resolve) => setTimeout(resolve, 0));

			const known = {
				broadcast_identity: "robot-1",
				lease_epoch: 0n,
				owner: 0n,
				rank: 0,
				estop: false,
				estop_rank: 0,
				changed_at: 0n,
				ttl_ms: 60_000n,
			};
			const lease = new Signal<typeof known | undefined>(known);
			const change = (next: Partial<typeof known>) => {
				const last = lease.peek() ?? known;
				lease.set({ ...last, lease_epoch: last.lease_epoch + 1n, ...next });
			};

			let handles = 0;
			let estops = 0;
			let activeHandle:
				| {
						id: number;
						operator: string;
						status: InstanceType<typeof Signal<string>>;
						claim: () => Promise<bigint>;
						clearEstop: () => Promise<void>;
						estop: () => Promise<void>;
						close: () => Promise<void>;
						send: () => void;
				  }
				| undefined;

			let resolveClose: (() => void) | undefined;
			let resolveEstop: (() => void) | undefined;

			const makeHandle = () => {
				const id = ++handles;
				const status = new Signal("idle");
				let closing: Promise<void> | undefined;
				const handle = {
					id,
					operator: "alice",
					status,
					async claim() {
						status.set("active");
						change({ owner: 1n, estop: false });
						return (lease.peek() ?? known).lease_epoch;
					},
					async clearEstop() {
						change({ owner: 0n, estop: false });
					},
					async estop() {
						estops++;
						status.set("stopping");
						await new Promise<void>((resolve) => {
							resolveEstop = () => {
								change({ owner: 0n, estop: true });
								status.set(closing ? "closed" : "idle");
								resolveClose?.();
								resolve();
							};
						});
					},
					close() {
						status.set("closed");
						closing ??= new Promise<void>((resolve) => {
							resolveClose = resolve;
						});
						return closing;
					},
					send() {},
				};
				return handle;
			};

			const controller = new AbortController();
			const control = () => {
				if (!activeHandle || activeHandle.status.peek() === "closed") activeHandle = makeHandle();
				return activeHandle;
			};
			const view = {
				signal: controller.signal,
				robot: { lease },
				connection: { probe: new Signal(undefined), sample: new Signal(undefined) },
				control,
				async estop() {
					return (activeHandle ?? control()).estop();
				},
			};

			const topicBtn = document.createElement("button");
			topicBtn.textContent = "/chatter";
			const input = document.createElement("input");
			const bar = document.createElement("footer");
			// Another cockpit on the page, for another robot.
			let otherStops = 0;
			const otherBar = document.createElement("footer");
			const other = {
				...view,
				control: makeHandle,
				async estop() {
					otherStops++;
				},
			};
			document.body.append(topicBtn, input, bar, otherBar);

			const scope = new Effect();
			drive(scope, bar, view as never);
			drive(scope, otherBar, other as never);
			await flush();

			const buttons = Array.from(bar.querySelectorAll("button"));
			const takeBtn = buttons.find((b) => b.classList.contains("primary")) as HTMLButtonElement;
			const releaseBtn = buttons.find((b) => b.textContent === "Release") as HTMLButtonElement;
			const stopBtn = buttons.find((b) => b.classList.contains("stop")) as HTMLButtonElement;
			const statusSpan = bar.querySelector("span") as HTMLSpanElement;

			// 1. Idle with focus on body: label promises Space, and Space triggers E-stop.
			const idleLabel = stopBtn.textContent;
			const space = { code: "Space", bubbles: true, composed: true, cancelable: true };
			document.body.dispatchEvent(new KeyboardEvent("keydown", space));
			await flush();
			const estopsAfterIdleSpace = estops;
			const otherStopsAfterIdleSpace = otherStops;
			resolveEstop?.();
			await flush();

			// Clear estop so we can test interactive focus while idle.
			change({ estop: false });
			await flush();

			// 2. Focus on interactive button while idle: label drops "· Space" and Space does NOT fire E-stop.
			topicBtn.focus();
			await flush();
			const buttonFocusLabel = stopBtn.textContent;
			topicBtn.dispatchEvent(new KeyboardEvent("keydown", { code: "Space", bubbles: true, composed: true }));
			await flush();
			const estopsAfterButtonSpace = estops;

			// 3. Focus on text input while idle: label drops "· Space" and Space does NOT fire E-stop.
			input.focus();
			await flush();
			const inputFocusLabel = stopBtn.textContent;
			input.dispatchEvent(new KeyboardEvent("keydown", { code: "Space", bubbles: true, composed: true }));
			await flush();
			const estopsAfterInputSpace = estops;

			// Blur back to body: label restores "· Space".
			input.blur();
			await flush();
			const blurLabel = stopBtn.textContent;

			// Space belongs to whatever else holds the focus, and can't be heard from a frame.
			const press = async (target: EventTarget) => {
				target.dispatchEvent(new KeyboardEvent("keydown", { code: "Space", bubbles: true, composed: true }));
				await flush();
			};
			const shadow = document.createElement("div");
			shadow.attachShadow({ mode: "closed", delegatesFocus: true }).append(document.createElement("button"));
			const aria = document.createElement("div");
			aria.setAttribute("role", "button");
			aria.tabIndex = 0;
			const video = document.createElement("video");
			video.controls = true;
			const frame = document.createElement("iframe");
			document.body.append(shadow, aria, video, frame);
			const focused: Record<string, string | null> = {};
			for (const [name, element] of Object.entries({ shadow, aria, video, frame })) {
				element.focus();
				await flush();
				if (document.activeElement !== element) throw new Error(`${name} did not take focus`);
				focused[name] = stopBtn.textContent;
				if (element !== frame) await press(element);
				element.blur();
				await flush();
			}
			window.focus();
			await flush();
			const unfocusedLabel = stopBtn.textContent;
			const held = lease.peek();
			lease.set(undefined);
			await flush();
			const unknownLabel = stopBtn.textContent;
			await press(window);
			lease.set(held);
			await flush();
			// A page that already handled the key keeps it.
			const handle = (event: Event) => event.preventDefault();
			document.body.addEventListener("keydown", handle);
			document.body.dispatchEvent(
				new KeyboardEvent("keydown", { code: "Space", bubbles: true, composed: true, cancelable: true }),
			);
			document.body.removeEventListener("keydown", handle);
			await flush();
			const estopsElsewhere = estops;

			// 4. Take control -> click Release (stalled) -> click E-stop -> preempts immediately and syncs session.
			takeBtn.click();
			await flush();
			const handleBeforeRelease = activeHandle?.id;
			releaseBtn.click();
			await flush();
			// Release is now stalled waiting on resolveClose; click E-stop.
			stopBtn.click();
			await flush();
			const handleAfterPreempt = activeHandle?.id;
			const statusWhileStopping = statusSpan.textContent;
			resolveEstop?.();
			await flush();
			const statusAfterEcho = statusSpan.textContent;
			const takeDisabledAfterEcho = takeBtn.disabled;
			const takeLabelAfterEcho = takeBtn.textContent;

			scope.close();
			return {
				idleLabel,
				estopsAfterIdleSpace,
				otherStopsAfterIdleSpace,
				buttonFocusLabel,
				estopsAfterButtonSpace,
				inputFocusLabel,
				estopsAfterInputSpace,
				blurLabel,
				focused,
				unfocusedLabel,
				unknownLabel,
				estopsElsewhere,
				handleBeforeRelease,
				handleAfterPreempt,
				statusWhileStopping,
				statusAfterEcho,
				takeDisabledAfterEcho,
				takeLabelAfterEcho,
			};
		}, url);

		expect(result.idleLabel).toBe("■  E-stop  ·  Space");
		expect(result.estopsAfterIdleSpace).toBe(1);
		expect(result.otherStopsAfterIdleSpace).toBe(1);
		expect(result.buttonFocusLabel).toBe("■  E-stop");
		expect(result.estopsAfterButtonSpace).toBe(1);
		expect(result.inputFocusLabel).toBe("■  E-stop");
		expect(result.estopsAfterInputSpace).toBe(1);
		expect(result.blurLabel).toBe("■  E-stop  ·  Space");
		expect(result.focused).toEqual({
			shadow: "■  E-stop",
			aria: "■  E-stop",
			video: "■  E-stop",
			frame: "■  E-stop",
		});
		expect(result.unfocusedLabel).toBe("■  E-stop  ·  Space");
		expect(result.unknownLabel).toBe("■  E-stop");
		expect(result.estopsElsewhere).toBe(1);
		expect(result.handleAfterPreempt).toBe(result.handleBeforeRelease);
		expect(result.statusWhileStopping).toBe("Stopping · awaiting echo");
		expect(result.statusAfterEcho).toBe("E-stop acknowledged · rank 0");
		expect(result.takeDisabledAfterEcho).toBe(false);
		expect(result.takeLabelAfterEcho).toBe("Clear E-stop");
	} finally {
		await browser.close();
	}
});
