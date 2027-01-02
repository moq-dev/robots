import { expect, test } from "bun:test";
import { Connection } from "@moq/net";
import { Cockpit, type View } from "@moq/ros-cockpit/embed";
import { Signal } from "@moq/signals";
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
	const immediate = new Cockpit({ url: "https://example.invalid/bot" });
	const pending = immediate.play();
	await immediate.close();
	expect(await pending).toBeUndefined();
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

test("live-archive toggle keeps borrowed and owned live connections, robot, teleop and E-stop open", async () => {
	// Shared endpoint: archive matches live URL -> reuses the borrowed live connection without closing it.
	const borrowed = new Connection({ url: new URL("https://example.invalid/bot"), enabled: false });
	const shared = new Cockpit({
		connection: borrowed,
		archive: "https://example.invalid/bot",
		commandPath: ".ros/cmd/alice",
	});
	try {
		const live1 = await shared.play();
		expect(live1?.connection).toBe(borrowed);
		const teleop = live1?.control();
		expect(teleop).toBeDefined();

		const replay = await shared.play(5_000_000n);
		expect(replay?.connection).toBe(borrowed);
		expect(replay?.robot).toBe(live1?.robot);
		expect(borrowed.closed.peek()).toBeUndefined();
		expect(teleop?.status.peek()).not.toBe("closed");
		expect(() => replay?.control()).toThrow(/read-only/);

		const live2 = await shared.play();
		expect(live2?.connection).toBe(borrowed);
		expect(live2?.robot).toBe(live1?.robot);
		expect(live2?.control()).toBe(teleop);
	} finally {
		await shared.close();
		expect(borrowed.closed.peek()).toBeUndefined();
		borrowed.close();
	}

	// Distinct archive endpoint: opens a separate archive connection beside the live one, closes it on return to live,
	// and keeps E-stop routed to the live robot (including during the switch itself).
	const liveConn = new Connection({ url: new URL("https://example.invalid/live"), enabled: false });
	const split = new Cockpit({
		connection: liveConn,
		archive: "https://example.invalid/archive",
		commandPath: ".ros/cmd/alice",
	});
	try {
		const live1 = await split.play();
		expect(live1).toBeDefined();
		const teleop = live1?.control();
		expect(teleop).toBeDefined();

		// Trigger E-stop during the live -> archive switch itself: must route to the live teleop, not throw AbortError.
		const switching = split.play(42n);
		const estopDuringSwitch = live1?.estop();
		const replay = await switching;
		expect(replay).toBeDefined();
		expect(replay?.connection).not.toBe(liveConn);
		expect(replay?.connection.url.peek()?.href).toBe("https://example.invalid/archive");
		expect(() => replay?.control()).toThrow(/read-only/);
		expect(teleop?.status.peek()).toBe("stopping");
		expect(liveConn.closed.peek()).toBeUndefined();

		// E-stop called on the replay view also targets the live teleop, never the archive robot.
		const estopFromReplay = replay?.estop();
		expect(teleop?.status.peek()).toBe("stopping");

		// Returning to live closes the separate archive connection while preserving the live connection and robot.
		const archiveConn = replay?.connection;
		const live2 = await split.play();
		expect(live2?.connection).toBe(liveConn);
		expect(live2?.robot).toBe(live1?.robot);
		expect(archiveConn?.closed.peek()).not.toBeUndefined();
		expect(liveConn.closed.peek()).toBeUndefined();

		// Cleanly settle the un-echoed stop waits when pausing.
		await split.pause();
		await estopDuringSwitch?.catch(() => {});
		await estopFromReplay?.catch(() => {});
		await expect(live2?.estop()).rejects.toThrow();
	} finally {
		await split.close();
		expect(liveConn.closed.peek()).toBeUndefined();
		liveConn.close();
	}
});

test("replay holds zero motion for keyboard and gamepad, requires fresh input on live, and keeps E-stop live in Chromium", async () => {
	const bundle = await Bun.build({ entrypoints: [`${import.meta.dir}/widgets.ts`], target: "browser" });
	const url = `data:text/javascript;base64,${Buffer.from(await bundle.outputs[0].arrayBuffer()).toString("base64")}`;
	const browser = await chromium.launch({ executablePath: process.env.RIG_CHROME });
	try {
		const page = await browser.newPage();
		const result = await page.evaluate(async (url) => {
			const { drive, Effect, Signal } = (await import(url)) as typeof import("./widgets.js");
			const host = document.createElement("div");
			document.body.append(host);
			const shadow = host.attachShadow({ mode: "open" });
			const bar = document.createElement("footer");
			shadow.append(bar);

			const sent: number[] = [];
			let estops = 0;
			let closed = false;
			const status = new Signal<"idle" | "active" | "stopping" | "closed">("idle");
			const baseLease = {
				owner: 0n,
				rank: 0,
				lease_epoch: 1n,
				estop: false,
				estop_rank: 0,
				broadcast_identity: "bot",
				ttl_ms: 2000n,
				changed_at: 0n,
			};
			const lease = new Signal<typeof baseLease | undefined>(baseLease);

			const handle = {
				operator: "alice",
				status,
				async claim() {
					status.set("active");
					lease.set({ ...(lease.peek() ?? baseLease), owner: 1n, lease_epoch: 2n });
					return 2n;
				},
				async clearEstop() {
					lease.set({ ...(lease.peek() ?? baseLease), estop: false });
				},
				send(twist: { linear: { x: number } }) {
					sent.push(twist.linear.x);
				},
				async estop() {
					estops++;
					status.set("idle");
					lease.set({ ...(lease.peek() ?? baseLease), owner: 0n, estop: true });
				},
				async close() {
					closed = true;
					status.set("closed");
				},
			};

			const replay = new Signal(false);
			const scope = new Effect();
			let tick = () => {};
			scope.interval = (run) => {
				tick = run;
			};

			let padPressed = false;
			let padAxis = 0;
			Object.defineProperty(navigator, "getGamepads", {
				configurable: true,
				value: () => [
					{
						index: 0,
						connected: true,
						mapping: "standard",
						axes: [0, padAxis],
						buttons: Array.from({ length: 8 }, (_, i) => ({
							pressed: i === 7 && padPressed,
							touched: false,
							value: 0,
						})),
					},
				],
			});

			const view = {
				robot: { lease },
				connection: { probe: new Signal(undefined), sample: new Signal(undefined) },
				control: () => handle,
				estop: () => handle.estop(),
			};

			drive(scope, bar, view as unknown as View, replay);

			// Take control while live and hold KeyW -> sends 0.2 m/s.
			const take = bar.querySelector<HTMLButtonElement>("button.primary");
			if (!take) throw new Error("missing Take control button");
			take.click();
			await Promise.resolve();
			bar.dispatchEvent(new KeyboardEvent("keydown", { code: "KeyW", bubbles: true, composed: true }));
			const liveSpeed = sent.at(-1);

			// Switch to replay while KeyW is still held -> immediately sends 0 and stays open.
			sent.length = 0;
			replay.set(true);
			await Promise.resolve();
			const onEnterReplay = [...sent];
			// Repeated keydowns and ticks during replay send only 0.
			bar.dispatchEvent(new KeyboardEvent("keydown", { code: "KeyW", repeat: true, bubbles: true, composed: true }));
			bar.dispatchEvent(new KeyboardEvent("keydown", { code: "KeyS", bubbles: true, composed: true }));
			tick();
			const duringReplay = [...sent];
			const closedDuringReplay = closed;
			const takeHiddenInReplay = take.hidden;

			// Return to live with KeyW and KeyS still held (no keyup yet) -> still 0 until released + freshly pressed.
			sent.length = 0;
			replay.set(false);
			await Promise.resolve();
			bar.dispatchEvent(new KeyboardEvent("keydown", { code: "KeyW", repeat: true, bubbles: true, composed: true }));
			bar.dispatchEvent(new KeyboardEvent("keydown", { code: "KeyS", bubbles: true, composed: true }));
			tick();
			const afterReturnStale = [...sent];

			// Release KeyW and press it freshly -> resumes 0.2 m/s.
			bar.dispatchEvent(new KeyboardEvent("keyup", { code: "KeyW", bubbles: true, composed: true }));
			bar.dispatchEvent(new KeyboardEvent("keydown", { code: "KeyW", bubbles: true, composed: true }));
			const afterFreshKey = sent.at(-1);
			bar.dispatchEvent(new KeyboardEvent("keyup", { code: "KeyW", bubbles: true, composed: true }));
			bar.dispatchEvent(new KeyboardEvent("keyup", { code: "KeyS", bubbles: true, composed: true }));

			// Gamepad: prime trigger released, then hold RT + forward stick -> 0.2 m/s.
			padPressed = false;
			padAxis = 0;
			tick();
			padPressed = true;
			padAxis = -1;
			sent.length = 0;
			tick();
			const padLiveSpeed = sent.at(-1);

			// Enter replay while RT + stick are held -> sends 0; return to live with RT still held -> still 0 until released.
			sent.length = 0;
			replay.set(true);
			await Promise.resolve();
			tick();
			const padReplaySpeeds = [...sent];
			sent.length = 0;
			replay.set(false);
			await Promise.resolve();
			tick();
			const padStaleAfterReturn = [...sent];
			padPressed = false;
			tick();
			padPressed = true;
			tick();
			const padFreshSpeed = sent.at(-1);

			// E-stop button works during replay (active).
			replay.set(true);
			await Promise.resolve();
			bar.querySelector<HTMLButtonElement>("button.stop")?.click();
			await Promise.resolve();
			const estopsAfterButton = estops;

			// Space key triggers E-stop during replay even when unclaimed when focused inside cockpit.
			lease.set({ ...(lease.peek() ?? baseLease), estop: false, owner: 0n });
			status.set("idle");
			// Unclaimed Space on document.body (page scroll) or a checkbox must NOT trigger E-stop.
			document.body.dispatchEvent(new KeyboardEvent("keydown", { code: "Space", bubbles: true, composed: true }));
			const checkbox = document.createElement("input");
			checkbox.type = "checkbox";
			shadow.append(checkbox);
			checkbox.dispatchEvent(new KeyboardEvent("keydown", { code: "Space", bubbles: true, composed: true }));
			await Promise.resolve();
			const estopsAfterIgnoredSpace = estops;

			bar.dispatchEvent(new KeyboardEvent("keydown", { code: "Space", bubbles: true, composed: true }));
			await Promise.resolve();
			const estopsAfterSpace = estops;

			scope.close();
			return {
				liveSpeed,
				onEnterReplay,
				duringReplay,
				closedDuringReplay,
				takeHiddenInReplay,
				afterReturnStale,
				afterFreshKey,
				padLiveSpeed,
				padReplaySpeeds,
				padStaleAfterReturn,
				padFreshSpeed,
				estopsAfterButton,
				estopsAfterIgnoredSpace,
				estopsAfterSpace,
			};
		}, url);

		expect(result.liveSpeed).toBe(0.2);
		expect(result.onEnterReplay.length).toBeGreaterThan(0);
		expect(result.onEnterReplay.every((v) => v === 0)).toBe(true);
		expect(result.duringReplay.every((v) => v === 0)).toBe(true);
		expect(result.closedDuringReplay).toBe(false);
		expect(result.takeHiddenInReplay).toBe(true);
		expect(result.afterReturnStale.every((v) => v === 0)).toBe(true);
		expect(result.afterFreshKey).toBe(0.2);
		expect(result.padLiveSpeed).toBe(0.2);
		expect(result.padReplaySpeeds.every((v) => v === 0)).toBe(true);
		expect(result.padStaleAfterReturn.every((v) => v === 0)).toBe(true);
		expect(result.padFreshSpeed).toBe(0.2);
		expect(result.estopsAfterButton).toBe(1);
		expect(result.estopsAfterIgnoredSpace).toBe(1);
		expect(result.estopsAfterSpace).toBe(2);
	} finally {
		await browser.close();
	}
});

test("cockpit replaces dead owned connections, isolates cross-origin archive tokens, and survives release-then-live", async () => {
	// 1. Dead owned live and archive connections are replaced on the next play().
	const owned = new Cockpit({
		url: "https://relay.example.invalid/bot",
		archive: "https://replay.vendor.invalid/bot",
		tokens: new Signal<readonly string[]>(["live-only-token"]),
	});
	try {
		const live1 = await owned.play();
		expect(live1).toBeDefined();
		live1?.connection.close();
		const live2 = await owned.play();
		expect(live2).toBeDefined();
		expect(live2?.connection).not.toBe(live1?.connection);

		// 2. Separate cross-origin archive connection must NOT receive live bearer tokens.
		const replay1 = await owned.play(10n);
		expect(replay1).toBeDefined();
		expect(replay1?.connection).not.toBe(live2?.connection);
		// A @moq/net connection with no tokens answers immediately without dialing, while a tokened live connection waits or rejects.
		await expect(replay1?.connection.answered()).resolves.toBeUndefined();
		const liveAnswer = await Promise.race([
			live2?.connection.answered().then(
				() => "answered",
				() => "rejected",
			),
			new Promise<string>((resolve) => setTimeout(() => resolve("pending"), 30)),
		]);
		expect(liveAnswer).not.toBe("answered");
		replay1?.connection.close();
		const replay2 = await owned.play(20n);
		expect(replay2).toBeDefined();
		expect(replay2?.connection).not.toBe(replay1?.connection);
	} finally {
		await owned.close();
	}

	// 2b. Non-special schemes (moql://) have origin === "null" in WHATWG URL, so cross-host archives
	// must still be isolated by protocol+host while same-host archives receive live tokens.
	const moqlCrossHost = new Cockpit({
		url: "moql://relay.example.invalid/bot",
		archive: "moql://replay.vendor.invalid/bot",
		tokens: new Signal<readonly string[]>(["live-only-token"]),
	});
	try {
		const replay = await moqlCrossHost.play(10n);
		expect(replay).toBeDefined();
		await expect(replay?.connection.answered()).resolves.toBeUndefined();
	} finally {
		await moqlCrossHost.close();
	}
	const moqlSameHost = new Cockpit({
		url: "moql://relay.example.invalid/bot",
		archive: "moql://relay.example.invalid/archive",
		tokens: new Signal<readonly string[]>(["live-only-token"]),
	});
	try {
		const replay = await moqlSameHost.play(10n);
		expect(replay).toBeDefined();
		const sameHostAnswer = await Promise.race([
			replay?.connection.answered().then(
				() => "answered",
				() => "rejected",
			),
			new Promise<string>((resolve) => setTimeout(() => resolve("pending"), 30)),
		]);
		expect(sameHostAnswer).not.toBe("answered");
	} finally {
		await moqlSameHost.close();
	}

	// 3. Returning to live while a prior Teleop.close() still reserves commandPath must NOT destroy #live.
	const borrowed = new Connection({ url: new URL("https://example.invalid/bot"), enabled: false });
	const cmdCockpit = new Cockpit({ connection: borrowed, commandPath: ".ros/cmd/alice" });
	try {
		const live1 = await cmdCockpit.play();
		const teleop = live1?.control();
		expect(teleop).toBeDefined();
		const replay = await cmdCockpit.play(5n);
		expect(replay).toBeDefined();
		// Release while in replay: teleop.status is immediately "closed" while release echo is pending.
		const releasing = teleop?.close();
		expect(teleop?.status.peek()).toBe("closed");
		// Returning to live must succeed and reuse live1.robot without throwing "is already open".
		const live2 = await cmdCockpit.play();
		expect(live2?.robot).toBe(live1?.robot);
		await cmdCockpit.pause();
		await releasing?.catch(() => {});
	} finally {
		await cmdCockpit.close();
		borrowed.close();
	}
});

test("owned cockpit forwards reactive tokens and <moq-ros> keeps tokens property-only", async () => {
	const tokens = new Signal<readonly string[]>(["tok-alpha"]);
	const cockpit = new Cockpit({ url: "http://127.0.0.1:1/bot", tokens });
	try {
		const view = await cockpit.play();
		expect(view).toBeDefined();
		expect(view?.connection.auth.peek()).toBeDefined();
		expect(view?.connection.watch("tok-alpha").peek()).toBeDefined();
		tokens.set(["tok-beta"]);
		expect(view?.connection.closed.peek()).toBeUndefined();
		expect(view?.connection.watch("tok-beta").peek()).toBeDefined();
	} finally {
		await cockpit.close();
	}

	const bundle = await Bun.build({ entrypoints: [`${import.meta.dir}/widgets.ts`], target: "browser" });
	const url = `data:text/javascript;base64,${Buffer.from(await bundle.outputs[0].arrayBuffer()).toString("base64")}`;
	const browser = await chromium.launch({ executablePath: process.env.RIG_CHROME });
	try {
		const page = await browser.newPage();
		const result = await page.evaluate(async (url) => {
			const { Signal } = (await import(url)) as typeof import("./widgets.js");
			const el = document.createElement("moq-ros");
			el.setAttribute("paused", "");
			el.tokens = ["secret-one"];
			const attrAfterArray = el.getAttribute("tokens");
			const htmlAfterArray = el.outerHTML;
			el.tokens = ["secret-two"];
			const signal = new Signal<readonly string[]>(["secret-three"]);
			el.tokens = signal;
			const attrAfterSignal = el.getAttribute("tokens");
			const htmlAfterSignal = el.outerHTML;
			return {
				attrAfterArray,
				attrAfterSignal,
				leaksSecret: htmlAfterArray.includes("secret-") || htmlAfterSignal.includes("secret-"),
				isSignal: el.tokens === signal,
			};
		}, url);
		expect(result.attrAfterArray).toBeNull();
		expect(result.attrAfterSignal).toBeNull();
		expect(result.leaksSecret).toBe(false);
		expect(result.isSignal).toBe(true);
	} finally {
		await browser.close();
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
