import { expect, test } from "bun:test";
import { join } from "node:path";
import { TRACK } from "@moq/hang/catalog";
import { Snapshot } from "@moq/json";
import { Connection, Path, Time } from "@moq/net";
import { Robot } from "@moq/ros";
import type { Getter } from "@moq/signals";
import { chromium, type Page } from "playwright-core";
import { Rig } from "../../ros/test/rig.js";

async function until<T>(signal: Getter<T>, check: (value: T) => boolean) {
	while (!check(signal.peek())) await signal.changed();
}

/** Announce a camera whose catalog promises video. */
async function announce(connection: Connection, name: string) {
	await until(connection.origin, Boolean);
	const route = connection.origin.peek()?.route(Path.from(name));
	const info = { timescale: Time.Timescale.MICRO, maxAge: null };
	const video = route?.broadcast.createTrack("video", info);
	const track = route?.broadcast.createTrack(TRACK, info);
	if (!route || !video || !track) throw new Error("camera route failed");
	const catalog = new Snapshot.Producer({ track });
	catalog.update(
		{ video: { renditions: { video: { codec: "vp8", container: { kind: "raw" }, codedWidth: 64, codedHeight: 48 } } } },
		Time.Timestamp.fromMicros(0),
	);
	route.announce();
	return {
		video,
		close() {
			catalog.close();
			route.close();
		},
	};
}

async function camera(page: Page, connection: Connection, origin: number) {
	// Encode a green keyframe in Chromium. Send it over the real relay as a timed Hang rendition.
	const bytes = await page.evaluate(async () => {
		const canvas = new OffscreenCanvas(64, 48);
		const ctx = canvas.getContext("2d");
		if (!ctx) throw new Error("no canvas");
		ctx.fillStyle = "lime";
		ctx.fillRect(0, 0, 64, 48);
		let bytes: number[] = [];
		const encoder = new VideoEncoder({
			output: (chunk) => {
				const data = new Uint8Array(chunk.byteLength);
				chunk.copyTo(data);
				bytes = [...data];
			},
			error(error) {
				throw error;
			},
		});
		encoder.configure({ codec: "vp8", width: 64, height: 48 });
		const frame = new VideoFrame(canvas, { timestamp: 0 });
		encoder.encode(frame, { keyFrame: true });
		frame.close();
		await encoder.flush();
		encoder.close();
		return bytes;
	});
	const { video, close } = await announce(connection, "cam/front.hang");
	const payload = Uint8Array.from(bytes);
	// The bridge can start above PTS zero. Use its actual wall mapping.
	let stamp = Date.now() * 1000 - origin;
	const publish = () => {
		stamp += 100000;
		video.writeFrame({ payload, timestamp: Time.Timestamp.fromMicros(stamp) });
	};
	publish();
	const timer = setInterval(publish, 100);
	return {
		wanted: video.demand().wanted,
		close() {
			clearInterval(timer);
			close();
		},
	};
}

test("the packaged cockpit against moq-relay, moq-ros up and a ROS node", async () => {
	await using cleanup = new AsyncDisposableStack();
	const root = join(import.meta.dir, "../page");
	const server = Bun.serve({
		hostname: "127.0.0.1",
		port: 0,
		fetch(req) {
			const path = new URL(req.url).pathname;
			if (path !== "/" && !/^\/assets\/[\w.-]+$/.test(path)) return new Response(null, { status: 404 });
			return new Response(Bun.file(join(root, path === "/" ? "index.html" : path)));
		},
	});
	cleanup.defer(() => server.stop(true));
	const rig = await Rig.start();
	cleanup.defer(() => rig.stop());
	const connection = new Connection({ url: new URL(rig.url) });
	cleanup.defer(() => connection.close());
	const witness = await Robot.connect({ connection });
	cleanup.defer(() => witness.close());
	const browser = await chromium.launch({ executablePath: process.env.RIG_CHROME });
	cleanup.defer(() => browser.close());
	const page = await browser.newPage();
	page.setDefaultTimeout(7000);
	const log: string[] = [];
	const errors: string[] = [];
	page.on("console", (msg) => log.push(msg.text()));
	page.on("pageerror", (error) => errors.push(error.message));

	try {
		await page.goto(server.url.href);
		await until(witness.catalog, (c) => !!c?.clock);
		const origin = witness.catalog.peek()?.clock?.unix_origin_us;
		if (origin === undefined) throw new Error("missing clock");
		const host = page.locator("moq-ros");
		const button = (name: string) => host.getByRole("button", { name, exact: true });
		const topic = host.locator(".topics button").filter({ hasText: "/chatter" });
		const subscriptions = () =>
			log.filter((line) => line.includes("subscribe start") && line.includes("broadcast=ros track=t/"));
		await page.locator("#url").fill(rig.url);
		await page.getByText("Connect", { exact: true }).click();
		// An announced camera that never sends a frame must not stop telemetry replay.
		const silent = await announce(connection, "cam/silent.hang");
		cleanup.defer(() => silent.close());
		// Pick the topic once the silent player is mounted, so it can't start before the camera is found.
		await host.locator("nav input[type=range]").fill("0");
		await host.locator('moq-watch[mode="dvr"]').waitFor();
		await topic.click();
		await host.locator("aside pre").filter({ hasText: "hello" }).waitFor();
		await host.evaluate((el) => el.setAttribute("paused", ""));
		silent.close();
		await topic.waitFor({ state: "detached" });
		await host.evaluate((el) => {
			// A new endpoint clears the selected topic and the replay position.
			const url = el.getAttribute("url") ?? "";
			el.removeAttribute("url");
			el.setAttribute("url", url);
		});
		log.length = 0;
		const cam = await camera(page, connection, origin);
		cleanup.defer(() => cam.close());
		await until(witness.catalog, (c) => !!c?.actions.length);
		expect(await host.locator("main").count()).toBe(0);
		expect(cam.wanted.peek()).toBe(false);
		await host.evaluate((el) => el.removeAttribute("paused"));
		await topic.waitFor();
		await host.locator("figure small").filter({ hasText: "vp8" }).waitFor();
		await page.waitForFunction(() => {
			const canvas = document.querySelector("moq-ros")?.shadowRoot?.querySelector("moq-watch canvas");
			if (!(canvas instanceof HTMLCanvasElement)) return false;
			const ctx = new OffscreenCanvas(1, 1).getContext("2d");
			if (!ctx) return false;
			ctx.drawImage(canvas, 0, 0, 1, 1);
			return ctx.getImageData(0, 0, 1, 1).data[1] > 200;
		});
		expect(cam.wanted.peek()).toBe(true);
		expect(subscriptions()).toEqual([]);
		// Borrow a second handle to the pooled transport, then force the whole element offscreen.
		const loan = await host.locator("moq-watch").evaluateHandle((el) => {
			const borrowed = (el as HTMLElementTagNameMap["moq-watch"]).connection;
			const Handle = borrowed.constructor as typeof Connection;
			const connection = new Handle({ url: borrowed.url.peek() });
			const host = document.querySelector("moq-ros");
			if (!host) throw new Error("missing cockpit");
			host.style.transform = "translateY(200vh)";
			host.connection = connection;
			return connection;
		});
		await host.locator("main").waitFor({ state: "detached" });
		await until(cam.wanted, (v) => !v);
		await host.evaluate((el) => {
			(el as HTMLElement).style.transform = "";
		});
		await host.locator("figure small").filter({ hasText: "vp8" }).waitFor();
		expect(subscriptions()).toEqual([]);
		await topic.focus();
		await page.keyboard.press("Space");
		await host
			.locator("aside pre")
			.filter({ hasText: /"data": "hello \d+"/ })
			.waitFor();
		expect(subscriptions()).toHaveLength(1);
		await host.evaluate((el) => el.setAttribute("paused", ""));
		await until(cam.wanted, (v) => !v);
		await host.evaluate((el) => el.removeAttribute("paused"));
		await host.locator("aside pre").filter({ hasText: "hello" }).waitFor();
		await host.locator("nav input[type=range]").fill("0");
		await host.getByText(/Replay · read only/).waitFor();
		await host.locator('moq-watch[mode="dvr"]').waitFor();
		await host.locator("figure small").filter({ hasText: "vp8" }).waitFor();
		expect(await host.locator("footer button.primary:visible").count()).toBe(0);
		expect(await host.locator("footer button.stop:visible").count()).toBe(1);
		await host.locator("aside pre").filter({ hasText: "hello" }).waitFor();
		const time = host.locator("nav input[type=range]");
		const cursor = Number(await time.inputValue());
		expect(cursor).toBeGreaterThan(0);
		await host.evaluate((el) => el.setAttribute("paused", ""));
		await host.evaluate((el) => el.removeAttribute("paused"));
		await host.getByText(/Replay · read only/).waitFor();
		expect(Number(await time.inputValue())).toBeGreaterThanOrEqual(cursor);
		await button("● Live").click();
		await host.locator("aside pre").filter({ hasText: "hello" }).waitFor();
		await host.locator("summary").click();
		const select = host.locator("select");
		expect(witness.jsonSchema("std_srvs/srv/SetBool_Request")).toMatchObject({ required: ["data"] });
		await select.selectOption({ label: "Service · /arm" });
		expect(await button("Cancel").count()).toBe(0);
		await host.getByRole("checkbox").check();
		await button("Call service").click();
		await host.locator("details pre").filter({ hasText: "armed" }).waitFor();
		await select.selectOption({ label: "Action · /count" });
		await host.locator("details").getByRole("spinbutton").fill("1000000");
		await button("Send goal").click();
		await host.locator("details pre").filter({ hasText: "current" }).waitFor();
		await button("Cancel").click();
		await rig.until((events) => events.find((e) => e.cancel !== undefined));
		await host.locator("details pre").filter({ hasText: "Cancelled" }).waitFor();
		await host.locator("summary").click();
		await page.evaluate(() => {
			Object.defineProperty(navigator, "getGamepads", {
				value() {
					throw new DOMException("Gamepad denied", "SecurityError");
				},
			});
		});
		await button("Take control").click();
		await button("Release").waitFor();
		await page.keyboard.down("w");
		await rig.velocity(0.2);
		// Scrub to replay while holding W: motion drops to 0, lease stays open, E-stop stays live.
		await host.locator("nav input[type=range]").fill("0");
		await host.getByText(/Replay · read only/).waitFor();
		await rig.velocity(0);
		expect(witness.lease.peek()?.owner).not.toBe(0n);
		expect(witness.lease.peek()?.estop).toBe(false);
		expect(await host.locator("footer button.primary:visible").count()).toBe(0);
		expect(await host.locator("footer button.stop:visible").count()).toBe(1);
		// Return to live while W is still held: motion stays 0 until W is released and freshly pressed.
		await button("● Live").click();
		await host.getByText("● Live").first().waitFor();
		await rig.velocity(0);
		await page.keyboard.up("w");
		await page.keyboard.down("w");
		await rig.velocity(0.2);
		await page.keyboard.down("Meta");
		await rig.velocity(0);
		await page.keyboard.up("w");
		await page.keyboard.up("Meta");
		// Scrub to replay and trigger E-stop via Space: live robot latches E-stop.
		await host.locator("nav input[type=range]").fill("0");
		await host.getByText(/Replay · read only/).waitFor();
		await page.keyboard.press("Space");
		await host.getByText(/E-stop acknowledged/).waitFor();
		await until(witness.lease, (lease) => !!lease?.estop);
		await button("● Live").click();
		await button("Clear E-stop").click();
		await button("Take control").click();
		await button("Release").waitFor();
		await time.focus();
		await page.keyboard.press("Space");
		await host.getByText(/E-stop acknowledged/).waitFor();
		await button("Clear E-stop").click();
		await button("Take control").click();
		await button("Release").waitFor();
		await host.locator("nav input[type=number]").focus();
		await until(witness.lease, (lease) => lease?.owner === 0n && !lease.estop);
		await host.locator("footer button.primary:enabled").waitFor();
		await page.keyboard.press("Space");
		// Dispatch Space in the same turn as the click, before the claim can resolve.
		await button("Take control").evaluate((take) => {
			(take as HTMLButtonElement).click();
			take.dispatchEvent(new KeyboardEvent("keydown", { code: "Space", bubbles: true, composed: true }));
		});
		await host.getByText(/E-stop acknowledged/).waitFor();
		await button("Clear E-stop").click();
		await button("Take control").click();
		await button("Release").evaluate((release) => {
			(release as HTMLButtonElement).click();
			release.parentElement?.querySelector<HTMLButtonElement>(".stop")?.click();
		});
		await host.getByText(/E-stop acknowledged/).waitFor();
		await button("Clear E-stop").click();
		await button("Take control").click();
		await button("Release").waitFor();
		await until(witness.lease, (l) => !!l?.owner && !l.estop);
		// Remove the cockpit while driving. A previous stop must not count.
		await page.keyboard.down("s");
		await rig.velocity(-0.2);
		await host.evaluate((el) => el.remove());
		await until(witness.lease, (l) => !!l?.estop);
		await until(cam.wanted, (v) => !v);
		await rig.velocity(0);
		expect(
			await loan.evaluate((connection) => {
				const open = connection.enabled.peek() && !!connection.origin.peek();
				connection.close();
				return open;
			}),
		).toBe(true);
		expect(errors).toEqual([]);
	} catch (error) {
		console.error(
			errors,
			log.slice(-35),
			await page.locator("moq-ros").evaluateAll((els) => els[0]?.shadowRoot?.textContent?.slice(-600)),
		);
		throw error;
	}
}, 30000);
