// Reuse the cockpit test dependency and pinned Chromium. Serve the SDK
// bundle and its generated WASM from a loopback origin inside Playwright.
const { chromium } = await import(Bun.resolveSync("playwright-core", `${import.meta.dir}/../js/cockpit`));
const bundle = await Bun.build({ entrypoints: ["tests/zenoh_client.mjs"], target: "browser" });
if (!bundle.success) throw new AggregateError(bundle.logs);
const server = Bun.serve({
	hostname: "127.0.0.1",
	port: 0,
	fetch(request) {
		const path = new URL(request.url).pathname;
		if (path === "/") return new Response("<!doctype html>", { headers: { "content-type": "text/html" } });
		if (path === "/client.js")
			return new Response(bundle.outputs[0], { headers: { "content-type": "text/javascript" } });
		if (/^\/ros_(schema|cdr|bridge)\/index\.wasm$/.test(path)) {
			return new Response(Bun.file(`js/ros/dist/core${path}`));
		}
		return new Response(null, { status: 404 });
	},
});
let browser;
try {
	browser = await chromium.launch({ executablePath: process.env.RIG_CHROME });
	const page = await browser.newPage();
	page.on("console", (msg) => {
		if (msg.type() !== "debug") console.log(msg.text());
	});
	page.on("pageerror", (error) => console.error(error));
	await page.goto(server.url.href);
	await page.evaluate(async (url) => (await import("/client.js")).checkRobot(url), process.argv[2]);
} finally {
	server.stop(true);
	await browser?.close();
}
