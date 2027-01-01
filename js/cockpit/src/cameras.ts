import "@moq/watch/element";
import { Duration } from "@moq/clock";
import { Path } from "@moq/net";
import { Effect } from "@moq/signals";
import { message, node } from "./dom.js";
import type { View } from "./embed.js";
import type { Timeline } from "./timeline.js";

export function cameras(scope: Effect, grid: HTMLElement, view: View, timeline: Timeline) {
	const tiles = new Map<string, HTMLElement>();
	const active = new Map<HTMLElement, Effect>();
	const pending = new Map<HTMLElement, () => void>();
	function positioned(tile: HTMLElement) {
		pending.get(tile)?.();
		pending.delete(tile);
	}
	const observer = new IntersectionObserver((entries) => {
		for (const { target, isIntersecting } of entries) {
			const tile = target as HTMLElement;
			positioned(tile);
			if (!isIntersecting || !grid.contains(tile)) {
				active.get(tile)?.close();
				active.delete(tile);
			} else if (!active.has(tile)) {
				const effect = new Effect();
				tile.querySelector("small")?.remove();
				try {
					mount(effect, tile, view, timeline);
					active.set(tile, effect);
				} catch (error) {
					effect.close();
					tile.append(node("small", message(error)));
				}
			}
		}
	});
	scope.cleanup(() => {
		observer.disconnect();
		for (const effect of active.values()) effect.close();
		grid.replaceChildren();
	});
	scope.watch(view.robot.cameras, (list) => {
		const paths = new Set<string>();
		for (const { name, path } of list) {
			if (!path.endsWith(".hang")) continue;
			paths.add(path);
			if (tiles.has(path)) continue;
			const tile = node("figure");
			tile.dataset.path = path;
			tile.append(node("figcaption", name));
			tiles.set(path, tile);
			grid.append(tile);
			pending.set(tile, timeline.waitForVideo());
			observer.observe(tile);
		}
		for (const [path, tile] of tiles) {
			if (paths.has(path)) continue;
			observer.unobserve(tile);
			positioned(tile);
			active.get(tile)?.close();
			active.delete(tile);
			tile.remove();
			tiles.delete(path);
		}
	});
}

function mount(scope: Effect, tile: HTMLElement, { connection, robot, fromTime }: View, timeline: Timeline) {
	const path = Path.from(tile.dataset.path ?? "");
	const watch = node("moq-watch");
	const hud = node("small");
	scope.cleanup(() => {
		watch.close();
		watch.remove();
		hud.remove();
	});
	watch.name = path;
	watch.connection = connection;
	watch.muted = true;
	watch.setAttribute("visible", "20%");
	watch.append(node("canvas"));
	if (fromTime !== undefined) {
		watch.mode = "dvr";
		const seek = (time: bigint) => watch.seek(Duration.micros(Number(time)));
		seek(timeline.now() ?? fromTime);
		scope.cleanup(
			timeline.follow({
				read: () => {
					const status = broadcast.out.status.peek();
					if (status === "offline" || status === "unsupported" || status === "error" || failure()) return "offline";
					return watch.sync.now()?.asMicros();
				},
				progress: () =>
					Number(broadcast.out.status.peek() === "live") +
					Number(video.source.out.config.peek() !== undefined) +
					(video.out.stats.peek()?.bytes ?? 0),
				hold: (paused) => {
					if (watch.paused !== paused) watch.paused = paused;
				},
				seek,
			}),
		);
	}
	tile.append(watch, hud);
	const { video, renderer, broadcast } = watch;
	let last = performance.now();
	let bytes = 0;
	let bitrate = "— kb/s";
	scope.interval(() => {
		const now = performance.now();
		if (now <= last) return;
		const next = video.out.stats.peek()?.bytes ?? 0;
		bitrate = `${Math.round((Math.max(0, next - bytes) * 8) / (now - last))} kb/s`;
		last = now;
		bytes = next;
		update();
	}, Duration.secs(1));
	function failure() {
		return (
			broadcast.out.error.peek() ?? video.source.out.error.peek() ?? video.out.error.peek() ?? renderer.out.error.peek()
		);
	}
	function update() {
		const error = failure();
		const config = video.source.out.config.peek();
		const size = video.out.display.peek();
		const pts = renderer.out.timestamp.peek();
		const origin = robot.catalog.peek()?.clock?.unix_origin_us;
		const latency = pts && origin !== undefined ? Math.round(Date.now() - (origin + pts.asMicros()) / 1000) : undefined;
		const time =
			fromTime !== undefined
				? pts
					? `${pts.asSecs().toFixed(2)} s`
					: "Seeking"
				: latency === undefined || latency < 0
					? "— ms"
					: `${latency} ms`;
		hud.textContent = error
			? message(error)
			: !size || !config
				? broadcast.out.status.peek()
				: [config.codec, `${size.width}×${size.height}`, bitrate, time].join("  ·  ");
	}
	scope.watch(renderer.out.timestamp, update);
}
