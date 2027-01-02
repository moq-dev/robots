import "@moq/watch/element";
import { Duration } from "@moq/clock";
import { Path } from "@moq/net";
import { Effect, type Getter } from "@moq/signals";
import { message, node } from "./dom.js";
import type { View } from "./embed.js";
import type { Timeline } from "./timeline.js";

const HUD_INTERVAL = Duration.millis(250);
const BITRATE_INTERVAL_MS = 1000;

export interface CameraHudSource {
	readonly broadcast: {
		readonly out: {
			readonly error: Getter<unknown>;
			readonly status: Getter<string>;
		};
	};
	readonly video: {
		readonly source: {
			readonly out: {
				readonly error: Getter<unknown>;
				readonly config: Getter<{ readonly codec: string } | undefined>;
			};
		};
		readonly out: {
			readonly error: Getter<unknown>;
			readonly display: Getter<{ readonly width: number; readonly height: number } | undefined>;
			readonly stats: Getter<{ readonly bytes: number } | undefined>;
		};
	};
	readonly renderer: {
		readonly out: {
			readonly error: Getter<unknown>;
			readonly timestamp: Getter<{ asMicros(): number; asSecs(): number } | undefined>;
		};
	};
	readonly catalog: Getter<{ readonly clock?: { readonly unix_origin_us: number } } | undefined>;
}

export function cameraHud(
	scope: Effect,
	hud: Pick<HTMLElement, "textContent">,
	source: CameraHudSource,
	fromTime?: bigint,
	clocks: { monotonic?: () => number; wall?: () => number } = {},
) {
	const { broadcast, video, renderer, catalog } = source;
	const monotonic = clocks.monotonic ?? (() => performance.now());
	const wall = clocks.wall ?? (() => Date.now());
	let lastBitrateAt = monotonic();
	let bytes = 0;
	let bitrate = "— kb/s";
	let lastText = "";
	let lastFrameAt: number | undefined;

	// Record each painted frame's arrival wall-clock time without touching the DOM so the 4 Hz
	// HUD reports true frame latency instead of adding up to one frame interval of sampling jitter.
	scope.watch(renderer.out.timestamp, (pts) => {
		lastFrameAt = pts ? wall() : undefined;
	});

	function render(
		error: unknown,
		config: { readonly codec: string } | undefined,
		size: { readonly width: number; readonly height: number } | undefined,
		status: string,
	) {
		let next: string;
		if (error) {
			next = message(error);
		} else if (!size || !config) {
			next = status;
		} else {
			const pts = renderer.out.timestamp.peek();
			const origin = catalog.peek()?.clock?.unix_origin_us;
			const now = wall();
			const sampleAt = lastFrameAt !== undefined && now - lastFrameAt < BITRATE_INTERVAL_MS ? lastFrameAt : now;
			const latency = pts && origin !== undefined ? Math.round(sampleAt - (origin + pts.asMicros()) / 1000) : undefined;
			const time =
				fromTime !== undefined
					? pts
						? `${pts.asSecs().toFixed(2)} s`
						: "Seeking"
					: latency === undefined || latency < 0
						? "— ms"
						: `${latency} ms`;
			next = `${config.codec}  ·  ${size.width}×${size.height}  ·  ${bitrate}  ·  ${time}`;
		}
		if (next !== lastText) {
			hud.textContent = next;
			lastText = next;
		}
	}

	// React immediately to errors, connection status, codec config, and display resolution,
	// without subscribing to per-frame renderer timestamps (30-60 Hz per camera).
	scope.run((effect) => {
		const error =
			effect.get(broadcast.out.error) ??
			effect.get(video.source.out.error) ??
			effect.get(video.out.error) ??
			effect.get(renderer.out.error);
		if (error) {
			render(error, undefined, undefined, "");
			return;
		}
		const config = effect.get(video.source.out.config);
		const size = effect.get(video.out.display);
		const status = !size || !config ? effect.get(broadcast.out.status) : "";
		render(undefined, config, size, status);
	});

	// Refresh time/latency at 4 Hz and bitrate once a second; identical HUD strings skip DOM writes.
	scope.interval(() => {
		const now = monotonic();
		if (now - lastBitrateAt >= BITRATE_INTERVAL_MS) {
			const next = video.out.stats.peek()?.bytes ?? 0;
			bitrate = `${Math.round((Math.max(0, next - bytes) * 8) / (now - lastBitrateAt))} kb/s`;
			lastBitrateAt = now;
			bytes = next;
		}
		const error =
			broadcast.out.error.peek() ??
			video.source.out.error.peek() ??
			video.out.error.peek() ??
			renderer.out.error.peek();
		const config = video.source.out.config.peek();
		const size = video.out.display.peek();
		render(error, config, size, broadcast.out.status.peek());
	}, HUD_INTERVAL);
}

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
	function failure() {
		return (
			broadcast.out.error.peek() ?? video.source.out.error.peek() ?? video.out.error.peek() ?? renderer.out.error.peek()
		);
	}
	cameraHud(scope, hud, { broadcast, video, renderer, catalog: robot.catalog }, fromTime);
}
