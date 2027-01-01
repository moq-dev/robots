/** Importing this module registers <moq-ros>. */
import type { Connection } from "@moq/net";
import { Effect, Signal } from "@moq/signals";
import { button, message, node } from "./dom.js";
import { drive } from "./drive.js";
import { Cockpit, type View } from "./embed.js";
import { style } from "./style.js";
import { Timeline } from "./timeline.js";

export class MoqRos extends HTMLElement {
	static observedAttributes = ["url", "prefix", "archive", "command-path", "paused", "hidden"];
	readonly #root = this.attachShadow({ mode: "open" });
	#connection?: Connection;
	#mount?: Effect;
	#cockpit?: Cockpit;
	#visible = false;
	#away = false;
	#cursor?: bigint;
	#timeline?: Timeline;
	#topic = new Signal<string | undefined>(undefined);
	#status = node("span", "Idle");
	#content = node("div");
	#drained = Promise.resolve();

	constructor() {
		super();
		const card = node("article");
		const header = node("header");
		this.#status.setAttribute("role", "status");
		header.append(node("strong", "ROS COCKPIT"), this.#status);
		card.append(header, this.#content);
		this.#root.append(node("style", style), card);
	}

	get connection() {
		return this.#connection;
	}
	set connection(value: Connection | undefined) {
		if (value === this.#connection) return;
		this.#connection = value;
		this.#reset();
	}
	get paused() {
		return this.hasAttribute("paused");
	}
	set paused(value: boolean) {
		this.toggleAttribute("paused", value);
	}
	get url() {
		return this.getAttribute("url") ?? "";
	}
	set url(value: string) {
		this.setAttribute("url", value);
	}
	get archive() {
		return this.getAttribute("archive") ?? "";
	}
	set archive(value: string) {
		this.setAttribute("archive", value);
	}

	connectedCallback() {
		const mount = new Effect();
		this.#mount = mount;
		const observer = new IntersectionObserver((entries) => {
			if (mount.abort.aborted) return;
			this.#visible = entries.at(-1)?.isIntersecting ?? false;
			this.#sync();
		});
		observer.observe(this);
		mount.cleanup(() => observer.disconnect());
		mount.event(document, "visibilitychange", () => this.#sync());
		mount.event(window, "pagehide", () => {
			this.#away = true;
			this.#sync();
		});
		mount.event(window, "pageshow", () => {
			this.#away = false;
			this.#sync();
		});
	}

	disconnectedCallback() {
		this.#mount?.close();
		this.#mount = undefined;
		this.#visible = false;
		this.#away = false;
		this.#stop();
	}

	attributeChangedCallback(name: string, before: string | null, after: string | null) {
		if (before === after) return;
		if (name === "paused" || name === "hidden") this.#sync();
		else this.#reset();
	}

	#reset() {
		this.#stop();
		this.#topic.set(undefined);
		this.#cursor = undefined;
		this.#sync();
	}

	#stop() {
		if (this.#timeline) this.#cursor = this.#timeline.now();
		this.#timeline = undefined;
		if (this.#cockpit) this.#drained = Promise.all([this.#drained, this.#cockpit.close()]).then(() => {});
		this.#cockpit = undefined;
		this.#status.textContent = this.paused ? "Paused" : "Idle";
		this.#content.replaceChildren();
	}

	#sync() {
		if (!this.#mount || !this.#visible || this.paused || this.hidden || document.hidden || this.#away) {
			this.#stop();
			return;
		}
		if (this.#cockpit) return;
		const cockpit = new Cockpit({
			connection: this.connection,
			url: this.url,
			archive: this.archive || undefined,
			prefix: this.getAttribute("prefix") ?? "",
			commandPath: this.getAttribute("command-path") ?? undefined,
		});
		this.#cockpit = cockpit;
		this.#status.textContent = "Connecting…";
		void this.#drained.then(() => {
			if (cockpit === this.#cockpit) return this.#play(cockpit, this.#cursor);
		});
	}

	async #play(cockpit: Cockpit, fromTime?: bigint) {
		this.#timeline = undefined;
		this.#cursor = fromTime;
		this.#content.replaceChildren();
		this.#status.textContent = fromTime === undefined ? "Connecting…" : "Seeking…";
		try {
			const view = await cockpit.play(fromTime);
			if (!view || view.signal.aborted) return;
			const scope = new Effect();
			view.signal.addEventListener("abort", () => scope.close(), { once: true });
			const seek = (time?: bigint) => {
				if (!view.signal.aborted) void this.#play(cockpit, time);
			};
			const timeline = new Timeline(fromTime);
			this.#timeline = timeline;
			const nav = scrubber(scope, view, timeline, seek);
			const main = node("main");
			const grid = node("div", undefined, "grid");
			const aside = node("aside");
			main.append(grid, aside);
			const drawer = node("details");
			drawer.append(node("summary", "Services & actions"));
			const bar = node("footer");
			this.#content.replaceChildren(nav, main, drawer, bar);
			scope.run((effect) => {
				const error = effect.get(view.connection.error) ?? effect.get(view.robot.error);
				const mode = fromTime === undefined ? "● Live" : "◷ Replay · read only";
				this.#status.textContent = error
					? message(error)
					: effect.get(view.robot.catalog)
						? mode
						: "Waiting for catalog…";
			});
			let loading = false;
			scope.watch(view.robot.cameras, (list) => {
				if (loading || !list.length) return;
				loading = true;
				const loaded = timeline.waitForVideo();
				void import("./cameras.js")
					.then(({ cameras }) => {
						if (!scope.abort.aborted) cameras(scope, grid, view, timeline);
					})
					.catch((error) => {
						if (!scope.abort.aborted) grid.textContent = message(error);
					})
					.finally(loaded);
			});
			explorer(scope, aside, view, timeline, this.#topic);
			drawer.hidden = fromTime !== undefined;
			if (fromTime === undefined) {
				drive(scope, bar, view);
				const body = node("div");
				drawer.append(body);
				let close: (() => void) | undefined;
				scope.event(drawer, "toggle", () => {
					close?.();
					body.replaceChildren();
					if (!drawer.open) return;
					close = scope.run((effect) => {
						void import("./forms.js")
							.then((module) => {
								if (!effect.abort.aborted) module.drawer(effect, body, view.robot);
							})
							.catch((error) => {
								if (!effect.abort.aborted) body.textContent = message(error);
							});
					});
				});
			}
		} catch (error) {
			if (cockpit !== this.#cockpit) return;
			this.#cursor = undefined;
			this.#status.textContent = message(error);
			this.#content.replaceChildren(
				button(fromTime === undefined ? "Retry" : "● Live", () => void this.#play(cockpit)),
			);
		}
	}
}

function explorer(
	scope: Effect,
	aside: HTMLElement,
	view: View,
	timeline: Timeline,
	topic: Signal<string | undefined>,
) {
	const list = node("div", undefined, "topics");
	const output = node("div");
	const title = node("h2");
	aside.append(title, list, output);
	scope.run((effect) => {
		const topics = effect.get(view.robot.catalog)?.topics ?? [];
		title.textContent = `Topics · ${topics.length}`;
		const buttons = topics.map(({ name, type_name }) => {
			const item = button(name, () => topic.set(topic.peek() === name ? undefined : name));
			item.append(node("small", type_name));
			return item;
		});
		list.replaceChildren(...buttons);
		effect.watch(topic, (selected) => {
			buttons.forEach((button, i) => void button.setAttribute("aria-pressed", String(topics[i].name === selected)));
		});
	});
	scope.run((effect) => {
		const name = effect.get(topic);
		output.replaceChildren();
		if (!name) return;
		output.textContent = `Waiting for ${name}…`;
		void import("./topics.js")
			.then(({ inspect }) => {
				if (!effect.abort.aborted) inspect(effect, output, view, name, timeline);
			})
			.catch((error) => {
				if (!effect.abort.aborted) output.textContent = message(error);
			});
	});
}

function scrubber(scope: Effect, view: View, timeline: Timeline, seek: (time?: bigint) => void) {
	const nav = node("nav");
	const slider = node("input");
	slider.type = "range";
	slider.min = "0";
	slider.step = "0.001";
	slider.setAttribute("aria-label", "Robot time in seconds");
	const live = button("● Live", () => seek());
	const readout = node("input");
	readout.type = "number";
	readout.min = "0";
	readout.max = String(Math.floor(Number.MAX_SAFE_INTEGER / 1e6));
	readout.step = "any";
	readout.placeholder = "Time";
	readout.setAttribute("aria-label", "Seek to robot time in seconds");
	scope.event(readout, "change", () => {
		if (readout.value && readout.reportValidity()) seek(BigInt(Math.round(readout.valueAsNumber * 1e6)));
	});
	nav.append(readout, "s", slider, live);
	let editing = false;
	scope.event(slider, "input", () => {
		editing = true;
		readout.value = slider.value;
	});
	scope.event(slider, "change", () => seek(BigInt(Math.round(slider.valueAsNumber * 1e6))));
	const update = (now: number) => {
		timeline.advance(now);
		if (!editing) {
			const origin = view.robot.catalog.peek()?.clock?.unix_origin_us;
			const edge = origin === undefined ? 0 : Math.max(0, (Date.now() * 1000 - origin) / 1e6);
			const cursor = timeline.now();
			const value = cursor === undefined ? edge : Number(cursor) / 1e6;
			slider.max = String(Math.max(value, edge));
			slider.disabled = !edge;
			slider.value = String(value);
			if (!readout.matches(":focus")) readout.value = edge || cursor !== undefined ? value.toFixed(1) : "";
			live.disabled = cursor === undefined;
		}
		scope.animate(update);
	};
	update(performance.now());
	return nav;
}

declare global {
	interface HTMLElementTagNameMap {
		"moq-ros": MoqRos;
	}
}
if (!customElements.get("moq-ros")) customElements.define("moq-ros", MoqRos);
