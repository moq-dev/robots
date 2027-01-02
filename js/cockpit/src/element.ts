/** Importing this module registers <moq-ros>. */
import type { Connection } from "@moq/net";
import { Effect, Signal } from "@moq/signals";
import { button, message, node } from "./dom.js";
import { drive } from "./drive.js";
import { Cockpit, type View } from "./embed.js";
import { scrubber } from "./scrubber.js";
import { type LiveControl, liveControls } from "./session.js";
import { style } from "./style.js";
import { Timeline } from "./timeline.js";

export class MoqRos extends HTMLElement {
	static observedAttributes = ["url", "prefix", "archive", "command-path", "paused", "hidden"];
	readonly #root = this.attachShadow({ mode: "open" });
	#connection?: Connection;
	#tokens?: readonly string[] | Signal<readonly string[]>;
	#tokensSignal?: Signal<readonly string[]>;
	#mount?: Effect;
	#cockpit?: Cockpit;
	#driveScope?: Effect;
	#driveControl?: LiveControl;
	#replay = new Signal(false);
	#visible = false;
	#away = false;
	#cursor?: bigint;
	#timeline?: Timeline;
	#topic = new Signal<string | undefined>(undefined);
	#status = node("span", "Idle");
	#content = node("div");
	#stage = node("div");
	#bar = node("footer");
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
	/** Reactive or array bearer tokens for owned connections; never reflected to HTML attributes. */
	get tokens() {
		return this.#tokens;
	}
	set tokens(value: readonly string[] | Signal<readonly string[]> | undefined) {
		if (value === this.#tokens) return;
		if (Array.isArray(value) && this.#tokensSignal) {
			this.#tokens = value;
			this.#tokensSignal.set(value);
			const live = this.#cockpit ? liveControls.get(this.#cockpit) : undefined;
			if (live?.connection.error.peek() !== undefined) this.#reset();
			return;
		}
		this.#tokens = value;
		this.#tokensSignal = Array.isArray(value) ? new Signal<readonly string[]>(value) : undefined;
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
		this.#driveScope?.close();
		this.#driveScope = undefined;
		this.#driveControl = undefined;
		this.#replay.set(false);
		if (this.#cockpit) this.#drained = Promise.all([this.#drained, this.#cockpit.close()]).then(() => {});
		this.#cockpit = undefined;
		this.#status.textContent = this.paused ? "Paused" : "Idle";
		this.#stage.replaceChildren();
		this.#bar.replaceChildren();
		this.#content.replaceChildren();
	}

	#sync() {
		if (!this.#mount || !this.#visible || this.paused || this.hidden || document.hidden || this.#away) {
			this.#stop();
			return;
		}
		if (this.#cockpit) return;
		const tokens = this.#tokensSignal ?? this.#tokens;
		const cockpit = new Cockpit({
			connection: this.connection,
			url: this.url,
			tokens,
			archive: this.archive || undefined,
			prefix: this.getAttribute("prefix") ?? "",
			commandPath: this.getAttribute("command-path") ?? undefined,
		});
		this.#cockpit = cockpit;
		this.#driveScope?.close();
		this.#driveScope = undefined;
		this.#driveControl = undefined;
		this.#bar.tabIndex = -1;
		this.#content.replaceChildren(this.#stage, this.#bar);
		this.#status.textContent = "Connecting…";
		void this.#drained.then(() => {
			if (cockpit === this.#cockpit) return this.#play(cockpit, this.#cursor);
		});
	}

	async #play(cockpit: Cockpit, fromTime?: bigint) {
		this.#timeline = undefined;
		this.#cursor = fromTime;
		// Enter replay hold synchronously so any held key or stick zeroes motion immediately.
		this.#replay.set(fromTime !== undefined);
		// Keep focus inside the shadow tree when replacing the stage so a scrubber or Live click
		// does not look like an external focus loss that triggers E-stop.
		if (this.#root.activeElement && this.#stage.contains(this.#root.activeElement)) {
			this.#bar.focus({ preventScroll: true });
		}
		this.#stage.replaceChildren();
		this.#status.textContent = fromTime === undefined ? "Connecting…" : "Seeking…";
		try {
			const view = await cockpit.play(fromTime);
			if (!view || view.signal.aborted) return;
			const live = liveControls.get(cockpit);
			if (live && live !== this.#driveControl) {
				this.#driveScope?.close();
				const driveScope = new Effect();
				this.#driveScope = driveScope;
				this.#driveControl = live;
				drive(driveScope, this.#bar, live, this.#replay);
			}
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
			this.#stage.replaceChildren(nav, main, drawer);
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
			this.#replay.set(false);
			this.#status.textContent = message(error);
			this.#stage.replaceChildren(button(fromTime === undefined ? "Retry" : "● Live", () => void this.#play(cockpit)));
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

declare global {
	interface HTMLElementTagNameMap {
		"moq-ros": MoqRos;
	}
}
if (!customElements.get("moq-ros")) customElements.define("moq-ros", MoqRos);
