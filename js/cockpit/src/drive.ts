import { Duration } from "@moq/clock";
import type { Teleop, Twist } from "@moq/ros";
import { type Effect, Signal } from "@moq/signals";
import { button, message, node } from "./dom.js";
import type { View } from "./embed.js";

const keys = ["KeyW", "ArrowUp", "KeyS", "ArrowDown", "KeyA", "ArrowLeft", "KeyD", "ArrowRight"];

// The CLI's documented 0.2 m/s at 10 Hz. One radian/s at full steering lock.
export function motion(held: ReadonlySet<string>, pad?: Pick<Gamepad, "axes" | "buttons">): Twist {
	const down = (i: number) => Number(held.has(keys[i]) || held.has(keys[i + 1]));
	const stick = (i: number) => {
		const value = pad?.axes[i];
		return pad?.buttons[7]?.pressed && value !== undefined && Number.isFinite(value)
			? -Math.max(-1, Math.min(1, value))
			: 0;
	};
	const forward = held.size ? down(0) - down(2) : stick(1);
	const turn = held.size ? down(4) - down(6) : stick(0);
	return { linear: { x: forward * 0.2, y: 0, z: 0 }, angular: { x: 0, y: 0, z: turn } };
}

export function drive(scope: Effect, bar: HTMLElement, view: View) {
	const { robot, connection } = view;
	const status = node("span");
	const latency = node("small");
	const note = node("span", undefined, "note");
	note.setAttribute("role", "status");
	const session = new Signal<Teleop | undefined>(undefined);
	const held = new Set<string>();
	let claim: AbortController | undefined;
	let padIndex: number | undefined;
	let padReady = false;
	let gamepads = true;
	let releasing = false;
	let stopping = false;
	const reset = () => {
		held.clear();
		padIndex = undefined;
		padReady = false;
	};
	function open() {
		const handle = view.control();
		session.set(handle);
		return handle;
	}
	const fail = (error: unknown) => {
		note.textContent = message(error);
	};
	async function stop() {
		if (stopping) return;
		stopping = true;
		reset();
		claim?.abort();
		update();
		try {
			const previous = session.peek();
			const echo = view.estop();
			// Prevent unhandled rejection if a synchronous sync step throws before awaiting echo.
			echo.catch(() => {});
			if (previous?.status.peek() === "closed") {
				// Wait for the preempted close microtask so session tracks the new active handle immediately.
				await previous.close().catch(() => {});
			}
			if (!view.signal.aborted) session.set(view.control());
			await echo;
		} catch (error) {
			fail(error);
		} finally {
			stopping = false;
			if (!view.signal.aborted && session.peek()?.status.peek() === "closed") {
				session.set(undefined);
			}
			update();
		}
	}
	const take = button(
		"Take control",
		async () => {
			if (claim || releasing || stopping) return;
			const lease = robot.lease.peek();
			if (!lease) return;
			note.textContent = "";
			const request = new AbortController();
			claim = request;
			take.disabled = true;
			try {
				const handle = open();
				if (lease.estop) await handle.clearEstop({ signal: request.signal });
				else {
					await handle.claim({ expectedLeaseEpoch: lease.lease_epoch, signal: request.signal });
					if (!request.signal.aborted) {
						update();
						release.focus({ preventScroll: true });
					}
				}
			} catch (error) {
				if (!request.signal.aborted) fail(error);
			} finally {
				claim = undefined;
				update();
			}
		},
		"primary",
	);
	const release = button("Release", giveBack);
	async function giveBack() {
		if (releasing || stopping) return;
		reset();
		const handle = session.peek();
		if (!handle) return;
		releasing = true;
		try {
			// Let close observe a pending claim so it waits for the release echo.
			const closing = handle.close();
			claim?.abort();
			await closing;
		} catch (error) {
			fail(error);
		} finally {
			releasing = false;
			if (session.peek() === handle && handle.status.peek() === "closed") {
				session.set(undefined);
			}
			update();
		}
	}
	const emergency = button("■  E-stop  ·  Space", stop, "stop");
	const help = node("small", "Hold WASD / arrows or RT + left stick");
	bar.replaceChildren(status, latency, take, release, help, emergency, note);
	const active = () => session.peek()?.status.peek() === "active";
	function deepActiveElement(): Element | null {
		let current = document.activeElement;
		while (current?.shadowRoot?.activeElement) current = current.shadowRoot.activeElement;
		return current;
	}
	function editing(target: EventTarget | undefined) {
		return (
			(target instanceof HTMLInputElement &&
				!["range", "checkbox", "radio", "button", "submit", "reset"].includes(target.type)) ||
			target instanceof HTMLTextAreaElement ||
			target instanceof HTMLSelectElement ||
			(target instanceof HTMLElement && target.isContentEditable)
		);
	}
	function interactive(target: EventTarget | undefined): boolean {
		if (!(target instanceof Element)) return false;
		if (target === emergency) return false;
		return (
			editing(target) ||
			target instanceof HTMLButtonElement ||
			target instanceof HTMLInputElement ||
			target instanceof HTMLAnchorElement ||
			target instanceof HTMLDetailsElement ||
			target.tagName === "SUMMARY" ||
			target.closest("button, a[href], summary, input, textarea, select, [contenteditable]") !== null
		);
	}
	function spaceActive(target?: EventTarget): boolean {
		if (active() || claim || releasing || stopping) return true;
		return !interactive(target ?? deepActiveElement() ?? undefined);
	}
	function update() {
		const lease = robot.lease.peek();
		const handle = session.peek();
		const state = handle?.status.peek();
		const isActive = state === "active";
		if (!isActive) reset();
		help.hidden = !isActive;
		release.hidden = !isActive;
		take.hidden = isActive;
		take.textContent = lease?.estop ? "Clear E-stop" : "Take control";
		take.disabled = !lease || !!claim || releasing || stopping || (!!state && state !== "idle" && state !== "closed");
		emergency.textContent = spaceActive() ? "■  E-stop  ·  Space" : "■  E-stop";
		const owner = isActive ? `You · ${handle?.operator}` : lease?.owner ? `Owner ${lease.owner}` : "Unclaimed";
		status.textContent =
			stopping || state === "stopping"
				? "Stopping · awaiting echo"
				: !lease
					? "Lease unknown"
					: lease.estop
						? `E-stop acknowledged · rank ${lease.estop_rank}`
						: owner;
	}
	scope.run((effect) => {
		const handle = effect.get(session);
		if (handle) effect.get(handle.status);
		effect.get(robot.lease);
		update();
	});
	scope.run((effect) => {
		const rtt = effect.get(connection.probe)?.rtt ?? effect.get(connection.sample)?.rtt;
		latency.textContent = rtt ? `${Math.round(rtt.asMillis())} ms RTT` : "— ms RTT";
	});
	function lost() {
		if (active() || claim) stop();
	}
	scope.cleanup(() => claim?.abort());
	scope.event(window, "blur", lost);
	scope.event(window, "gamepaddisconnected", (event) => {
		if (event.gamepad.index === padIndex) lost();
	});
	function clearKeys() {
		if (!held.size) return;
		held.clear();
		send();
	}
	scope.event(window, "keydown", (event) => {
		const target = event.composedPath()[0];
		const local = target instanceof Node && target.getRootNode() === bar.getRootNode();
		if (event.metaKey || event.key === "Meta") clearKeys();
		if (event.code === "Space") {
			const controlling = active() || claim || releasing || stopping;
			if (controlling || (!event.ctrlKey && !event.metaKey && !event.altKey && !interactive(target))) {
				event.preventDefault();
				stop();
				return;
			}
		}
		if (
			!active() ||
			!keys.includes(event.code) ||
			!local ||
			event.ctrlKey ||
			event.metaKey ||
			event.altKey ||
			target instanceof HTMLInputElement ||
			editing(target)
		)
			return;
		event.preventDefault();
		if (!event.repeat && !held.has(event.code)) {
			held.add(event.code);
			send();
		}
	});
	scope.event(window, "keyup", (event) => {
		if (event.metaKey || event.key === "Meta") clearKeys();
		if (held.delete(event.code)) send();
	});
	// Focus moves within the shadow tree never reach window when both targets retarget to the host.
	const root = bar.getRootNode();
	scope.event(root, "focusin", (event) => {
		if (editing(event.composedPath()[0]) && (active() || claim)) void giveBack();
		update();
	});
	const scheduleUpdate = () =>
		queueMicrotask(() => {
			if (!scope.abort.aborted) update();
		});
	scope.event(root, "focusout", (event) => {
		if (!(event as FocusEvent).relatedTarget) scheduleUpdate();
	});
	scope.event(window, "focusin", (event) => {
		const target = event.composedPath()[0];
		if (!(target instanceof Node) || target.getRootNode() === root) return;
		if (editing(target) && (active() || claim)) void giveBack();
		else lost();
		update();
	});
	scope.event(window, "focusout", (event) => {
		if (!(event as FocusEvent).relatedTarget) scheduleUpdate();
	});
	function send() {
		const handle = session.peek();
		if (handle?.status.peek() !== "active") return;
		try {
			let pads: (Gamepad | null)[] = [];
			if (gamepads) {
				try {
					pads = navigator.getGamepads?.() ?? [];
				} catch (error) {
					if (!(error instanceof DOMException && error.name === "SecurityError")) throw error;
					gamepads = false;
				}
			}
			const pad = padIndex === undefined ? pads.find((p) => p?.connected && p.mapping === "standard") : pads[padIndex];
			if (padIndex !== undefined && !pad?.connected) return stop();
			if (pad) {
				padIndex = pad.index;
				// A held trigger on connect or claim can't start the robot.
				if (!pad.buttons[7]?.pressed) padReady = true;
			}
			handle.send(motion(held, padReady && pad ? pad : undefined));
		} catch (error) {
			fail(error);
			stop();
		}
	}
	scope.interval(send, Duration.millis(100));
}
