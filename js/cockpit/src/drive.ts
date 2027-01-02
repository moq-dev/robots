import { Duration } from "@moq/clock";
import type { Teleop, Twist } from "@moq/ros";
import { type Effect, type Getter, Signal } from "@moq/signals";
import { button, message, node } from "./dom.js";
import type { View } from "./embed.js";

const keys = ["KeyW", "ArrowUp", "KeyS", "ArrowDown", "KeyA", "ArrowLeft", "KeyD", "ArrowRight"];
const ZERO_TWIST: Twist = { linear: { x: 0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } };

type DriveTarget = Pick<View, "robot" | "connection" | "control" | "estop"> & {
	readonly teleop?: Getter<Teleop | undefined>;
};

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

export function drive(scope: Effect, bar: HTMLElement, view: DriveTarget, replay?: Getter<boolean>) {
	const { robot, connection } = view;
	const status = node("span");
	const latency = node("small");
	const note = node("span", undefined, "note");
	note.setAttribute("role", "status");
	const session = new Signal<Teleop | undefined>(view.teleop?.peek());
	const held = new Set<string>();
	// Keys held across a live <-> replay switch must be released before driving resumes.
	const staleKeys = new Set<string>();
	let claim: AbortController | undefined;
	let padIndex: number | undefined;
	let padReady = false;
	let gamepads = true;
	let releasing = false;
	let stopping = false;
	const inReplay = () => replay?.peek() ?? false;
	const reset = () => {
		held.clear();
		staleKeys.clear();
		padIndex = undefined;
		padReady = false;
	};
	if (view.teleop) {
		scope.watch(view.teleop, (handle) => {
			if (handle && handle !== session.peek()) session.set(handle);
		});
	}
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
			await view.estop();
		} catch (error) {
			fail(error);
		} finally {
			stopping = false;
			update();
		}
	}
	const take = button(
		"Take control",
		async () => {
			if (inReplay() || claim || releasing || stopping) return;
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
			update();
		}
	}
	const emergency = button("■  E-stop  ·  Space", stop, "stop");
	const help = node("small", "Hold WASD / arrows or RT + left stick");
	bar.replaceChildren(status, latency, take, release, help, emergency, note);
	function update() {
		const lease = robot.lease.peek();
		const handle = session.peek();
		const state = handle?.status.peek();
		const isActive = state === "active";
		const replaying = inReplay();
		if (!isActive) reset();
		help.hidden = !isActive || replaying;
		release.hidden = !isActive;
		take.hidden = isActive || replaying;
		take.textContent = lease?.estop ? "Clear E-stop" : "Take control";
		take.disabled =
			replaying || !lease || !!claim || releasing || stopping || (!!state && state !== "idle" && state !== "closed");
		const owner = isActive
			? replaying
				? `You · ${handle?.operator} · replay hold`
				: `You · ${handle?.operator}`
			: lease?.owner
				? `Owner ${lease.owner}`
				: "Unclaimed";
		status.textContent =
			stopping || state === "stopping"
				? "Stopping · awaiting echo"
				: !lease
					? "Lease unknown"
					: lease.estop
						? `E-stop acknowledged · rank ${lease.estop_rank}`
						: owner;
	}
	if (replay) {
		scope.cleanup(
			replay.subscribe((replaying) => {
				if (replaying) {
					for (const code of held) staleKeys.add(code);
					held.clear();
					padReady = false;
					claim?.abort();
					const handle = session.peek();
					if (handle?.status.peek() === "active") {
						try {
							handle.send(ZERO_TWIST);
						} catch (error) {
							fail(error);
							void stop();
						}
					}
				} else {
					padReady = false;
				}
				update();
			}),
		);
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
	const active = () => session.peek()?.status.peek() === "active";
	function lost() {
		if (active() || claim) stop();
	}
	scope.cleanup(() => claim?.abort());
	scope.event(window, "blur", lost);
	scope.event(window, "gamepaddisconnected", (event) => {
		if (event.gamepad.index === padIndex) lost();
	});
	function editing(target: EventTarget | undefined) {
		return (
			(target instanceof HTMLInputElement &&
				!["range", "checkbox", "radio", "button", "submit", "reset"].includes(target.type)) ||
			target instanceof HTMLTextAreaElement ||
			target instanceof HTMLSelectElement ||
			(target instanceof HTMLElement && target.isContentEditable)
		);
	}
	function clearKeys() {
		if (!held.size) return;
		held.clear();
		send();
	}
	scope.event(window, "keydown", (event) => {
		const target = event.composedPath()[0];
		const local = target instanceof Node && target.getRootNode() === bar.getRootNode();
		if (event.metaKey || event.key === "Meta") clearKeys();
		const interactiveForSpace =
			editing(target) ||
			(target instanceof HTMLInputElement && target.type !== "range") ||
			(target instanceof HTMLButtonElement && target !== emergency) ||
			target instanceof HTMLAnchorElement ||
			(target instanceof HTMLElement && (target.tagName === "SUMMARY" || target.tagName === "DETAILS"));
		const freeForSpace = !interactiveForSpace && robot.lease.peek() !== undefined;
		if (event.code === "Space" && (active() || claim || releasing || stopping || (local && freeForSpace))) {
			event.preventDefault();
			stop();
			return;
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
		if (inReplay()) {
			staleKeys.add(event.code);
			return;
		}
		event.preventDefault();
		if (!event.repeat && !staleKeys.has(event.code) && !held.has(event.code)) {
			held.add(event.code);
			send();
		}
	});
	scope.event(window, "keyup", (event) => {
		if (event.metaKey || event.key === "Meta") clearKeys();
		staleKeys.delete(event.code);
		if (held.delete(event.code)) send();
	});
	// Focus moves within the shadow tree never reach window when both targets retarget to the host.
	const root = bar.getRootNode();
	scope.event(root, "focusin", (event) => {
		if (editing(event.composedPath()[0]) && (active() || claim)) void giveBack();
	});
	scope.event(window, "focusin", (event) => {
		const target = event.composedPath()[0];
		if (!(target instanceof Node) || target.getRootNode() === root) return;
		if (editing(target) && (active() || claim)) void giveBack();
		else lost();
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
			if (inReplay()) {
				padReady = false;
				handle.send(ZERO_TWIST);
				return;
			}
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
