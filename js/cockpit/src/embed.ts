import type { Connection } from "@moq/net";
import type { Robot, Teleop } from "@moq/ros";

export interface Options {
	/** A borrowed connection takes precedence over url. */
	connection?: Connection;
	url?: URL | string;
	/** Robot path relative to the live connection and archive. */
	prefix?: string;
	/** Separate replay endpoint. Otherwise seek on the live connection. */
	archive?: URL | string;
	/** Authorized path relative to the connection, including prefix. */
	commandPath?: string;
}

/** One live or historical view. Aborted as soon as its owner pauses or replaces it. */
export interface View {
	readonly signal: AbortSignal;
	readonly connection: Connection;
	readonly robot: Robot;
	/** Robot clock in microseconds. Undefined at the live edge. */
	readonly fromTime?: bigint;
	/** Open the live command session on demand. No lease is taken. */
	control(): Teleop;
	/** Request a latched stop, even during release. Resolves on the robot echo. */
	estop(): Promise<void>;
}

/** Starts idle. Call play only while visible, and pause when hidden. */
export class Cockpit {
	readonly #options: Options;
	#current?: AbortController;
	#closed = false;
	#drained = Promise.resolve();

	constructor(options: Options) {
		this.#options = { ...options };
	}

	/** Returns undefined if superseded, including while the WASM is loading. */
	async play(fromTime?: bigint): Promise<View | undefined> {
		if (this.#closed) throw new Error("cockpit closed");
		if (fromTime !== undefined && (fromTime < 0n || fromTime > BigInt(Number.MAX_SAFE_INTEGER))) {
			throw new RangeError("invalid playback timestamp");
		}
		const previous = this.pause();
		const current = new AbortController();
		this.#current = current;
		const { signal } = current;
		const { prefix, commandPath, archive, connection: borrowed, url } = this.#options;
		const replay = fromTime !== undefined && archive !== undefined;
		const open = async () => {
			await previous;
			if (signal.aborted) return;
			const endpoint = replay ? archive : url;
			const owned = replay || !borrowed;
			if (owned && !endpoint) throw new Error("Set a robot URL or connection");
			const [{ Connection, Path }, { Robot }] = await Promise.all([import("@moq/net"), import("@moq/ros")]);
			if (signal.aborted) return;
			const connection = owned
				? new Connection({
						url: new URL(String(endpoint), typeof document === "undefined" ? undefined : document.baseURI),
					})
				: borrowed;
			let robot: Robot;
			try {
				robot = await Robot.connect({ connection, prefix });
			} catch (error) {
				if (owned) connection.close();
				throw error;
			}
			let teleop: Teleop | undefined;
			function control() {
				if (fromTime !== undefined) throw new Error("Playback is read-only");
				if (!teleop || teleop.status.peek() === "closed") {
					teleop = robot.teleop({
						commandPath: commandPath ?? Path.from(robot.prefix, ".ros/cmd", robot.operatorId),
					});
				}
				return teleop;
			}
			// A closing handle reserves its command path until the release echo.
			// Drain a queued dispatch before shutdown, leaving the bounded echo wait to Robot.close.
			let dispatch: Promise<{ echo: Promise<void> }> | undefined;
			const release = async () => {
				try {
					if (dispatch) await dispatch.catch(() => {});
					const status = teleop?.status.peek();
					if (status === "active" || status === "claiming" || status === "clearing") {
						void teleop?.estop().catch(() => {});
					}
				} finally {
					await robot.close().finally(() => {
						if (owned) connection.close();
					});
				}
			};
			if (signal.aborted) {
				await release();
				return;
			}
			// Let the SDK validate the grant and adopt its RPC identity before any calls.
			if (commandPath !== undefined && fromTime === undefined) {
				try {
					control();
				} catch (error) {
					await release();
					throw error;
				}
			}
			signal.addEventListener(
				"abort",
				() => {
					this.#drained = release();
				},
				{ once: true },
			);
			return {
				signal,
				robot,
				connection,
				fromTime,
				control() {
					signal.throwIfAborted();
					return control();
				},
				async estop() {
					signal.throwIfAborted();
					if (teleop?.status.peek() !== "closed") return control().estop();
					if (!dispatch) {
						const closing = teleop;
						const current = closing.close({ signal: AbortSignal.abort() }).then(() => {
							signal.throwIfAborted();
							return { echo: control().estop() };
						});
						dispatch = current;
						void current.finally(() => {
							if (dispatch === current) dispatch = undefined;
						});
					}
					return (await dispatch).echo;
				},
			};
		};
		const pending = open();
		this.#drained = pending.then(
			() => {},
			() => {},
		);
		return pending;
	}

	/** Immediately abort the view. Resolves after the lease and owned resources drain. */
	pause(): Promise<void> {
		this.#current?.abort();
		this.#current = undefined;
		return this.#drained;
	}

	close(): Promise<void> {
		this.#closed = true;
		return this.pause();
	}
}
