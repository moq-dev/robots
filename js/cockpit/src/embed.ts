import type { Connection } from "@moq/net";
import type { Robot, Teleop } from "@moq/ros";
import { Signal } from "@moq/signals";
import { type LiveControl, liveControls } from "./session.js";

export interface Options {
	/** A borrowed connection takes precedence over url. */
	connection?: Connection;
	url?: URL | string;
	/** Credentials for owned connections. Pass a Signal to rotate tokens in band without reconnecting. */
	tokens?: readonly string[] | Signal<readonly string[]>;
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
	/** Request a latched stop, even during release or replay. Resolves on the robot echo. */
	estop(): Promise<void>;
}

interface ArchiveSession {
	readonly href: string;
	readonly connection: Connection;
	readonly robot: Robot;
}

interface LiveSession extends LiveControl {
	readonly owned: boolean;
	readonly abort: AbortController;
	commandPathValidated: boolean;
	release(): Promise<void>;
}

function isDeadConnection(connection: Connection): boolean {
	return connection.error.peek() !== undefined || connection.closed.peek() !== undefined;
}

function resolveUrl(value: URL | string): URL {
	return new URL(String(value), typeof document === "undefined" ? undefined : document.baseURI);
}

function sameOrigin(a: URL, b: URL): boolean {
	if (a.protocol !== b.protocol || a.host === "" || b.host === "") return false;
	if (a.origin !== "null" && b.origin !== "null") return a.origin === b.origin;
	return a.host.toLowerCase() === b.host.toLowerCase();
}

/** Starts idle. Call play only while visible, and pause when hidden. */
export class Cockpit {
	readonly #options: Options;
	#current?: AbortController;
	#live?: LiveSession;
	#archive?: ArchiveSession;
	#closed = false;
	#drained = Promise.resolve();
	#serial = Promise.resolve();

	constructor(options: Options) {
		this.#options = { ...options };
	}

	/** Returns undefined if superseded, including while the WASM is loading. */
	async play(fromTime?: bigint): Promise<View | undefined> {
		if (this.#closed) throw new Error("cockpit closed");
		if (fromTime !== undefined && (fromTime < 0n || fromTime > BigInt(Number.MAX_SAFE_INTEGER))) {
			throw new RangeError("invalid playback timestamp");
		}
		this.#current?.abort();
		const current = new AbortController();
		this.#current = current;
		const { signal } = current;
		const { prefix, commandPath, archive, connection: borrowed, url, tokens } = this.#options;
		const previous = this.#serial;
		const drained = this.#drained;
		const open = async (): Promise<View | undefined> => {
			await previous;
			await drained;
			if (signal.aborted) return;
			const liveUrl = borrowed ? borrowed.url.peek() : url ? resolveUrl(url) : undefined;
			const archiveUrl = archive !== undefined ? resolveUrl(archive) : undefined;
			const sameEndpoint = archiveUrl === undefined || (liveUrl !== undefined && archiveUrl.href === liveUrl.href);
			const separateArchive = fromTime !== undefined && archiveUrl !== undefined && !sameEndpoint;
			if (!separateArchive && !borrowed && !url) throw new Error("Set a robot URL or connection");
			const [{ Connection, Path }, { Robot }] = await Promise.all([import("@moq/net"), import("@moq/ros")]);
			if (signal.aborted) return;

			const openConnection = (target: URL, allowTokens: boolean) =>
				new Connection({ url: target, ...(allowTokens && tokens !== undefined ? { tokens } : {}) });

			const closeArchive = async () => {
				const existing = this.#archive;
				if (!existing) return;
				this.#archive = undefined;
				await existing.robot.close().finally(() => existing.connection.close());
			};

			// Keep the live connection, robot, and teleop session warm across live<->replay scrubbing,
			// but replace an owned session whose connection failed or closed so retries can recover.
			let live = this.#live;
			if (live?.owned && isDeadConnection(live.connection)) {
				liveControls.delete(this);
				this.#live = undefined;
				await live.release();
				live = undefined;
				if (signal.aborted) return;
			}
			if (!live && (borrowed || url)) {
				const owned = !borrowed;
				const connection = borrowed ?? openConnection(resolveUrl(url ?? ""), true);
				let robot: Robot;
				try {
					robot = await Robot.connect({ connection, prefix });
				} catch (error) {
					if (owned) connection.close();
					throw error;
				}
				const abort = new AbortController();
				const teleopSignal = new Signal<Teleop | undefined>(undefined);
				let teleop: Teleop | undefined;
				function control() {
					if (!teleop || teleop.status.peek() === "closed") {
						teleop = robot.teleop({
							commandPath: commandPath ?? Path.from(robot.prefix, ".ros/cmd", robot.operatorId),
						});
						teleopSignal.set(teleop);
					}
					return teleop;
				}
				// A closing handle reserves its command path until the release echo.
				// Drain a queued dispatch before shutdown, leaving the bounded echo wait to Robot.close.
				let dispatch: Promise<{ echo: Promise<void> }> | undefined;
				const release = async () => {
					abort.abort();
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
				live = {
					signal: abort.signal,
					abort,
					owned,
					commandPathValidated: false,
					connection,
					robot,
					teleop: teleopSignal,
					control() {
						abort.signal.throwIfAborted();
						return control();
					},
					async estop() {
						abort.signal.throwIfAborted();
						if (teleop?.status.peek() !== "closed") return control().estop();
						dispatch ??= teleop.close().then(() => ({ echo: control().estop() }));
						try {
							return (await dispatch).echo;
						} finally {
							dispatch = undefined;
						}
					},
					release,
				};
				this.#live = live;
				liveControls.set(this, live);
				if (signal.aborted) return;
			}

			// Let the SDK validate the grant and adopt its RPC identity once per live session.
			if (live && commandPath !== undefined && !live.commandPathValidated && fromTime === undefined) {
				try {
					live.control();
					live.commandPathValidated = true;
				} catch (error) {
					liveControls.delete(this);
					this.#live = undefined;
					await live.release();
					throw error;
				}
			}

			let viewConnection: Connection;
			let viewRobot: Robot;
			if (separateArchive) {
				let arch = this.#archive;
				if (!arch || arch.href !== archiveUrl.href || isDeadConnection(arch.connection)) {
					await closeArchive();
					if (signal.aborted) return;
					const archiveConnection = openConnection(
						archiveUrl,
						liveUrl !== undefined && sameOrigin(liveUrl, archiveUrl),
					);
					let archiveRobot: Robot;
					try {
						archiveRobot = await Robot.connect({ connection: archiveConnection, prefix });
					} catch (error) {
						archiveConnection.close();
						throw error;
					}
					arch = { href: archiveUrl.href, connection: archiveConnection, robot: archiveRobot };
					this.#archive = arch;
					if (signal.aborted) return;
				}
				viewConnection = arch.connection;
				viewRobot = arch.robot;
			} else {
				await closeArchive();
				if (signal.aborted || !live) return;
				viewConnection = live.connection;
				viewRobot = live.robot;
			}

			return {
				signal,
				robot: viewRobot,
				connection: viewConnection,
				fromTime,
				control() {
					signal.throwIfAborted();
					if (fromTime !== undefined) throw new Error("Playback is read-only");
					if (!live) throw new Error("No live robot connection");
					return live.control();
				},
				async estop() {
					if (!live) throw new Error("No live robot connection");
					return live.estop();
				},
			};
		};
		const pending = open();
		this.#serial = pending.then(
			() => {},
			() => {},
		);
		return pending;
	}

	/** Immediately abort the view and live session. Resolves after the lease and owned resources drain. */
	pause(): Promise<void> {
		this.#current?.abort();
		this.#current = undefined;
		const live = this.#live;
		live?.abort.abort();
		this.#live = undefined;
		liveControls.delete(this);
		const prev = this.#serial;
		const prevDrain = this.#drained;
		const drain = async () => {
			await prevDrain;
			await prev;
			const archive = this.#archive;
			this.#archive = undefined;
			const liveAfter = this.#live;
			this.#live = undefined;
			liveControls.delete(this);
			await Promise.all([
				archive ? archive.robot.close().finally(() => archive.connection.close()) : Promise.resolve(),
				live ? live.release() : Promise.resolve(),
				liveAfter && liveAfter !== live ? liveAfter.release() : Promise.resolve(),
			]);
		};
		this.#drained = drain();
		return this.#drained;
	}

	close(): Promise<void> {
		this.#closed = true;
		return this.pause();
	}
}
