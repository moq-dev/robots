interface Player {
	/** Undefined while buffering, offline when no clock can arrive. */
	read(): number | "offline" | undefined;
	/** Grows as startup advances and media arrives. */
	progress(): number;
	hold(paused: boolean): void;
	seek(time: bigint): void;
}

/** Startup of a player whose clock has not run yet. */
interface Startup {
	progress: number;
	/** When progress last grew. */
	since: number;
	silent: boolean;
	/** Replay moved on while silent, and startup may have resumed since. */
	missed: boolean;
}

/** A camera without a clock counts as buffering until it makes no progress for this many
 * milliseconds. Matches the window over which @moq/watch tells a lasting delay from jitter
 * (FOLLOW in its sync.ts). Its bounded read-ahead keeps a clockless player from progressing forever. */
export const SILENCE = 2000;

/** The bridge stamps both Hang and CDR in microseconds on one robot clock. */
export class Timeline {
	#last?: number;
	#anchored = false;
	#pending = 0;
	#cursor?: bigint;
	#players = new Map<Player, Startup | undefined>();

	constructor(fromTime: bigint | undefined) {
		this.#cursor = fromTime;
	}

	follow(player: Player) {
		this.#players.set(player, { progress: -1, since: 0, silent: false, missed: false });
		return () => this.#players.delete(player);
	}

	/** Reserve the start time through lazy loading and the initial visibility check. */
	waitForVideo() {
		this.#pending++;
		return () => this.#pending--;
	}

	/** The first retained sample can skip a gap only in topic-only replay.
	 * A buffering camera may have older footage than this topic, a silent one never starts. */
	sample(stamp: bigint) {
		if (this.#cursor === undefined || this.#anchored || this.#pending) return;
		for (const [player, startup] of this.#players) {
			if (!startup?.silent && player.read() !== "offline") return;
		}
		this.#anchored = true;
		if (stamp > this.#cursor) this.#cursor = stamp;
	}

	now() {
		return this.#cursor;
	}

	/** Once per display refresh, hold players ahead of the slowest by more than one
	 * refresh. Ignore players without a clock so an offline tile can't stop playback. */
	advance(time: number) {
		if (this.#cursor === undefined) return;
		const delta = Math.max(0, Math.round((time - (this.#last ?? time)) * 1000));
		this.#last = time;
		const times = new Map<Player, number>();
		let first = Infinity;
		for (const [player, startup] of this.#players) {
			const position = player.read();
			if (startup?.silent && this.#anchored) startup.missed = true;
			if (typeof position !== "number") {
				if (!startup) continue;
				const progress = player.progress();
				if (progress > startup.progress) {
					startup.progress = progress;
					startup.since = time;
				}
				startup.silent = time - startup.since >= SILENCE;
				continue;
			}
			if (startup) {
				this.#players.set(player, undefined);
				// Replay moved on without this camera. Rejoin it there once, rather than
				// hold telemetry while it plays through everything already passed.
				if (startup.missed && position < this.#cursor) {
					player.seek(this.#cursor);
					continue;
				}
			}
			times.set(player, position);
			first = Math.min(first, position);
		}
		for (const [player, position] of times) player.hold(position - first > delta);
		if (times.size) {
			this.#anchored = true;
			// A newly visible camera can take time to buffer. Hold telemetry
			// until it catches up, never move behind data already presented.
			const next = BigInt(Math.floor(first));
			if (next > this.#cursor) this.#cursor = next;
		} else if (this.#anchored) this.#cursor += BigInt(delta);
	}
}
