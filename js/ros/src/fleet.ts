import { Path } from "@moq/net";
import { Effect, type Getter, Signal } from "@moq/signals";
import type { RobotConnection } from "./robot.js";

/** The most robots that one roster tracks. A peer can announce any number of paths. */
export const MAX_FLEET = 4096;

/** A robot that is or was announced while the roster was open. */
export interface FleetRobot {
	/** What to pass as `prefix` to {@link Robot.connect}. */
	prefix: string;
	/** The prefix relative to the fleet's, or an empty string for a robot at the fleet's own prefix. */
	name: string;
	online: boolean;
}

/** A live roster, from {@link discoverFleet}. */
export class Fleet {
	readonly #robots = new Signal<ReadonlyMap<string, FleetRobot>>(new Map());
	readonly #synced = new Signal(false);
	readonly #truncated = new Signal(false);
	readonly #effect = new Effect();

	/** @internal */
	constructor(connection: RobotConnection, prefix: string) {
		const root = Path.from(prefix);
		this.#effect.run((effect) => {
			const table = effect.get(connection.origin);
			if (!table) return;
			const listing = table.announced(root);
			effect.cleanup(() => {
				listing.close();
				const robots = [...this.#robots.peek()];
				this.#robots.set(new Map(robots.map(([prefix, robot]) => [prefix, { ...robot, online: false }])));
			});
			effect.run((effect) => effect.set(this.#synced, effect.get(listing.synced), false));
			effect.spawn(async () => {
				for await (const { kind, prefix: path } of listing) {
					const robot = Path.stripPrefix(root, path);
					if (robot !== "ros" && !robot?.endsWith("/ros")) continue;
					const name = robot.slice(0, -"/ros".length);
					this.#update({ prefix: Path.from(prefix, name), name, online: kind === "present" });
				}
			});
		});
	}

	/** Every robot seen so far by prefix. One that went away stays, as offline. */
	get robots(): Getter<ReadonlyMap<string, FleetRobot>> {
		return this.#robots;
	}

	/** Whether the relay has listed every robot that was online, so that one not in {@link robots} by now isn't. */
	get synced(): Getter<boolean> {
		return this.#synced;
	}

	/** Whether more than {@link MAX_FLEET} robots were online at once, and the roster left some out. */
	get truncated(): Getter<boolean> {
		return this.#truncated;
	}

	/** Stop following. Safe to call more than once. */
	close(): void {
		this.#effect.close();
	}

	#update(robot: FleetRobot): void {
		const robots = new Map(this.#robots.peek());
		if (!robots.has(robot.prefix) && robots.size >= MAX_FLEET) {
			if (!robot.online) return;
			// Prefer a robot that is here over the memory of one that isn't.
			const gone = [...robots.values()].find((other) => !other.online);
			if (!gone) {
				this.#truncated.set(true);
				return;
			}
			robots.delete(gone.prefix);
		}
		robots.set(robot.prefix, robot);
		this.#robots.set(robots);
	}
}

/**
 * Follow which robots are online under a prefix, from their announcements alone. It subscribes to nothing, so a large
 * roster costs the robots no bandwidth. It only borrows the connection.
 */
export function discoverFleet(connection: RobotConnection, prefix = ""): Fleet {
	return new Fleet(connection, prefix);
}
