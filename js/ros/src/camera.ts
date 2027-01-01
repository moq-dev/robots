import { type Origin, Path } from "@moq/net";
import { Derived, Effect, type Getter, Signal } from "@moq/signals";
import { type CatalogCamera, MAX_CATALOG_ENTRIES } from "./catalog.js";
import type { Core } from "./core.js";
import type { Session } from "./live.js";

const SUFFIX = ".hang";

/** A camera of the robot: a `.hang` broadcast beside its `ros` one, for a MoQ video player to watch by `path`. */
export interface Camera {
	/** The broadcast to watch on the same connection. */
	path: string;
	name: string;
	/** Whether the broadcast is announced right now. */
	online: boolean;
	/** What the robot's catalog says about it. Absent for a camera that only announces itself. */
	info?: CatalogCamera;
}

/**
 * The cameras under `<prefix>/cam`, by path: what the robot lists, and what is announced there.
 *
 * @internal
 */
export class Cameras {
	readonly cameras: Getter<readonly Camera[]>;
	readonly #announced = new Signal<ReadonlySet<string>>(new Set());
	readonly #effect = new Effect();

	constructor(
		core: Core,
		origin: Getter<Origin.Table | undefined>,
		session: Getter<Session | undefined>,
		prefix: string,
	) {
		const root = Path.from(prefix, "cam");
		this.#effect.run((effect) => {
			const table = effect.get(origin);
			if (!table) return;
			const listing = table.announced(root);
			effect.cleanup(() => {
				listing.close();
				this.#announced.set(new Set());
			});
			effect.spawn(async () => {
				for await (const { kind, prefix: path } of listing) {
					const paths = new Set(this.#announced.peek());
					if (kind === "absent") paths.delete(path);
					else if (path.endsWith(SUFFIX) && paths.size < MAX_CATALOG_ENTRIES) paths.add(path);
					this.#announced.set(paths);
				}
			});
		});
		this.cameras = new Derived([this.#announced, session], (announced, session) => {
			const cameras = new Map<string, Camera>();
			for (const path of announced) {
				const segment = path.slice(root.length + 1, -SUFFIX.length);
				cameras.set(path, { path, name: core.unescape(segment) ?? segment, online: true });
			}
			for (const info of session?.catalog.cameras ?? []) {
				const path = join(prefix, info.track);
				cameras.set(path, { path, name: info.name, online: announced.has(path), info });
			}
			// Microphones announce themselves in the same place.
			for (const { track } of session?.catalog.audio ?? []) cameras.delete(join(prefix, track));
			return [...cameras.values()].sort((a, b) => (a.path < b.path ? -1 : a.path > b.path ? 1 : 0));
		});
	}

	close(): void {
		this.#effect.close();
	}
}

/** The catalog names a broadcast relative to the robot, and a peer can spell it with a leading slash. */
const join = (prefix: string, track: string) => [prefix, track.replace(/^\/+/, "")].filter(Boolean).join("/");
