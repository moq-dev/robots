import { Duration, sleep } from "@moq/clock";
import { type Broadcast, type Origin, Path } from "@moq/net";
import { Derived, Effect, type Getter, Signal } from "@moq/signals";
import { type Catalog, MAX_CATALOG_BYTES, parseCatalog } from "./catalog.js";
import type { Core } from "./core.js";
import { type Lease, MAX_LEASE_BYTES, parseLease } from "./lease.js";
import { DEFAULT_SCHEMA_STORE, MessageTypes, type SchemaStore } from "./message.js";
import { abortable, asError } from "./wait.js";

/** How long to wait before reading a track again that ended while its broadcast lives on. */
export const RETRY = Duration.secs(1);

/** One robot process's broadcast, with the catalog it last published. */
export interface Session {
	broadcast: Broadcast.Consumer;
	catalog: Catalog;
	types: MessageTypes;
}

/**
 * Follows a robot's `ros` broadcast through reconnects and restarts. Everything here reads `undefined` while the robot
 * is offline or its last snapshot was malformed, so nothing acts on a stale or partly understood one.
 *
 * @internal
 */
export class Live {
	readonly #session = new Signal<Session | undefined>(undefined);
	readonly #lease = new Signal<Lease | undefined>(undefined);
	readonly #online = new Signal(false);
	readonly #errors = {
		catalog: new Signal<Error | undefined>(undefined),
		lease: new Signal<Error | undefined>(undefined),
	};
	/** Why the newest catalog or lease snapshot was refused, until a good one replaces it. */
	readonly error: Getter<Error | undefined> = new Derived(
		[this.#errors.catalog, this.#errors.lease],
		(catalog, lease) => catalog ?? lease,
	);
	readonly #effect = new Effect();

	constructor(
		core: Core,
		origin: Getter<Origin.Table | undefined>,
		prefix: string,
		schemas: SchemaStore = DEFAULT_SCHEMA_STORE,
	) {
		const path = Path.from(core.broadcastPath(prefix));
		this.#effect.run((effect) => {
			const table = effect.get(origin);
			if (!table) return;
			const following = table.follow(path);
			effect.cleanup(() => following.close());
			effect.run((effect) => {
				const broadcast = effect.get(following.active);
				if (!broadcast) return;
				effect.set(this.#online, true, false);
				const types = new MessageTypes(core, broadcast, schemas);
				this.#follow(effect, broadcast, "catalog", MAX_CATALOG_BYTES, this.#session, (bytes) => {
					const catalog = parseCatalog(bytes);
					return { broadcast, catalog, types };
				});
				this.#follow(effect, broadcast, "lease", MAX_LEASE_BYTES, this.#lease, parseLease);
			});
		});
	}

	get session(): Getter<Session | undefined> {
		return this.#session;
	}

	get lease(): Getter<Lease | undefined> {
		return this.#lease;
	}

	get online(): Getter<boolean> {
		return this.#online;
	}

	close(): void {
		this.#effect.close();
	}

	/** Keep `target` at the newest snapshot of a track whose every group opens with a whole document. */
	#follow<T>(
		effect: Effect,
		broadcast: Broadcast.Consumer,
		name: "catalog" | "lease",
		limit: number,
		target: Signal<T | undefined>,
		parse: (bytes: Uint8Array) => T,
	): void {
		const { abort } = effect;
		const problem = this.#errors[name];
		const refuse = (error: unknown) => {
			if (abort.aborted) return;
			target.set(undefined);
			problem.set(asError(error));
		};
		effect.cleanup(() => {
			target.set(undefined);
			problem.set(undefined);
		});
		effect.spawn(async () => {
			while (!abort.aborted) {
				const track = broadcast.track(name).subscribe().ordered();
				const close = () => track.close();
				abort.addEventListener("abort", close, { once: true });
				try {
					for (let group = await track.nextGroup(); group; group = await track.nextGroup()) {
						// A newer snapshot can cut this read short, and then it is the one to read.
						const bytes = await readFirst(group, limit, abort).catch((error) =>
							error instanceof TooLarge ? error : undefined,
						);
						if (!bytes || abort.aborted) continue;
						try {
							if (bytes instanceof TooLarge) throw bytes;
							target.set(parse(bytes));
							problem.set(undefined);
						} catch (error) {
							refuse(error);
						}
					}
					refuse(new Error(`ros/${name} ended`));
				} catch (error) {
					refuse(error);
				} finally {
					abort.removeEventListener("abort", close);
					track.close();
				}
				await sleep(RETRY, { signal: abort }).catch(() => {});
			}
		});
	}
}

class TooLarge extends Error {}

/** Read a group's first frame, refusing its announced size before any of it is buffered here. */
async function readFirst(
	group: { nextFrame(): Promise<{ size: number; readAll(): Promise<Uint8Array> } | undefined>; close(): void },
	limit: number,
	abort: AbortSignal,
): Promise<Uint8Array | undefined> {
	try {
		// Closing the track leaves this group open, and a dead robot process may never finish it.
		const frame = await abortable(group.nextFrame(), abort);
		if (frame && frame.size > limit) throw new TooLarge(`snapshot is ${frame.size} bytes, above ${limit}`);
		return frame && (await abortable(frame.readAll(), abort));
	} finally {
		group.close();
	}
}
