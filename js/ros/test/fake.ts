/** An in-process robot for deterministic tests: the proven lease kernel behind real `@moq/net` origin tables. */

import { Duration, Instant, now, sleep } from "@moq/clock";
import { type Broadcast, Identity, Origin, Path, Time, type Track } from "@moq/net";
import { Effect, Signal } from "@moq/signals";
import { ros_bridge } from "#core";
import type { Catalog, CatalogType, TypeDocument } from "../src/catalog.js";
import type { Core } from "../src/core.js";
import { type Lease, operatorKey } from "../src/lease.js";
import { wideIntegerReviver } from "./exact.js";

const api = await ros_bridge();
const reviveCommand = wideIntegerReviver("expected_lease_epoch", "grant_id");

type KernelLease = {
	lease_epoch: bigint;
	grant_id: bigint;
	owner: bigint;
	owner_rank: number;
	verified_owner_rank: number;
	estop: boolean;
	estop_rank: number;
	changed_at: bigint;
	ttl_ms: bigint;
	last_heartbeat: bigint;
};

export interface Command {
	kind: string;
	expected_broadcast_identity?: string;
	expected_lease_epoch?: bigint | null;
	grant_id?: bigint | null;
}

/** `rattle/ros_bridge/src/lease.rt` with plain values, as `LiveCommandBridge` drives it. */
export class Kernel {
	state: KernelLease;
	/** How often the kernel told the bridge to stop the robot. */
	stops = 0;

	constructor(ttl: bigint) {
		this.state = {
			lease_epoch: 0n,
			grant_id: 0n,
			owner: 0n,
			owner_rank: 0,
			verified_owner_rank: 0,
			estop: false,
			estop_rank: 0,
			changed_at: 0n,
			ttl_ms: ttl,
			last_heartbeat: 0n,
		};
	}

	/** Returns whether anything a lease snapshot shows changed. */
	apply(command: Command, operator: string, rank: number, now: bigint): boolean {
		const { ros_bridge: bridge, types } = api;
		const owner = operatorKey(operator);
		const option = (value?: bigint | null) =>
			typeof value === "bigint" ? types.Option_u64.make("Some", { _0: value }) : types.Option_u64.make("None", {});
		return this.#step((lease) => {
			switch (command.kind) {
				case "takeover":
				case "claim":
					return bridge.claim(
						lease,
						owner,
						rank,
						rank,
						option(command.expected_lease_epoch),
						option(command.grant_id),
						now,
					);
				case "heartbeat":
					return bridge.heartbeat(lease, owner, option(command.expected_lease_epoch), option(command.grant_id), now);
				case "release":
					return bridge.release(lease, owner, option(command.expected_lease_epoch), option(command.grant_id), now);
				case "estop":
					return bridge.estop(lease, owner, rank, now);
				case "clear_estop":
					return bridge.clear_estop(lease, owner, rank, option(command.expected_lease_epoch), now);
				default:
					throw new Error(`unexpected command ${command.kind}`);
			}
		});
	}

	tick(now: bigint): boolean {
		return this.#step((lease) => api.ros_bridge.timeout(lease, now));
	}

	/** Whether the robot would act on a motion command. */
	admits(operator: string, rank: number, epoch: bigint, now: bigint): boolean {
		return api.arena(() =>
			api.ros_bridge.admit_cmd_at(api.ros_bridge.Lease.make(this.state), operatorKey(operator), rank, epoch, now),
		);
	}

	snapshot(identity: string): Lease {
		const { owner_rank, verified_owner_rank: _, last_heartbeat: __, grant_id: ___, ...lease } = this.state;
		return { ...lease, rank: owner_rank, broadcast_identity: identity };
	}

	#step(
		run: (lease: ReturnType<typeof api.ros_bridge.Lease.make>) => ReturnType<typeof api.ros_bridge.timeout>,
	): boolean {
		return api.arena(() => {
			const { fields } = api.ros_bridge.LeaseResult.split(run(api.ros_bridge.Lease.make(this.state)));
			const epoch = this.state.lease_epoch;
			const next = api.ros_bridge.Lease.split(fields.state).fields;
			if (fields.state_changed) this.state = { ...next };
			if (fields.emit_zero_twist) this.stops++;
			return this.state.lease_epoch !== epoch;
		});
	}
}

const text = new TextEncoder();
const json = (value: unknown) =>
	text.encode(
		JSON.stringify(value, (_, item) => (typeof item === "bigint" ? `u64:${item}` : item)).replace(/"u64:(\d+)"/g, "$1"),
	);

/** An empty catalog with these entries. */
export const catalogOf = (entries: Partial<Catalog> = {}): Catalog => ({
	version: 1,
	topics: [],
	services: [],
	actions: [],
	cameras: [],
	qos_profiles: [],
	...entries,
});

const MICRO = { timescale: Time.Timescale.MICRO, maxAge: null } as const;

/** One robot process. It serves on `origin` until {@link stop}. */
export class FakeRobot {
	readonly kernel: Kernel;
	readonly identity: string;
	/** Every lease command as it arrived, heartbeats included. */
	readonly commands: (Command & { operator: string; rank: number })[] = [];
	/** Every motion command, and whether the kernel admitted it. */
	readonly motion: { operator: string; epoch: bigint; cdr: Uint8Array; admitted: boolean }[] = [];
	readonly broadcast: Broadcast.Producer;
	readonly #route: Origin.Route;
	readonly #catalog: Track.Producer;
	readonly #lease: Track.Producer;
	readonly #schemas = new Map<string, Track.Producer>();
	readonly #effect = new Effect();
	#stamp = 0;

	constructor(
		core: Core,
		origin: Origin.Producer,
		options: {
			prefix?: string;
			identity?: string;
			ttl?: bigint;
			catalog?: Catalog;
			schemas?: (CatalogType | TypeDocument)[];
			commands?: string[];
		} = {},
	) {
		const prefix = options.prefix ?? "";
		this.identity = options.identity ?? "robot-1";
		this.kernel = new Kernel(options.ttl ?? 300n);
		this.#route = origin.route(Path.from(core.broadcastPath(prefix)), {
			identity: { id: Identity.parse(this.identity), epoch: 0n },
		});
		this.broadcast = this.#route.broadcast;
		const track = (name: string) => {
			const producer = this.broadcast.createTrack(name, MICRO);
			if (!producer) throw new Error(`${name} exists`);
			return producer;
		};
		for (const schema of options.schemas ?? []) this.publishSchema(core, schema);
		this.#catalog = track("catalog");
		this.#lease = track("lease");
		this.publishCatalog(options.catalog ?? catalogOf());
		this.publishLease();
		this.#route.announce();
		for (const path of options.commands ?? []) {
			const { operator, rank } = core.parseCommandPath(path);
			this.#serve(origin, path, operator, rank);
		}
		this.#effect.spawn(async () => {
			while (!this.#effect.abort.aborted) {
				await sleep(Duration.millis(10), { signal: this.#effect.abort }).catch(() => {});
				if (this.#effect.abort.aborted) return;
				if (this.kernel.tick(this.#now())) this.publishLease();
			}
		});
	}

	/** A strictly increasing robot clock time in microseconds. */
	stamp(): Time.Timestamp {
		this.#stamp = Math.max(this.#stamp + 1, Math.floor(now().since(Instant.ZERO).asMicros()));
		return Time.Timestamp.fromMicros(this.#stamp);
	}

	publishSchema(core: Core, schema: CatalogType | TypeDocument, trackHash = schema.type_hash): void {
		const name = core.schemaTrack(trackHash);
		if (this.#schemas.has(name)) return;
		const track = this.broadcast.createTrack(name, MICRO);
		if (!track) throw new Error(`${name} exists`);
		const doc: TypeDocument = { version: 1, ...schema };
		const group = track.appendGroup({ timestamp: this.stamp(), payload: json(doc) });
		group.finish();
		track.finish();
		this.#schemas.set(name, track);
	}

	publishCatalog(catalog: Catalog | Uint8Array): void {
		this.#catalog.writeFrame({
			timestamp: this.stamp(),
			payload: catalog instanceof Uint8Array ? catalog : json(catalog),
		});
	}

	/** Start a catalog snapshot that never arrives. */
	stallCatalog(): void {
		this.#catalog.appendFrame({ timestamp: this.stamp(), size: 64 });
	}

	publishLease(lease: Lease | Uint8Array = this.kernel.snapshot(this.identity)): void {
		this.#lease.writeFrame({ timestamp: this.stamp(), payload: lease instanceof Uint8Array ? lease : json(lease) });
	}

	topic(core: Core, name: string, info: Track.InfoInit = {}): Track.Producer {
		const track = this.broadcast.createTrack(core.topicTrack(name), { ...MICRO, ...info });
		if (!track) throw new Error(`${name} exists`);
		return track;
	}

	stop(): void {
		this.#effect.close();
		this.#route.close();
	}

	#now(): bigint {
		return BigInt(Math.floor(now().since(Instant.ZERO).asMillis()));
	}

	/** Read one operator's commands, as `run_up` does: lease groups in order, and motion as it comes. */
	#serve(origin: Origin.Producer, path: string, operator: string, rank: number): void {
		this.#effect.run((effect) => {
			const following = origin.follow(Path.from(path));
			effect.cleanup(() => following.close());
			effect.run((effect) => {
				const broadcast = effect.get(following.active);
				if (!broadcast) return;
				const live = { live: { min: Duration.ZERO, max: null } };
				const lease = broadcast
					.track("lease")
					.subscribe({ ranges: [{ start: live, order: "ascending" }] })
					.ordered();
				const motion = broadcast.datagrams("cmd_vel");
				effect.cleanup(() => {
					lease.close();
					motion.close();
				});
				effect.spawn(async () => {
					for (let frame = await lease.readFrame(); frame; frame = await lease.readFrame()) {
						const command = JSON.parse(new TextDecoder().decode(frame.payload), reviveCommand);
						this.commands.push({ ...command, operator, rank });
						if (
							command.expected_broadcast_identity !== undefined &&
							command.expected_broadcast_identity !== this.identity
						)
							continue;
						if (this.kernel.apply(command, operator, rank, this.#now())) this.publishLease();
					}
				});
				effect.spawn(async () => {
					for (let sample = await motion.recv(); sample; sample = await motion.recv()) {
						const { payload } = sample;
						const epoch = new DataView(payload.buffer, payload.byteOffset).getBigUint64(0, true);
						const admitted = this.kernel.admits(operator, rank, epoch, this.#now());
						this.motion.push({ operator, epoch, cdr: payload.slice(8), admitted });
					}
				});
			});
		});
	}
}

/** A caller's connection to a private origin, which starts out connected. */
export function connection(): { origin: Signal<Origin.Producer | undefined>; table: Origin.Producer } {
	const table = new Origin.Producer();
	return { origin: new Signal<Origin.Producer | undefined>(table), table };
}
