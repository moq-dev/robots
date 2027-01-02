import type { Connection } from "@moq/net";
import type { Robot, Teleop } from "@moq/ros";
import type { Getter } from "@moq/signals";
import type { Cockpit } from "./embed.js";

/** Live robot control state shared between Cockpit and <moq-ros> without widening the public API. */
export interface LiveControl {
	readonly signal: AbortSignal;
	readonly connection: Connection;
	readonly robot: Robot;
	readonly teleop: Getter<Teleop | undefined>;
	control(): Teleop;
	estop(): Promise<void>;
}

export const liveControls = new WeakMap<Cockpit, LiveControl>();
