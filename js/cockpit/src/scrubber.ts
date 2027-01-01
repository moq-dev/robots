import { Duration } from "@moq/clock";
import type { Effect } from "@moq/signals";
import { button, node } from "./dom.js";
import type { View } from "./embed.js";
import type { Timeline } from "./timeline.js";

export function scrubber(scope: Effect, view: View, timeline: Timeline, seek: (time?: bigint) => void) {
	const nav = node("nav");
	const slider = node("input");
	slider.type = "range";
	slider.min = "0";
	slider.step = "0.001";
	slider.setAttribute("aria-label", "Robot time in seconds");
	const live = button("● Live", () => seek());
	const readout = node("input");
	readout.type = "number";
	readout.min = "0";
	readout.max = String(Math.floor(Number.MAX_SAFE_INTEGER / 1e6));
	readout.step = "any";
	readout.placeholder = "Time";
	readout.setAttribute("aria-label", "Seek to robot time in seconds");
	scope.event(readout, "change", () => {
		if (readout.value && readout.reportValidity()) seek(BigInt(Math.round(readout.valueAsNumber * 1e6)));
	});
	nav.append(readout, "s", slider, live);
	let editing = false;
	scope.event(slider, "input", () => {
		editing = true;
		readout.value = slider.value;
	});
	const finish = () => {
		editing = false;
	};
	scope.event(slider, "change", () => {
		finish();
		seek(BigInt(Math.round(slider.valueAsNumber * 1e6)));
	});
	scope.event(window, "pointerup", finish);
	scope.event(window, "pointercancel", finish);
	scope.event(slider, "blur", finish);
	scope.event(slider, "lostpointercapture", finish);
	const update = (now: number) => {
		timeline.advance(now);
		if (!editing) {
			const origin = view.robot.catalog.peek()?.clock?.unix_origin_us;
			const edge = origin === undefined ? 0 : Math.max(0, (Date.now() * 1000 - origin) / 1e6);
			const cursor = timeline.now();
			const value = cursor === undefined ? edge : Number(cursor) / 1e6;
			slider.max = String(Math.max(value, edge));
			slider.disabled = !edge;
			slider.value = String(value);
			if (!readout.matches(":focus")) readout.value = edge || cursor !== undefined ? value.toFixed(1) : "";
			live.disabled = cursor === undefined;
		}
		if (timeline.now() !== undefined) scope.animate(update);
	};
	update(performance.now());
	// The live readout shows tenths of a second. Only replay needs display-rate video synchronization.
	if (view.fromTime === undefined) scope.interval(() => update(performance.now()), Duration.millis(100));
	return nav;
}
