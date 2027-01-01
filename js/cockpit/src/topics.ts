import type { Effect } from "@moq/signals";
import { message } from "./dom.js";
import type { View } from "./embed.js";
import { inspector } from "./inspect.js";
import type { Timeline } from "./timeline.js";

export function inspect(scope: Effect, parent: HTMLElement, view: View, topic: string, timeline: Timeline) {
	const render = inspector(parent);
	const fromTime = timeline.now();
	const sub = view.robot.subscribe(topic, fromTime === undefined ? { maxDelay: 0 } : { fromTime });
	scope.cleanup(() => sub.close());
	let queued = false;
	let latest: unknown;
	function display(value: unknown) {
		latest = value;
		if (queued) return;
		queued = true;
		scope.animate(() => {
			queued = false;
			render(latest);
		});
	}
	scope.watch(sub.error, (error) => {
		if (error) display({ error: message(error) });
	});
	if (fromTime === undefined) {
		scope.watch(sub.latest, (sample) => {
			if (sample) display(sample.value);
		});
		return;
	}
	// Pull only one future sample. Coalesce samples due on the same display refresh
	// so a high-rate IMU can keep up without an unbounded decoded queue.
	const samples = sub[Symbol.asyncIterator]();
	const next = async () => {
		try {
			const { value: sample } = await samples.next();
			if (!sample || scope.abort.aborted) return;
			const paint = () => {
				timeline.sample(sample.stamp);
				if (sample.stamp > (timeline.now() ?? 0n)) {
					scope.animate(paint);
					return;
				}
				display(sample.value);
				void next();
			};
			paint();
		} catch (error) {
			if (!scope.abort.aborted) display({ error: message(error) });
		}
	};
	void next();
}
