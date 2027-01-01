import type { Getter } from "@moq/signals";

/**
 * Resolve once `read` finds something in the signal's current value, and reject with the signal's reason on abort.
 * `read` returns `undefined` to keep waiting, and throws to reject.
 *
 * @internal
 */
export function until<T, R>(signal: Getter<T>, read: (value: T) => R | undefined, abort: AbortSignal): Promise<R> {
	return new Promise((resolve, reject) => {
		let unsubscribe = () => {};
		const settle = (run: () => void) => {
			unsubscribe();
			abort.removeEventListener("abort", onAbort);
			run();
		};
		const onAbort = () => settle(() => reject(abort.reason));
		const check = (value: T) => {
			try {
				const found = read(value);
				if (found !== undefined) settle(() => resolve(found));
			} catch (error) {
				settle(() => reject(error));
			}
		};
		if (abort.aborted) return reject(abort.reason);
		abort.addEventListener("abort", onAbort);
		unsubscribe = signal.subscribe(check);
		check(signal.peek());
	});
}

/**
 * Reject as soon as `abort` fires, whatever `work` is still doing. Leaves no listener behind, so `abort` may be
 * long-lived.
 *
 * @internal
 */
export function abortable<T>(work: PromiseLike<T>, abort: AbortSignal): Promise<T> {
	return new Promise((resolve, reject) => {
		const onAbort = () => reject(abort.reason);
		if (abort.aborted) onAbort();
		else abort.addEventListener("abort", onAbort, { once: true });
		// Even for an aborted wait, or a later failure of `work` would go unhandled.
		work.then(resolve, reject).then(() => abort.removeEventListener("abort", onAbort));
	});
}

/** @internal */
export const asError = (value: unknown): Error => (value instanceof Error ? value : new Error(String(value)));
