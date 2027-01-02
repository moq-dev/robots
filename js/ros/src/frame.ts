/**
 * Bounded MoQ frame reader shared across topics, live snapshots, and MRPC.
 *
 * @internal
 */
export type FrameErrorCode = "TOO_LARGE" | "OVERFLOW" | "TRUNCATED";

/** A frame violated its declared size or the caller's byte budget. @internal */
export class FrameError extends Error {
	override readonly name = "FrameError";
	constructor(
		readonly code: FrameErrorCode,
		message: string,
	) {
		super(message);
	}
}

/** @internal */
export interface BoundedFrame {
	readonly size: number;
	readChunk(): Promise<Uint8Array | undefined>;
}

const EMPTY = new Uint8Array(0);

/**
 * Read one MoQ frame up to `limit` bytes, stopping on `signal`.
 *
 * Refuses `frame.size > limit` before reading any chunk, collects received chunks and joins them once into an
 * exact-size buffer (zero-copy when one chunk carries the whole frame), rejects chunk overflows above `frame.size`
 * with {@link FrameError}, and rejects truncated EOFs where fewer bytes arrived than `frame.size`.
 *
 * @internal
 */
export async function readBoundedFrame(
	frame: BoundedFrame,
	limit: number,
	signal: AbortSignal,
	label = "frame",
): Promise<Uint8Array> {
	const declared = frame.size;
	if (!Number.isSafeInteger(declared) || declared < 0 || declared > limit) {
		throw new FrameError("TOO_LARGE", `${label} is ${declared} bytes, above ${limit}`);
	}
	signal.throwIfAborted();
	let rejectPending: ((reason: unknown) => void) | undefined;
	const onAbort = () => {
		const reject = rejectPending;
		rejectPending = undefined;
		reject?.(signal.reason);
	};
	signal.addEventListener("abort", onAbort, { once: true });
	const chunks: Uint8Array[] = [];
	let used = 0;
	try {
		for (;;) {
			signal.throwIfAborted();
			const chunk = await new Promise<Uint8Array | undefined>((resolve, reject) => {
				if (signal.aborted) {
					reject(signal.reason);
					return;
				}
				rejectPending = reject;
				frame.readChunk().then(
					(value) => {
						if (rejectPending === reject) rejectPending = undefined;
						resolve(value);
					},
					(error) => {
						if (rejectPending === reject) rejectPending = undefined;
						reject(error);
					},
				);
			});
			if (!chunk) break;
			if (chunk.byteLength === 0) continue;
			const next = used + chunk.byteLength;
			if (next > declared) {
				throw new FrameError("OVERFLOW", `${label} overflowed declared size of ${declared} bytes`);
			}
			chunks.push(chunk);
			used = next;
		}
	} finally {
		rejectPending = undefined;
		signal.removeEventListener("abort", onAbort);
	}
	if (used !== declared) {
		throw new FrameError("TRUNCATED", `${label} ended after ${used} of ${declared} bytes`);
	}
	if (chunks.length === 0) return EMPTY;
	if (chunks.length === 1) return chunks[0];
	const out = new Uint8Array(used);
	let offset = 0;
	for (let i = 0; i < chunks.length; i++) {
		const chunk = chunks[i];
		out.set(chunk, offset);
		offset += chunk.byteLength;
	}
	return out;
}
