/** A seeded generator of integers below a bound, so that a failing round fails again. */
export function random(seed: number): (bound: number) => number {
	let state = seed >>> 0;
	return (bound) => {
		// The SplitMix32 step.
		state = (state + 0x9e3779b9) >>> 0;
		let mixed = Math.imul(state ^ (state >>> 16), 0x21f0aaad);
		mixed = Math.imul(mixed ^ (mixed >>> 15), 0x735a2d97);
		return ((mixed ^ (mixed >>> 15)) >>> 0) % bound;
	};
}
