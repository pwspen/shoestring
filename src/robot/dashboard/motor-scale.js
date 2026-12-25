// Vertical scales that stay put, so a height keeps its meaning between runs.
const STEPS = [1, 2, 5, 10];
const SHRINK = 0.2; // refit once the data uses less of the scale than this

// The next 1, 2 or 5 times a power of ten.
export function nice(value) {
	const power = 10 ** Math.floor(Math.log10(value));
	const step = STEPS.find((s) => value <= s * power * (1 + 1e-9));
	return Number((step * power).toPrecision(3));
}

// Grow as soon as the data needs it. Shrink only when settled, meaning that
// enough motion is in view to judge. Local scales follow a drifting centre.
export function hold(range, low, high, floor, { local, settled } = {}) {
	if (low == null || high == null) return range ?? [-nice(floor), nice(floor)];
	const center = range ? (range[0] + range[1]) / 2 : 0;
	const half = range ? (range[1] - range[0]) / 2 : 0;
	const used = local
		? (high - low) / 2
		: Math.max(Math.abs(low), Math.abs(high));
	const inside = range && low >= range[0] && high <= range[1];
	const small = half > nice(floor) && used < SHRINK * half;
	if (inside && !(small && settled)) return range;
	if (!local) {
		const top = nice(Math.max(floor, used * 1.05));
		return [-top, top];
	}
	// Room for the centre to snap to a quarter of the scale.
	const wanted = nice(Math.max(floor, (used * 4) / 3));
	const size = inside && small ? wanted : Math.max(wanted, half);
	const grid = size / 2;
	const middle = Math.round((low + high) / 2 / grid) * grid;
	return range && middle === center && size === half
		? range
		: [middle - size, middle + size];
}
