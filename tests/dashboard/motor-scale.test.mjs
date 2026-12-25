import assert from "node:assert/strict";
import test from "node:test";
import { hold, nice } from "../../src/robot/dashboard/motor-scale.js";

test("scales use 1, 2 and 5 times powers of ten", () => {
	assert.deepEqual(
		[0.0011, 0.01, 0.3, 1, 1.2, 4.9, 51, 1000].map(nice),
		[0.002, 0.01, 0.5, 1, 2, 5, 100, 1000],
	);
});

test("a scale grows at once and ignores smaller motion", () => {
	let range = hold(undefined, null, null, 1);
	assert.deepEqual(range, [-1, 1]);
	range = hold(range, -3, 7, 1);
	assert.deepEqual(range, [-10, 10]);
	for (const peak of [9.9, 4, 2.1])
		assert.equal(hold(range, -peak, peak, 1, { settled: true }), range);
	// Too little to be worth the space, but only once enough was seen.
	assert.equal(hold(range, -1, 1.5, 1, { settled: false }), range);
	assert.deepEqual(hold(range, -1, 1.5, 1, { settled: true }), [-2, 2]);
	assert.equal(hold(range, null, null, 1, { settled: true }), range);
	assert.deepEqual(hold([-1, 1], 0, 0, 1, { settled: true }), [-1, 1]);
});

test("a local scale moves in round steps and always contains the data", () => {
	let range;
	let moves = 0;
	for (let i = 0; i < 400; i++) {
		const center = i / 10;
		const next = hold(range, center - 3, center + 3, 0.1, {
			local: true,
			settled: true,
		});
		assert.ok(next[0] <= center - 3 && next[1] >= center + 3);
		assert.equal(next[1] - next[0], 10);
		if (next !== range) moves++;
		range = next;
	}
	assert.ok(moves < 20, `${moves} moves`);
	const wide = hold(range, 0, 300, 0.1, { local: true });
	assert.ok(wide[0] <= 0 && wide[1] >= 300);
});
