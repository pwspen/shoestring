import assert from "node:assert/strict";
import test from "node:test";
import { decade, power } from "../../src/robot/dashboard/motor-disturbance.js";
import { digits, place } from "../../src/robot/dashboard/motor-ticker.js";

test("tags sit at their values when there is room", () => {
	assert.deepEqual(place([150, 20, 80], 20, 200), [150, 20, 80]);
});

test("crowded tags keep their order, their gap and stay inside", () => {
	for (const heights of [
		[100, 100, 100, 100, 100],
		[0, 1, 2, 3, 4],
		[200, 199, 198, 197, 300],
		[-50, 10, 190, 191, 500],
	]) {
		const tops = place(heights, 23, 200);
		const order = heights
			.map((y, i) => [y, i])
			.sort((a, b) => a[0] - b[0] || a[1] - b[1])
			.map(([, i]) => tops[i]);
		assert.ok(order[0] >= 11.5 && order.at(-1) <= 188.5);
		for (let i = 1; i < order.length; i++)
			assert.ok(order[i] - order[i - 1] >= 23);
	}
});

test("a rounded zero has no sign", () => {
	assert.equal(digits(-0.001, 2), "0.00");
	assert.equal(digits(-0.4, 0), "0");
	assert.equal(digits(-0.01, 2), "-0.01");
	assert.equal(digits(-10, 0), "-10");
});

test("the log scale shows size in powers of ten", () => {
	assert.equal(decade(-100, -2), 2);
	assert.equal(decade(0.1, -2), -1);
	assert.equal(decade(0, -2), -2);
	assert.equal(decade(0.0001, -2), -2);
	assert.deepEqual([-2, 0, 12].map(power), ["10⁻²", "10⁰", "10¹²"]);
});
