import assert from "node:assert/strict";
import test from "node:test";
import { historyPoint } from "../../src/robot/dashboard/motor-chart.js";
import { pose } from "../../src/robot/dashboard/pendulum-view.js";

test("pose uses absolute angles with a downward or upward reference", () => {
	const settings = { lower_mm: 392.2, upper_mm: 444.2 };
	const raised = pose(settings, 90, 0, false);
	assert.equal(raised.bend, -90);
	assert.equal(raised.tip[0], 392.2);
	assert.ok(Math.abs(raised.tip[1] + 444.2) < 1e-8);
	assert.deepEqual(
		pose(settings, 90, 0, true).tip,
		raised.tip.map((x) => -x),
	);
});
test("upper rate is local to consecutive drive estimates", () => {
	const prev = { tick: 100, upper_mdeg: 200, state: "drive", run: 1 };
	const next = { ...prev, tick: 500, upper_mdeg: 600 };
	assert.equal(historyPoint(next, prev, {}, 600).upperRate, 20);
	for (const change of [
		{ run: 2 },
		{ tick: 800 },
		{ state: "idle" },
		{ upper_mdeg: null },
	]) {
		assert.equal(
			historyPoint({ ...next, ...change }, prev, {}, 600).upperRate,
			undefined,
		);
	}
});
