import assert from "node:assert/strict";
import test from "node:test";
import { pose, turn } from "../../src/robot/dashboard/mechanism-view.js";

const near = (a, b) =>
	a.forEach((x, i) => {
		assert.ok(Math.abs(x - b[i]) < 1e-9, `${a} is not ${b}`);
	});

test("angles start at hanging and turn clockwise", () => {
	const hardware = {
		kind: "pendulum",
		values: { lower_mm: 300, upper_mm: 400 },
	};
	near(pose(hardware, 0, 0).tip, [0, 700]);
	near(pose(hardware, 180_000, 180_000).tip, [0, -700]);
	// Clockwise from hanging goes to the left first.
	near(pose(hardware, 90_000, 0).joint, [-300, 0]);
	near(pose(hardware, 90_000, 0).tip, [-300, 400]);
	// Without an estimate the links are drawn in line.
	near(pose(hardware, 90_000, null).tip, [-700, 0]);
});

test("a rod shows its overhang and a motor only its direction", () => {
	const values = { rod_length_mm: 400, rod_offset_mm: 100 };
	const rod = pose({ kind: "rod", values }, 0);
	near(rod.tip, [0, 300]);
	near(rod.tail, [0, -100]);
	near(pose({ kind: "motor", values: {} }, 90_000).tip, [-1, 0]);
});

test("angles read within half a turn", () => {
	assert.equal(turn(190_000), -170);
	assert.equal(turn(-725_000), -5);
});
