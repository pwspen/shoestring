import assert from "node:assert/strict";
import test from "node:test";
import { historyPoint } from "../../src/robot/dashboard/motor-chart.js";
import { summary } from "../../src/robot/dashboard/motor-disturbance.js";

const command = { mode: 1, b0: 5000, nm_a: 2 };
const point = (disturbance_mrad_s2, parts, state = "drive") =>
	historyPoint(
		{
			tick: 0,
			run: 1,
			state,
			speed: 0,
			position: 0,
			q: 0,
			target: 0,
			disturbance_mrad_s2,
			parts,
		},
		null,
		command,
		600,
	);

test("parts share the estimate's torque scale and leave the rest unexplained", () => {
	const p = point(1000, { gravity: -500, friction: 250 });
	const close = (a, b) => assert.ok(Math.abs(a - b) < 1e-12, `${a} ${b}`);
	// 1 rad/s² at 50 rad/s²/A is 20 mA, or 0.04 N·m at 2 N·m/A.
	close(p.torque, 0.04);
	close(p.gravity, -0.02);
	close(p.friction, 0.01);
	close(p.unexplained, 0.05);
	assert.equal(p.link, undefined);
});

test("reports without parts keep the estimate alone", () => {
	assert.equal(point(1000, null).unexplained, undefined);
	assert.equal(point(1000, { gravity: 1 }, "stopping").torque, undefined);
});

test("the summary ignores reports without parts and a constant offset", () => {
	const rows = [1000, -1000, 1000, -1000].map((v) =>
		point(v + 300, { friction: v }),
	);
	const { rms, explained } = summary([null, point(9e6, null), ...rows]);
	assert.ok(Math.abs(rms.friction - 0.04) < 1e-12);
	assert.ok(Math.abs(rms.unexplained - 0.012) < 1e-12);
	assert.ok(Math.abs(explained - 1) < 1e-12);
	assert.equal(rms.gravity, undefined);
	assert.equal(summary([]).explained, null);
});
