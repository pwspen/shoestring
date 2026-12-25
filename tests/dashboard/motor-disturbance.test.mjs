import assert from "node:assert/strict";
import test from "node:test";
import { historyPoint } from "../../src/robot/dashboard/motor-chart.js";
import {
	share,
	snrSeries,
	summary,
} from "../../src/robot/dashboard/motor-disturbance.js";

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

test("the summary compares the power of the estimate and the leftover", () => {
	const rows = [1000, -1000, 1000, -1000].map((v) =>
		point(v, { friction: 0.9 * v }),
	);
	const { rms, snr } = summary([null, point(9e6, null), ...rows]);
	assert.ok(Math.abs(rms.friction - 0.036) < 1e-12);
	assert.ok(Math.abs(rms.unexplained - 0.004) < 1e-12);
	assert.equal(rms.gravity, undefined);
	// A tenth of the amplitude is 20 dB, or 99% of the power.
	assert.ok(Math.abs(snr - 20) < 1e-9);
	assert.equal(share(snr), "99%");
	assert.equal(share(-3), "0%");
	assert.equal(summary([]).snr, null);
});

test("a constant offset counts as model error", () => {
	const rows = [1000, -1000].map((v) => point(v + 1000, { friction: v }));
	assert.ok(Math.abs(summary(rows).snr - 10 * Math.log10(2)) < 1e-9);
});

function series(values, change = () => ({})) {
	return values.map(([estimate, part], i) => ({
		...point(estimate, { friction: part }),
		tick: (0xffffff00 + 400 * i) >>> 0,
		...change(i),
	}));
}

test("SNR follows the last two seconds of one run", () => {
	const good = Array(200).fill([1000, 900]);
	const bad = Array(200).fill([1000, 2000]);
	const snr = snrSeries(series([...good, ...bad]), 0.01);
	assert.equal(snr[49], null);
	assert.ok(Math.abs(snr[199] - 20) < 1e-6);
	assert.ok(Math.abs(snr[399]) < 1e-6);
	const restarted = snrSeries(
		series([...good, ...good], (i) => ({ run: i < 200 ? 1 : 2 })),
		0.01,
	);
	assert.equal(restarted[210], null);
	assert.ok(Math.abs(restarted[399] - 20) < 1e-6);
});

test("SNR is unknown without motion or parts and capped when perfect", () => {
	const still = series(Array(150).fill([100, 0]));
	assert.ok(snrSeries(still, 0.01).every((v) => v === null));
	const lone = snrSeries([null, point(1000, null)], 0.01);
	assert.deepEqual(lone, [null, null]);
	const exact = snrSeries(series(Array(150).fill([1000, 1000])), 0.01);
	assert.equal(exact.at(-1), 60);
});
