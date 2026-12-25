import assert from "node:assert/strict";
import test from "node:test";
import {
	historyPoint,
	residualSeries,
} from "../../src/robot/dashboard/motor-chart.js";
import {
	partValue,
	summary,
} from "../../src/robot/dashboard/motor-disturbance.js";

import { spectrum } from "../../src/robot/dashboard/motor-spectrum.js";

const close = (a, b) => assert.ok(Math.abs(a - b) < 1e-12, `${a} ${b}`);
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

function series(values, change = () => ({})) {
	return values.map(([estimate, part], i) => ({
		...point(estimate, { friction: part }),
		tick: (0xffffff00 + 400 * i) >>> 0,
		...change(i),
	}));
}

test("in-view statistics distinguish a signed offset from variation", () => {
	const rows = series([
		[1000, 1100],
		[1000, 700],
	]);
	const { rms, residual } = summary([null, point(9e6, null), ...rows]);
	close(rms.friction, Math.hypot(44, 28) / Math.SQRT2);
	close(rms.torque, 40);
	close(rms.unexplained, Math.sqrt(80));
	assert.equal(rms.gravity, undefined);
	close(residual.rms, Math.sqrt(80));
	close(residual.mean, 4);
	close(residual.sigma, 8);
	const { values, mean, sigma } = residualSeries(rows);
	close(values[1], residual.rms);
	close(mean[1], residual.mean);
	close(sigma[1], residual.sigma);
	assert.equal(summary([]).residual, null);
});

test("a constant residual stays visible as the total falls to zero", () => {
	const rows = series([
		[1e6, 1e6 + 100],
		[100, 200],
		[0, 100],
	]);
	const { values, mean, sigma } = residualSeries(rows);
	assert.deepEqual(values, [4, 4, 4]);
	assert.deepEqual(mean, [-4, -4, -4]);
	assert.deepEqual(sigma, [0, 0, 0]);
	assert.deepEqual(summary(rows).residual, { rms: 4, mean: -4, sigma: 0 });
});

test("the trailing two seconds include off-screen samples across tick wrap", () => {
	const rows = series([[5000, 0], ...Array(100).fill([1000, 1000])]);
	const { values, mean, sigma } = residualSeries(rows, false, 99);
	close(values[0], 20);
	close(mean[0], 2);
	close(sigma[0], Math.sqrt(396));
	assert.equal(values[1], 0);
	assert.equal(mean[1], 0);
	assert.equal(sigma[1], 0);
});

test("gaps, missing parts and run changes reset the rolling statistics", () => {
	const rows = series(Array(8).fill([0, 100]));
	for (const row of rows.slice(1)) row.tick += 1000;
	rows[2].run++;
	rows[4] = null;
	rows[6].unexplained = undefined;
	for (const i of [1, 3, 5, 7]) rows[i].unexplained = 0.012;
	const { values, mean, sigma } = residualSeries(rows);
	assert.deepEqual(values, [4, 12, 4, 12, null, 12, null, 12]);
	assert.deepEqual(mean, [-4, 12, -4, 12, null, 12, null, 12]);
	assert.deepEqual(sigma, [0, 0, 0, 0, null, 0, null, 0]);
});

test("mA uses each run's torque constant before combining samples", () => {
	const rows = series(Array(2).fill([0, 100]), (i) => ({
		run: i + 1,
		nmA: i + 1,
	}));
	assert.deepEqual(residualSeries(rows, true).values, [4, 2]);
	const { rms, residual } = summary(rows, true);
	close(rms.unexplained, Math.sqrt(10));
	close(residual.rms, Math.sqrt(10));
	assert.equal(residual.mean, -3);
	assert.equal(residual.sigma, 1);
});

test("time series, spectrum and unexplained RMS share milli-units", () => {
	const rows = Array.from({ length: 128 }, (_, i) => ({
		...point(1000 * Math.sin((2 * Math.PI * i) / 16), { friction: 0 }),
		time: i / 64,
	}));
	for (const [amps, peak] of [
		[false, 40],
		[true, 20],
	]) {
		const torque = rows.map((p) => partValue(p, "torque", amps));
		close(torque[4], peak);
		const { hz, amplitude } = spectrum(rows, { torque });
		close(amplitude.torque[hz.indexOf(4)], peak);
		close(summary(rows, amps).residual.rms, peak / Math.SQRT2);
	}
});
