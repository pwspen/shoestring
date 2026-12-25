import assert from "node:assert/strict";
import test from "node:test";
import { spectrum } from "../../src/robot/dashboard/motor-spectrum.js";

const rows = (n) =>
	Array.from({ length: n }, (_, i) => ({ time: i / 64, run: 1 }));
const wave = (hz, t) => Math.sin(2 * Math.PI * hz * t);

test("single-sided peak amplitudes keep their units and exclude DC", () => {
	const points = rows(128);
	const { hz, amplitude } = spectrum(points, {
		torque: points.map(({ time }) => 100 + 3 * wave(5, time) - wave(12, time)),
		gravity: points.map(({ time }) => 2 * wave(5, time)),
		friction: points.map((_, i) => (i % 2 ? -1 : 1)),
		link: points.map(() => null),
	});
	assert.equal(hz[0], 0.5);
	assert.equal(hz.at(-1), 32);
	assert.ok(Math.abs(amplitude.torque[hz.indexOf(5)] - 3) < 1e-10);
	assert.ok(Math.abs(amplitude.torque[hz.indexOf(12)] - 1) < 1e-10);
	assert.ok(Math.abs(amplitude.gravity[hz.indexOf(5)] - 2) < 1e-10);
	assert.ok(Math.abs(amplitude.friction.at(-1) - 1) < 1e-10);
	assert.equal(amplitude.link, undefined);
});

test("Max Hz keeps the original bins and excludes a stronger high peak", () => {
	const points = rows(128);
	const lines = {
		torque: points.map(({ time }) => wave(2, time) + 10 * wave(12, time)),
	};
	const full = spectrum(points, lines);
	const band = spectrum(points, lines, 2.5);
	assert.equal(band.limit, 32);
	assert.equal(band.endHz, 2.5);
	assert.deepEqual(band.hz, [0.5, 1, 1.5, 2, 2.5]);
	assert.deepEqual(band.amplitude.torque, full.amplitude.torque.slice(0, 5));
	const peak = Math.max(...band.amplitude.torque);
	assert.equal(band.hz[band.amplitude.torque.indexOf(peak)], 2);
	assert.ok(Math.abs(peak - 1) < 1e-10);
	assert.deepEqual(spectrum(points, lines, 100), full);
});

test("Max Hz can fall between bins or below the first frequency", () => {
	const points = rows(128);
	const lines = { torque: points.map(({ time }) => wave(1, time)) };
	const band = spectrum(points, lines, 0.8);
	assert.equal(band.endHz, 0.8);
	assert.deepEqual(band.hz, [0.5]);
	assert.deepEqual(spectrum(points, lines, 0.2).hz, []);
});

test("jittered, non-power-of-two windows use the device clock and Hann gain", () => {
	const points = rows(193);
	for (let i = 1; i < points.length - 1; i++)
		points[i].time += 0.003 * Math.sin(i / 9);
	const { hz, amplitude } = spectrum(points, {
		torque: points.map(({ time }) => 10 + wave(4, time)),
	});
	const top = Math.max(...amplitude.torque);
	assert.equal(hz[amplitude.torque.indexOf(top)], 4);
	assert.ok(Math.abs(top - 1) < 0.02);
	assert.ok(amplitude.torque[hz.indexOf(8)] < 0.005);
});

test("independent runs and gaps never create a step or cancel opposite phases", () => {
	const points = rows(193);
	points[64] = null;
	for (let i = 129; i < points.length; i++) points[i].run = 2;
	const { hz, amplitude } = spectrum(points, {
		torque: points.map((p, i) => p && (i < 64 ? 12 : p.run * 100)),
		link: points.map((p, i) => p && (i < 64 ? 1 : -1) * wave(8, p.time)),
	});
	assert.equal(Math.max(...amplitude.torque), 0);
	assert.ok(Math.abs(amplitude.link[hz.indexOf(8)] - 1) < 1e-10);
});

test("missing components are split separately and power is weighted by duration", () => {
	const points = rows(193);
	const { hz, amplitude } = spectrum(points, {
		link: points.map(({ time }, i) =>
			i === 64 ? null : (i < 64 ? 2 : 1) * wave(8, time),
		),
		torque: points.map(({ time }) => wave(8, time)),
	});
	assert.ok(Math.abs(amplitude.link[hz.indexOf(8)] - Math.sqrt(2)) < 1e-10);
	assert.ok(Math.abs(amplitude.torque[hz.indexOf(8)] - 1) < 0.001);
});

test("empty, hidden and very short stretches give no spectrum", () => {
	assert.equal(spectrum([], {}), null);
	assert.equal(spectrum(rows(64), { torque: Array(64).fill(null) }), null);
	assert.equal(spectrum(rows(7), { torque: Array(7).fill(3) }), null);
});
