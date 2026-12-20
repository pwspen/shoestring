import assert from "node:assert/strict";
import test from "node:test";
import { historyPoint } from "../../src/robot/dashboard/motor-chart.js";

function sample(i, speed, state = "drive") {
	return {
		time: i * 0.02,
		tick: (0xffffff00 + 400 * i) >>> 0,
		run: 7,
		state,
		speed,
		position: 1234,
		q: 120,
		target: 70,
		qe: 160,
	};
}

test("motion uses output degrees, signed velocity and wrapped device ticks", () => {
	const p = historyPoint(sample(1, -1000), sample(0, -900));
	assert.equal(p.angle, 1.234);
	assert.equal(p.velocity, -6);
	assert.equal(p.accel, -30);
	assert.equal(p.accelError, null);
	assert.equal(p.error, -50);
	assert.deepEqual([p.low, p.high], [-160, 160]);
});

test("velocity acceleration error follows the signed ramp, then cruise", () => {
	for (const sign of [-1, 1]) {
		const command = { goal: sign * 30, accel: 1000 };
		const first = sample(1, 0);
		const second = sample(2, sign * 10);
		historyPoint(first, sample(0, 0, "offsets"), command);
		const ramp = historyPoint(second, first, command);
		assert.ok(Math.abs(ramp.accelError - sign * 3) < 1e-8);
		const cruise = historyPoint(sample(3, sign * 20), second, command);
		assert.ok(Math.abs(cruise.accelError + sign * 3) < 1e-8);
		const stop = historyPoint(sample(3, 0, "stopping"), second, command);
		assert.equal(stop.accelError, null);
	}
});

test("missing reports and new runs cannot produce acceleration spikes", () => {
	const prev = sample(0, 2000);
	for (const next of [sample(0, 0), sample(2, 0), { ...sample(1, 0), run: 8 }])
		assert.equal(historyPoint(next, prev).accel, null);
});

test("tracking and decay retain the final current error", () => {
	const prev = sample(0, 0);
	const trip = {
		...sample(1, 1000, "fault"),
		target: 267,
		q: 104,
		fault: "TRACK_Q",
	};
	const p = historyPoint(trip, prev);
	assert.equal(p.error, 163);
	for (const fault of ["Q_EXCESS", "Q_RESPONSE", "TRACK_D", "DECAY"]) {
		assert.equal(historyPoint({ ...trip, version: 5, fault }, prev).error, 163);
	}
	const decay = historyPoint(
		{ ...trip, fault: "DECAY", target: 0, q: 93, d: 70 },
		prev,
	);
	assert.equal(decay.error, -93);
	assert.equal(decay.accel, null);
	assert.equal(p.accel, null);
	for (const state of ["idle", "test", "offsets", "fault"]) {
		const row = historyPoint({ ...trip, state, fault: "TIMEOUT" }, prev);
		assert.deepEqual(
			[row.target, row.q, row.error, row.high, row.low],
			Array(5).fill(null),
		);
	}
});
