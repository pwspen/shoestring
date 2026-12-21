import assert from "node:assert/strict";
import test from "node:test";
import {
	constraints,
	historyPoint,
	plotSeries,
	responseBlock,
} from "../../src/robot/dashboard/motor-chart.js";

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

test("one second averages the last 50 signed reports without changing raw history", () => {
	const rows = Array.from({ length: 51 }, (_, i) => ({
		...sample(i, 0),
		q: i === 0 ? 900 : i % 2 ? -40 : 80,
		target: 2 * i,
		accel: i,
		accelError: -i,
		velocity: i,
		high: i,
	}));
	for (const row of rows) row.error = row.target - row.q;
	const last = (key) => plotSeries(rows, key, 1000).values.at(-1);
	assert.equal(last("q"), 20);
	assert.equal(last("target"), 51);
	assert.equal(last("error"), 31);
	assert.equal(last("accel"), 25.5);
	assert.equal(last("accelError"), -25.5);
	assert.equal(last("velocity"), 50);
	assert.equal(last("high"), 50);
	assert.equal(plotSeries(rows, "q", 0).values.at(-1), 80);
	assert.equal(plotSeries(rows, "q", 1000).values[1], 430);
	assert.equal(plotSeries(rows, "q", 1000, 50).sigma[0], 60);
	assert.equal(plotSeries(rows, "velocity", 1000).sigma, undefined);
	assert.equal(plotSeries(rows, "q", 0).sigma, undefined);
});

test("population spread uses the same window as the mean for each signal", () => {
	const rows = [-1, 1, -1, 1].map((sign, i) => ({
		...sample(i, 0),
		q: 100 + sign * 150,
		target: 180 + sign * 20,
		error: 80 - sign * 130,
		accel: sign * 0.5,
		accelError: 0,
	}));
	for (const [key, deviation] of Object.entries({
		q: 150,
		target: 20,
		error: 130,
		accel: 0.5,
		accelError: 0,
	})) {
		const { sigma } = plotSeries(rows, key, 250);
		assert.equal(sigma[0], null);
		assert.equal(sigma[3], deviation);
	}
});

test("averages use device time across tick wrap and restart at gaps and state changes", () => {
	const point = (i, q, state) => ({ ...sample(i, 0, state), q });
	const rows = [
		point(0, 10),
		point(1, 20),
		point(2, 30),
		point(3, 40),
		point(4, 50),
		point(5, 60),
		point(7, 70),
		null,
		point(8, 80),
		point(9, null),
		point(10, 90),
		{ ...point(11, 100), run: 8 },
		{ ...point(12, 0, "stopping"), run: 8 },
		{ ...point(13, 300, "fault"), run: 8 },
	];
	const { values, sigma } = plotSeries(rows, "q", 100);
	assert.equal(sigma[1], 5);
	assert.equal(sigma[5], Math.sqrt(200));
	assert.deepEqual(sigma.slice(6), Array(8).fill(null));
	assert.deepEqual(values, [
		10,
		15,
		20,
		25,
		30,
		40,
		70,
		null,
		80,
		null,
		90,
		100,
		0,
		300,
	]);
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

test("SERVO7 uses the actual paused ramp and keeps model values separate", () => {
	const prev = { ...sample(1, 100), version: 7, reference_mrpm: 110 };
	const now = {
		...sample(2, 100),
		version: 7,
		reference_mrpm: 110,
		predicted_q_ma: 103,
		residual_rms_ma: 15,
		headroom_mv: 3,
		disturbance_mrad_s2: -14600,
	};
	const row = historyPoint(now, prev, {
		mode: 1,
		b0: 14600,
		accel: 10000,
		goal: 6000,
	});
	assert.equal(row.accelError, 0);
	assert.equal(row.torque, -0.1);
	assert.equal(row.prediction, 103);
	assert.equal(row.residual, 15);
	assert.equal(row.headroom, 3);
	assert.equal(historyPoint(now, prev, { mode: 0, b0: 0 }).torque, undefined);
	assert.equal(
		historyPoint({ ...now, state: "idle" }, prev).prediction,
		undefined,
	);
	assert.equal(constraints(6), "q voltage limit · Blocked hold");
	assert.equal(responseBlock(now), "");
	const trip = {
		...now,
		state: "fault",
		fault: "Q_RESPONSE",
		block_request_ma: -400,
		block_q_ma: -20,
		block_rail_ticks: 192,
	};
	assert.match(responseBlock(trip), /-20 mA vs -400 mA.*192\/200/);
	assert.equal(historyPoint({ ...trip, fault: "I2T" }, prev).q, 120);
});

test("Rust telemetry uses measured ramp, disturbance gain and voltage margin", () => {
	const reading = {
		...sample(2, 150),
		version: 8,
		headroom_mv: 438,
		disturbance_mrad_s2: -1490,
		reference_mrpm: 200,
	};
	const point = historyPoint(
		reading,
		{ ...sample(1, 100), reference_mrpm: 100 },
		{ mode: 1, b0: 14900 },
	);
	assert.equal(point.headroom, 438);
	assert.equal(point.torque, -0.01);
	assert.ok(Math.abs(point.accelError - 15) < 1e-6);
	assert.equal(point.prediction, undefined);
});
