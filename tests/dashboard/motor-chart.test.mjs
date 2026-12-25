import assert from "node:assert/strict";
import test from "node:test";
import {
	apertureDetail,
	constraints,
	historyPoint,
	latest,
	plotSeries,
	restartDetail,
} from "../../src/robot/dashboard/motor-chart.js";

function sample(i, speed, state = "drive") {
	return {
		time: i * 0.02,
		gapTicks: 600,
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
		const command = { mode: 1 };
		const first = { ...sample(1, 0), reference_mrpm: sign * 10 };
		const second = { ...sample(2, sign * 10), reference_mrpm: sign * 30 };
		historyPoint(first, sample(0, 0, "offsets"), command);
		const ramp = historyPoint(second, first, command);
		assert.ok(Math.abs(ramp.accelError - sign * 3) < 1e-8);
		const cruise = historyPoint(
			{ ...sample(3, sign * 20), reference_mrpm: sign * 30 },
			second,
			command,
		);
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
		fault: "I2T",
	};
	const p = historyPoint(trip, prev);
	assert.equal(p.error, 163);
	for (const fault of ["Q_EXCESS", "Q_RESPONSE", "TRACK_D", "DECAY"]) {
		assert.equal(historyPoint({ ...trip, fault }, prev).error, 163);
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
		{ mode: 1, b0: 14900, nm_a: 2 },
	);
	assert.equal(point.headroom, 438);
	assert.equal(point.torque, -0.02);
	assert.ok(Math.abs(point.accelError - 15) < 1e-6);
	assert.equal(constraints(18), "q voltage limit · Speed limit");
});

test("formula overlays keep raw output units and the separate q demand", () => {
	const s = { ...sample(1, 1000), formula_target: -1500 };
	const point = (mode) => historyPoint(s, null, { mode });
	assert.equal(point(1).pathVelocity, -9);
	assert.equal(point(2).pathAngle, -1.5);
	for (const mode of [0, 8]) {
		assert.equal(point(mode).pathCurrent, -1500);
		assert.equal(point(mode).target, 70);
	}
	assert.equal(point(2).pathCurrent, undefined);
});

test("the large readout averages the newest reports of this run and state", () => {
	const rows = [
		{ ...sample(0, 0), q: 900, run: 6 },
		null,
		...Array.from({ length: 60 }, (_, i) => ({
			...sample(i + 1, 0),
			q: i % 2 ? 50 : 150,
		})),
	];
	assert.deepEqual(latest(rows, "q", 1000), { value: 100, sigma: 50 });
	assert.deepEqual(latest(rows, "q", 0), { value: 50, sigma: null });
	assert.equal(latest(rows, "q", 5000).value, 100);
	assert.equal(
		latest([...rows, { ...rows.at(-1), q: null }], "q", 0).value,
		null,
	);
	assert.equal(latest([], "q", 0).value, null);
});

test("aperture shows only mismatches with pre-shutdown timing", () => {
	const fault = "APERTURE";
	const aperture = {
		phase: "offsets",
		count: 3101,
		direction: "up",
		actual: { PA8: 1, PB12: 0, PB13: 0 },
		expected: { PA8: 0, PB12: 1, PB13: 0 },
	};
	const detail = apertureDetail({ fault, aperture });
	assert.match(detail, /offsets · TIM1 3101 counting up/);
	assert.match(detail, /PA8 read high, expected low/);
	assert.match(detail, /PB12 \(gate\) read low, expected high/);
	assert.doesNotMatch(detail, /PB13/);
	assert.match(apertureDetail({ fault }), /No pin snapshot/);
	assert.equal(apertureDetail({ fault: "SPEED" }), "");
});

test("restart shows disabled pins and pending readback without claiming success", () => {
	const pending = { compare: [2100, 2100, 2100], ccer: 1365, bdtr: 32852 };
	const stage = {
		phase: "restart pause",
		count: 3829,
		direction: "down",
		actual: { PB12: 0, PB15: 0 },
		compare: [0, 0, 0],
		ccer: 0,
		bdtr: 0,
	};
	const text = restartDetail({
		restart: { stages: [stage], handoff: 1926, pending },
	});
	assert.match(text, /incomplete/);
	assert.match(text, /1926 rising/);
	assert.match(text, /high pins none/);
	assert.match(text, /2100\/2100\/2100 · CCER 0x555 · BDTR 0x8054/);
	assert.equal(restartDetail({}), "");
});
