import assert from "node:assert/strict";
import test from "node:test";
import {
	historyRows,
	runCsv,
} from "../../src/robot/dashboard/motor-history.js";

const run = {
	started: 1700000000,
	version: 8,
	gap_ticks: 600,
	settings: { mode: 1, goal: 20599, accel: 1000 },
	outcome: "Fault · DECAY",
	stop: { reason: "Dashboard", elapsed: 0.03 },
	gaps: false,
	samples: ["offsets", "drive", "drive", "fault"].map((state, i) => ({
		state,
		tick: (0xffffff00 + i * 400) >>> 0,
		run: 17,
		speed: i * 20,
		reference_mrpm: i * 20,
		q: 98,
		d: -152,
		target: 0,
		fault: i === 3 ? "DECAY" : "OK",
	})),
};

test("history follows device time across wrap and preserves the raw terminal report", () => {
	const rows = historyRows(run);
	assert.equal(rows[0].q, null);
	assert.equal(rows.at(-1).time, 0.06);
	assert.equal(rows.at(-1).q, 98);
	assert.equal(rows[2].accelError, 0);
	assert.equal(run.samples[0].q, 98);
});

test("CSV records settings, server stop and unaveraged reports", () => {
	const lines = runCsv(run).trim().split("\r\n");
	assert.equal(lines.length, 5);
	assert.match(lines[0], /stop_source,stop_server_s,gaps,set_mode,set_goal/);
	assert.match(lines[4], /"Dashboard","0.03"/);
	assert.match(lines[4], /"98","-152","0","DECAY"/);
	assert.match(runCsv({ ...run, samples: [] }), /Fault · DECAY/);
	assert.match(runCsv({ ...run, samples: [{ fault: "=bad" }] }), /"'=bad"/);
});

test("recorded poll cadence determines whether to bridge a slow report", () => {
	const samples = run.samples.map((s, i) => ({ ...s, tick: 800 * i }));
	const slow = historyRows({ ...run, samples, gap_ticks: 1200 });
	assert.equal(slow[2].accel, 3);
	assert.equal(historyRows({ ...run, samples, gap_ticks: 600 })[2].accel, null);
});
