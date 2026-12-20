import assert from "node:assert/strict";
import test from "node:test";
import {
	cycles,
	overview,
	traceCsv,
} from "../../src/robot/dashboard/motor-trace.js";

function row(flags, tracking, quiet) {
	return [
		0,
		-93,
		70,
		-480,
		70,
		1563,
		2000,
		1960,
		1234,
		-157,
		tracking,
		quiet,
		flags,
		64,
	];
}
test("stop timestamps, inherited tracking and reset statistics use actual cycles", () => {
	const data = {
		last_tick: 1,
		run: 12,
		qe: 250,
		de: 175,
		rows: [row(0, 199, 0), row(1, 0, 0), row(3, 0, 1), row(7, 0, 0)],
	};
	const p = cycles(data);
	assert.deepEqual(
		p.map((x) => x.tick),
		[4294967294, 4294967295, 0, 1],
	);
	assert.deepEqual(
		p.map((x) => x.ms),
		[-0.05, 0, 0.05, 0.1],
	);
	assert.equal(p[0].qLimit, 250);
	assert.equal(p[1].qLimit, 160);
	assert.equal(p[1].dLimit, 175);
	assert.equal(p[1].exactZero, false);
	assert.equal(p[3].sum, 163);
	assert.equal(p[3].error, 93);
	assert.equal(p[3].rpm, -1.57);
	assert.deepEqual(overview(p), {
		elapsed: 0.15,
		zero: 0.1,
		resets: 1,
		lastReset: 0.1,
		longest: 1,
		peak: 199,
		carry: 199,
		clipped: 1,
	});
	const lines = traceCsv(data, p).trim().split("\r\n");
	assert.equal(lines.length, 5);
	assert.match(lines[0], /tick,ms,stopping/);
	assert.match(lines[4], /^1,0.1,true,0,-93,70,163/);
});
test("drive tracking fault has no fictitious stop", () => {
	const p = cycles({
		last_tick: 10,
		qe: 160,
		de: 180,
		rows: [row(0, 199, 0), row(0, 200, 0)],
	});
	assert.deepEqual(
		p.map((x) => x.ms),
		[-0.05, 0],
	);
	const stats = overview(p);
	assert.equal(stats.elapsed, 0);
	assert.equal(stats.zero, null);
	assert.equal(stats.peak, 200);
});
