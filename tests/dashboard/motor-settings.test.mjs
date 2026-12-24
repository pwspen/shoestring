import assert from "node:assert/strict";
import test from "node:test";
import {
	cyclePreview,
	Profiles,
	sharedSettings,
} from "../../src/robot/dashboard/motor-settings.js";

const display = {
	settings_request_ms: 5000,
	save_delay_ms: 350,
	saved_notice_ms: 1800,
};

test("a superseded acknowledgement never says Saved", async (t) => {
	t.mock.timers.enable({ apis: ["setTimeout"] });
	const writes = [];
	const messages = [];
	let gain = 100;
	t.mock.method(
		globalThis,
		"fetch",
		(_path, options) =>
			new Promise((resolve) =>
				writes.push({ gain: JSON.parse(options.body).vp, resolve }),
			),
	);
	const prefs = sharedSettings(
		display,
		() => ({ vp: gain }),
		() => {},
		(text) => messages.push(text),
	);
	prefs.edit();
	const first = prefs.flush();
	assert.equal(messages.includes("Saved"), false);
	gain = 200;
	prefs.edit();
	assert.equal(writes.length, 1);
	writes[0].resolve(Response.json({ saved: true }));
	await first;
	assert.equal(messages.includes("Saved"), false);
	assert.deepEqual(
		writes.map((w) => w.gain),
		[100, 200],
	);
	writes[1].resolve(Response.json({ saved: true }));
	await new Promise((resolve) => setImmediate(resolve));
	assert.equal(messages.at(-1), "Saved");
	t.mock.timers.tick(2000);
	assert.equal(messages.at(-1), "");
});

test("invalid edits and failed saves cannot give a success toast", async (t) => {
	t.mock.timers.enable({ apis: ["setTimeout"] });
	let value = null;
	const messages = [];
	const request = t.mock.method(globalThis, "fetch", async () =>
		Response.json({ saved: false }),
	);
	const prefs = sharedSettings(
		display,
		() => value,
		() => {},
		(text) => messages.push(text),
	);
	prefs.edit();
	await prefs.flush();
	assert.equal(request.mock.callCount(), 0);
	value = { ma: 200 };
	prefs.edit();
	await prefs.flush();
	assert.equal(request.mock.callCount(), 1);
	assert.equal(messages.includes("Saved"), false);
	assert.match(messages.at(-1), /not saved/);
});

test("saved gain and sweep target survive changing modes and reloading", () => {
	const schema = {
		packet: { b0: 0, mrpm: 0 },
		fields: {
			b0: { scale: 100 },
			rpm: { scale: 1000 },
			sweep: { scale: 1000 },
			mrpm: { scale: 1000 },
		},
		defaults: {
			mode: "gravity",
			shared: { b0: null },
			modes: {
				gravity: { sweep: 5000, mrpm: 15000 },
				velocity: { rpm: 250, mrpm: 60000 },
				impedance: { mrpm: 1000 },
			},
		},
		modes: {
			gravity: { wire: 1, target: "sweep", active: ["sweep", "b0", "mrpm"] },
			velocity: { wire: 1, target: "rpm", active: ["rpm", "b0", "mrpm"] },
			impedance: {
				wire: 3,
				active: ["mrpm", "angle", "feed"],
				live: ["angle", "feed"],
			},
		},
	};
	const first = new Profiles(schema);
	assert.equal(first.get("b0"), "");
	first.set("b0", "145.23");
	first.set("sweep", "-7.5");
	first.data.mode = "velocity";
	first.set("rpm", "2");
	first.data.mode = "impedance";
	assert.deepEqual(first.keys, ["mrpm"]);
	assert.equal(first.command().b0, 0);
	const restored = new Profiles(schema, JSON.parse(JSON.stringify(first.data)));
	restored.data.mode = "gravity";
	assert.deepEqual(restored.command(), {
		mode: 1,
		goal: -7500,
		b0: 14523,
		mrpm: 15000,
	});
	restored.data.mode = "velocity";
	assert.equal(restored.get("b0"), 145.23);
	assert.equal(restored.get("rpm"), 2);
	restored.set("b0", "");
	assert.equal(restored.data.shared.b0, null);
});

test("one ramp follows velocity, sweep and oscillation through edits and reloads", () => {
	const schema = {
		packet: { ramp: 1000 },
		fields: { ramp: { scale: 1000 } },
		defaults: {
			mode: "velocity",
			shared: { ramp: 1000 },
			modes: { gravity: {}, velocity: {}, oscillate: {}, position: {} },
		},
		modes: {
			velocity: { wire: 1, active: ["ramp"] },
			gravity: { wire: 1, active: ["ramp"] },
			oscillate: { wire: 6, active: ["ramp"] },
			position: { wire: 2, active: [] },
		},
	};
	const first = new Profiles(schema);
	first.set("ramp", "3.125");
	first.data.mode = "gravity";
	assert.equal(first.command().ramp, 3125);
	first.set("ramp", "2.75");
	const restored = new Profiles(schema, first.data);
	for (const mode of ["oscillate", "velocity", "gravity"]) {
		restored.data.mode = mode;
		assert.equal(restored.get("ramp"), 2.75);
		assert.equal(restored.command().ramp, 2750);
	}
	restored.data.mode = "position";
	assert.equal(restored.command().ramp, schema.packet.ramp);
});

test("teaching needs a current endpoint and previews the faster round trip", () => {
	const plan = {
		a: 0,
		b: 32768,
		profile: "sine",
		period: 5000,
		second_period: 3000,
	};
	const limits = { travel: 100, speed: 20, ramp: 40, b0: 150, peak: 200 };
	const firmware = {
		oscillate: { start_counts: 36 },
	};
	const check = (teach, changes = {}, bounds = {}) =>
		cyclePreview(
			{ ...plan, ...changes },
			{ teach, checked: true },
			{ ...limits, ...bounds },
			firmware,
		);
	assert.match(check(null).issue, /Update/);
	assert.match(check(37).issue, /Return/);
	assert.equal(check(36).issue, "");
	assert.match(check(32768).preview, /15.708 rpm and 32.899 rpm/);
	assert.match(check(0, { profile: "constant" }).issue, /speed/);
	assert.match(
		check(0, { profile: "constant", second_period: 0 }).preview,
		/12.000 rpm and 9.600 rpm/,
	);
	assert.match(check(0, {}, { travel: 90 }).issue, /travel/);
	assert.match(check(0, {}, { b0: 1 }).issue, /current/);
});
