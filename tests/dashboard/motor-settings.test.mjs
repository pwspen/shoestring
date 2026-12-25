import assert from "node:assert/strict";
import test from "node:test";
import {
	betweenMarks,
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

const modeSchema = {
	packet: { b0: 0, speed: 0, ramp: 1000 },
	fields: {
		b0: { scale: 100 },
		speed: { scale: 1000 },
		ramp: { scale: 1000 },
	},
	defaults: {
		mode: "velocity",
		shared: { b0: null, ramp: 1000 },
		modes: { velocity: { speed: 60000 }, position: { speed: 1000 } },
		formulas: { velocity: { text: "8" }, position: { text: "5*t" } },
	},
	modes: {
		velocity: { wire: 1, active: ["b0", "speed", "ramp"] },
		position: { wire: 2, active: ["b0", "speed"] },
		balance: { wire: 7, active: [], fixed: { speed: 5 } },
	},
};

test("shared gain, own limit and formula survive changing modes and reloading", () => {
	const first = new Profiles(modeSchema);
	assert.equal(first.get("b0"), "");
	first.set("b0", "145.23");
	first.set("ramp", "2.75");
	first.data.mode = "position";
	first.set("speed", "2");
	first.formula.text = "3*t";
	const restored = new Profiles(
		modeSchema,
		JSON.parse(JSON.stringify(first.data)),
	);
	assert.equal(restored.formula.text, "3*t");
	assert.deepEqual(restored.command(), {
		mode: 2,
		goal: 0,
		b0: 14523,
		speed: 2000,
		ramp: 1000,
	});
	restored.data.mode = "velocity";
	assert.equal(restored.formula.text, "8");
	assert.equal(restored.command().ramp, 2750);
	assert.equal(restored.command().speed, 60000);
	restored.set("b0", "");
	assert.equal(restored.data.shared.b0, null);
	assert.equal(modeSchema.defaults.shared.ramp, 1000);
});

test("a mode without saved fields still builds its fixed command", () => {
	const profiles = new Profiles(modeSchema);
	profiles.data.mode = "balance";
	assert.equal(profiles.formula, undefined);
	assert.deepEqual(profiles.command(), {
		mode: 7,
		goal: 0,
		b0: 0,
		speed: 5,
		ramp: 1000,
	});
});

test("marks become one round trip from the nearer end", () => {
	const quarter = 32768;
	assert.equal(betweenMarks({ a: 0, b: quarter }, 0), "45*(1-cos(2*pi*t/T))");
	assert.equal(
		betweenMarks({ a: 0, b: quarter }, quarter),
		"-45*(1-cos(2*pi*t/T))",
	);
	// Started just past A, so the first move returns to it.
	assert.match(betweenMarks({ a: 0, b: quarter }, 364), /^-1 \+ 45\*/);
});
