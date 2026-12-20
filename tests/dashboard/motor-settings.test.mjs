import assert from "node:assert/strict";
import test from "node:test";
import { sharedSettings } from "../../src/robot/dashboard/motor-settings.js";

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
