import assert from "node:assert/strict";
import test from "node:test";
import { setImmediate } from "node:timers/promises";
import { learningEditor } from "../../src/robot/dashboard/motor-learning.js";

test("only the latest saved sweep can be rehearsed", async (t) => {
	const nodes = {};
	const editor = new EventTarget();
	nodes["learn-editor"] = editor;
	globalThis.Option = class {};
	globalThis.window = new EventTarget();
	globalThis.document = {
		getElementById(id) {
			nodes[id] ??= {
				append() {},
				classList: { add() {}, remove() {} },
			};
			return nodes[id];
		},
		createElement() {
			return {
				add() {},
				validity: { valid: true },
				set id(value) {
					nodes[value] = this;
				},
				append() {},
			};
		},
	};
	t.after(() => {
		delete globalThis.document;
		delete globalThis.window;
		delete globalThis.Option;
	});
	const writes = [];
	t.mock.method(
		globalThis,
		"fetch",
		(_url, options) =>
			new Promise((resolve) =>
				writes.push({ body: JSON.parse(options.body), resolve }),
			),
	);
	const spec = {
		version: "first",
		rates: [500],
		trace_samples: 4096,
		fields_learn: {
			sample_hz: ["Recording", 100, 1000, 1],
			start_hz: ["Start", 0.1, 4, 0.001],
			end_hz: ["End", 0.1, 4, 0.001],
			duration_ms: ["Duration", 2000, 40000, 100],
		},
		values: { sample_hz: 500, start_hz: 0.5, end_hz: 3, duration_ms: 4000 },
	};
	const form = learningEditor(
		spec,
		{ save_delay_ms: 300, settings_request_ms: 5000 },
		() => {},
	);
	function edit(ms) {
		nodes["learn-duration_ms"].value = ms;
		editor.dispatchEvent(new Event("input"));
		window.dispatchEvent(new Event("pagehide"));
	}
	edit(9000);
	assert.equal(writes.length, 0);
	assert.match(nodes["learn-save"].textContent, /lower the recording rate/);
	edit(5000);
	edit(6000);
	assert.equal(writes.length, 1);
	assert.equal(writes[0].body.values.duration_ms, 5000);
	writes[0].resolve({ ok: true, json: async () => ({ version: "second" }) });
	await setImmediate();
	assert.equal(form.dirty, true);
	assert.deepEqual(writes[1].body, {
		version: "second",
		values: { sample_hz: 500, start_hz: 0.5, end_hz: 3, duration_ms: 6000 },
	});
	writes[1].resolve({ ok: true, json: async () => ({ version: "third" }) });
	await setImmediate();
	assert.equal(form.dirty, false);
	assert.equal(spec.version, "third");
	edit(7000);
	writes[2].resolve({ ok: false, json: async () => ({ error: "Reload" }) });
	await setImmediate();
	assert.equal(form.dirty, true);
	assert.match(nodes["learn-save"].textContent, /Reload/);
});
