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
		trace_samples: 4096,
		fields_learn: {
			sample_rate: {
				label: "Recording",
				min: 100,
				max: 1000,
				step: 1,
				choices: [500],
			},
			start_frequency: { label: "Start", min: 0.001, max: null, step: 0.001 },
			end_frequency: { label: "End", min: 0.001, max: null, step: 0.001 },
			duration: { label: "Duration", unit: "ms", min: 1, max: null, step: 1 },
		},
		values: {
			sample_rate: 500,
			start_frequency: 0.5,
			end_frequency: 3,
			duration: 4000,
		},
	};
	const layout = {
		"learn-sweep": [
			"duration",
			"sample_rate",
			"start_frequency",
			"end_frequency",
		],
		"learn-limits": [],
		"learn-fit": [],
	};
	const form = learningEditor(
		spec,
		layout,
		{ save_delay_ms: 300, settings_request_ms: 5000 },
		() => {},
	);
	function edit(ms) {
		nodes["learn-duration"].value = ms;
		editor.dispatchEvent(new Event("input"));
		window.dispatchEvent(new Event("pagehide"));
	}
	edit(9000);
	assert.equal(writes.length, 0);
	assert.match(nodes["learn-save"].textContent, /lower sample_rate/);
	edit(5000);
	edit(6000);
	assert.equal(writes.length, 1);
	assert.equal(writes[0].body.values.duration, 5000);
	writes[0].resolve({ ok: true, json: async () => ({ version: "second" }) });
	await setImmediate();
	assert.equal(form.dirty, true);
	assert.deepEqual(writes[1].body, {
		version: "second",
		values: {
			sample_rate: 500,
			start_frequency: 0.5,
			end_frequency: 3,
			duration: 6000,
		},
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
