// Only the acknowledged profile may be rehearsed. Serialize writes so a slow
// response cannot replace a newer draft or re-enable the drive mid-edit.
export function learningEditor(spec, display, changed) {
	const editor = document.getElementById("learn-editor");
	const status = document.getElementById("learn-save");
	const summary = document.getElementById("learn-summary");
	const controls = {};
	let dirty = false,
		pending = false,
		timer,
		revision = 0;
	for (const [key, [label, min, max, step]] of Object.entries(
		spec.fields_learn,
	)) {
		const row = document.createElement("label");
		row.textContent = label;
		const rate = key === "sample_hz";
		const field = document.createElement(rate ? "select" : "input");
		field.id = `learn-${key}`;
		if (rate) {
			for (const hz of spec.rates) field.add(new Option(hz, hz));
		} else {
			Object.assign(field, { type: "number", min, step, required: true });
			if (max != null) field.max = max;
		}
		field.value = spec.values[key];
		controls[key] = field;
		row.append(field);
		const group = [
			"peak_ma",
			"sustained_ma",
			"speed_rpm",
			"travel_deg",
			"upper_stop_deg",
			"axis_v",
		].includes(key)
			? "limits"
			: ["min_span_deg", "holdout_ms"].includes(key)
				? "fit"
				: "sweep";
		document.getElementById(`learn-${group}`).append(row);
	}
	function draft() {
		const values = {};
		for (const [key, input] of Object.entries(controls)) {
			if (!input.value || !input.validity.valid) {
				summary.textContent = "";
				status.textContent = `Unsaved · check ${spec.fields_learn[key][0]}`;
				return null;
			}
			values[key] = Number(input.value);
		}
		const n = (values.duration_ms * values.sample_hz) / 1000;
		const cycles =
			(values.duration_ms * (values.start_hz + values.end_hz)) / 2000;
		summary.textContent = `${cycles.toFixed(2)} cycles · ${n} / ${spec.trace_samples} samples · 1 kHz control`;
		if (n > spec.trace_samples) {
			status.textContent =
				"Unsaved · lower the recording rate or shorten the sweep.";
			return null;
		}
		return values;
	}
	async function flush() {
		clearTimeout(timer);
		if (!dirty || pending) return;
		const values = draft();
		if (!values) return;
		pending = true;
		const sent = revision;
		try {
			const response = await fetch("/motor/learning", {
				method: "POST",
				headers: { "Content-Type": "application/json" },
				keepalive: true,
				signal: AbortSignal.timeout(display.settings_request_ms),
				body: JSON.stringify({ values, version: spec.version }),
			});
			const result = await response.json();
			if (!response.ok) throw new Error(result.error);
			Object.assign(spec, result);
			if (sent === revision) {
				dirty = false;
				status.textContent = "Saved to learning.toml";
				status.classList.remove("unsaved");
			}
		} catch (error) {
			if (sent === revision) status.textContent = `Unsaved · ${error.message}`;
		} finally {
			pending = false;
			if (sent !== revision) flush();
			changed();
		}
	}
	editor.addEventListener("input", (event) => {
		event.stopPropagation();
		revision++;
		dirty = true;
		status.classList.add("unsaved");
		status.textContent = "Saving to learning.toml…";
		clearTimeout(timer);
		if (draft()) timer = setTimeout(flush, display.save_delay_ms);
		changed();
	});
	window.addEventListener("pagehide", flush);
	draft();
	return {
		get dirty() {
			return dirty;
		},
	};
}
