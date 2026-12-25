// Only the acknowledged profile may be rehearsed. Serialize writes so a slow
// response cannot replace a newer draft or re-enable the drive mid-edit.
// The formula replaces these. learning.toml still seeds its first draft.
const SHAPE = ["amplitude", "start_frequency", "end_frequency", "fade"];
export function learningEditor(spec, layout, display, changed) {
	if (!spec) return { dirty: false };
	const editor = document.getElementById("learn-editor");
	const status = document.getElementById("learn-save");
	const summary = document.getElementById("learn-summary");
	const controls = {};
	let dirty = false,
		pending = false,
		timer,
		revision = 0;
	for (const group of ["sweep", "limits", "fit"]) {
		for (const key of layout[`learn-${group}`]) {
			const def = spec.fields_learn[key];
			const row = document.createElement("label");
			row.title = key;
			row.hidden = SHAPE.includes(key);
			row.append(def.unit ? `${def.label} · ${def.unit}` : def.label);
			const field = document.createElement(def.choices ? "select" : "input");
			field.id = `learn-${key}`;
			if (def.choices) {
				for (const value of def.choices) field.add(new Option(value, value));
			} else {
				Object.assign(field, {
					type: "number",
					min: def.min,
					step: def.step,
					required: true,
				});
				if (def.max != null) field.max = def.max;
			}
			field.value = spec.values[key];
			controls[key] = field;
			row.append(field);
			document.getElementById(`learn-${group}`).append(row);
		}
	}
	function draft() {
		const values = {};
		for (const [key, input] of Object.entries(controls)) {
			if (!input.value || !input.validity.valid) {
				summary.textContent = "";
				status.textContent = `Unsaved · check ${key}`;
				return null;
			}
			values[key] = Number(input.value);
		}
		const n = (values.duration * values.sample_rate) / 1000;
		summary.textContent = `${n} / ${spec.trace_samples} samples`;
		if (n > spec.trace_samples) {
			status.textContent = "Unsaved · lower sample_rate or shorten duration.";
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
