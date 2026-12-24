// The server previews the same integer samples that will be checked for upload.
const el = (id) => document.getElementById(id);
const text = el("formula-text"),
	unit = el("formula-unit"),
	seconds = el("formula-seconds");
const preset = el("formula-preset");
const plot = el("formula-preview"),
	status = el("formula-status");

function example(which, name, v) {
	const a = { torque: 0.05, velocity: 8, position: 5, learn: 0.05 }[name];
	if (which === "sweep")
		return `${v.amplitude}*min(1,min(t,T-t)/${v.fade / 1000})*sin(2*pi*t*(${v.start_frequency}+(${v.end_frequency}-${v.start_frequency})*t/(2*T)))`;
	if (which === "pair")
		return `where(t<T/4,0,where(t<T/2,${a},where(t<3*T/4,-${a},0)))`;
	if (which === "sum") return `${a / 2}*(sin(2*pi*t)+sin(2*pi*2.5*t))`;
	return `${a}*sin(2*pi*0.5*t)`;
}

function draw(result, duration) {
	const { points, limited_ms, resolution } = result;
	const extent = Math.max(
		resolution,
		...points.flatMap(([, a, b]) => [Math.abs(a), Math.abs(b)]),
	);
	const line = (index) =>
		[...points, [duration, ...points.at(-1).slice(1)]]
			.map(
				(p) =>
					`${52 + (280 * p[0]) / duration},${62 - (48 * p[index]) / extent}`,
			)
			.join(" ");
	const bound = Number(extent.toPrecision(4));
	el("formula-high").textContent = bound;
	el("formula-low").textContent = -bound;
	el("formula-end").textContent = `${duration / 1000} s`;
	el("formula-request").setAttribute("points", line(1));
	el("formula-ramp").setAttribute("points", limited_ms ? line(2) : "");
	plot.removeAttribute("hidden");
	status.textContent =
		`Purple · request in ${unit.value} · step ${Number(resolution.toPrecision(4))} ${unit.value}` +
		(limited_ms
			? ` · Orange · rate limited for ${limited_ms} ms from rest`
			: "");
}

export function formulaEditor(schema, changed) {
	const max = schema.firmware.trajectory.samples;
	seconds.max = max / 1000;
	const drafts = new Map();
	el("formula-help").onclick = () => {
		const guide = el("formula-guide");
		guide.hidden = !guide.hidden;
		el("formula-help").setAttribute("aria-expanded", String(!guide.hidden));
	};
	let rendered,
		name,
		draft,
		key,
		timer,
		active = false,
		identity,
		request,
		checked;
	function edit() {
		Object.assign(draft, {
			text: text.value,
			unit: unit.value,
			seconds: seconds.value,
		});
		checked = null;
		changed();
	}
	el("formula").oninput = (e) => {
		e.stopPropagation();
		if (e.target !== preset) edit();
	};
	preset.onchange = () => {
		if (!preset.value) return;
		if (preset.value === "sweep") unit.value = "A";
		text.value = example(preset.value, name, schema.modes.learn.values);
		preset.value = "";
		edit();
	};
	el("formula-on").onclick = () => {
		draft.on = true;
		edit();
	};
	el("formula-off").onclick = () => {
		draft.on = false;
		edit();
	};
	async function preview(body, expected) {
		try {
			const res = await fetch("/motor/formula", {
				method: "POST",
				headers: { "Content-Type": "application/json" },
				body: JSON.stringify(body),
			});
			const result = await res.json();
			if (key !== expected || body !== request) return;
			if (!res.ok) throw Error(result.error);
			draw(result, body.settings.duration);
			identity = result.identity;
		} catch (error) {
			if (key !== expected || body !== request) return;
			status.dataset.error = "true";
			status.textContent = error.message;
		}
		changed(false);
	}
	function update(profiles, externalTarget, dirty) {
		const spec = profiles.spec,
			next = profiles.data.mode;
		const learn = next === "learn",
			units = spec.formula_units;
		const command = profiles.command();
		if (next !== name) {
			name = next;
			checked = null;
			if (units) {
				if (!drafts.has(name))
					drafts.set(name, {
						on: false,
						unit: units[0],
						text: example(learn ? "sweep" : "sine", name, spec.values),
						seconds: command.duration / 1000 || 4,
					});
				draft = drafts.get(name);
				unit.replaceChildren(...units.map((u) => new Option(u, u)));
				unit.value = draft.unit;
				seconds.value = draft.seconds;
				text.value = draft.text;
				preset.querySelector("[value=sweep]").hidden = !learn;
				el("formula-off").textContent = learn ? "Saved sweep" : "Constant";
				el("formula-label").textContent = {
					position: "From start",
					velocity: "Velocity",
					learn: "Excitation",
					torque: "Torque / Iq",
				}[name];
			}
		}
		const show = !!units && !externalTarget;
		// Leave controls and selection alone during telemetry refreshes.
		const renderKey = JSON.stringify([
			name,
			show,
			show && draft,
			dirty,
			command.duration,
			command.peak,
			command.speed,
			command.travel,
			command.ramp,
			schema.rig.version,
			seconds.validity.valid,
		]);
		if (renderKey === rendered) return;
		rendered = renderKey;
		active = !!(show && draft.on);
		el("formula").hidden = !show;
		el("formula-panel").hidden = !active;
		el("formula-on").setAttribute("aria-pressed", String(active));
		el("formula-off").setAttribute("aria-pressed", String(!active));
		el("target").closest(".control").hidden =
			!spec.target || externalTarget || active;
		el("duration").closest(".control").hidden = active;
		el("duration-note").hidden = active;
		for (const id of ["amplitude", "start_frequency", "end_frequency", "fade"])
			el(`learn-${id}`).parentElement.hidden = active && learn;
		el("learn-summary").hidden = active && learn;
		el("learn-title").textContent =
			active && learn ? "Recording and feedback" : "Current sweep";
		if (!active) {
			clearTimeout(timer);
			key = identity = checked = null;
			return;
		}
		el("formula-time").hidden = learn;
		el("formula-learn-time").textContent = learn
			? `${command.duration / 1000} s · ${(command.duration * spec.values.sample_rate) / 1000} / ${spec.trace_samples} samples ↓`
			: "";
		el("formula-gain").textContent =
			unit.value === "N·m"
				? `Estimated output · ${schema.rig.values.nm_a} N·m/A (${schema.rig.measured.includes("nm_a") ? "measured" : "assumed"} in rig). Shaft torque is unmeasured.`
				: "";
		el("formula-note").textContent = learn
			? "Centering and damping add feedback after this curve. Set both to zero for excitation alone. The preview assumes no feedback."
			: name === "position"
				? "A moving position target. Speed and available current limit tracking."
				: "Preview starts at rest. Feedback and protection can change the actual response.";
		const duration = learn
			? dirty
				? 0
				: command.duration
			: Math.round(seconds.valueAsNumber * 1000);
		const { peak, speed, travel, ramp } = command;
		request = {
			mode: name,
			unit: unit.value,
			expression: text.value,
			settings: { duration, peak, speed, travel, ramp },
			nm_a: schema.rig.values.nm_a,
		};
		key = renderKey;
		identity = checked = null;
		clearTimeout(timer);
		plot.setAttribute("hidden", "");
		const invalid = learn ? dirty : !seconds.validity.valid;
		status.dataset.error = String(invalid);
		status.textContent = invalid
			? learn
				? "Waiting for saved settings."
				: `Enter a duration up to ${max / 1000} s in 0.001 s steps.`
			: "Checking the curve…";
		if (!invalid) timer = setTimeout(() => preview(request, renderKey), 180);
	}
	return {
		update,
		get active() {
			return active;
		},
		get identity() {
			return active ? identity : undefined;
		},
		get request() {
			return request;
		},
		mark(id) {
			checked = id;
		},
		issue(last) {
			if (!active)
				return last?.formula_checked ? "Run Check for this mode." : "";
			if (!identity) return status.textContent;
			return last?.formula_checked && checked === identity
				? ""
				: "Check the formula with gates off.";
		},
		apply(settings) {
			return active
				? { ...settings, duration: request.settings.duration, goal: 0 }
				: settings;
		},
	};
}
