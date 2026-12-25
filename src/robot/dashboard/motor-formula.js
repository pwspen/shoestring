// The server previews the same integer samples that will be checked and played.
const el = (id) => document.getElementById(id);
const text = el("formula-text"),
	unit = el("formula-unit"),
	seconds = el("formula-seconds"),
	loop = el("formula-loop");
const looping = () => loop.getAttribute("aria-pressed") === "true";
const preset = el("formula-preset");
const plot = el("formula-preview"),
	status = el("formula-status");
const REST = { rpm: "Speed", "°": "Angle from start" };

function sweep(v) {
	return `${v.amplitude}*min(1,min(t,T-t)/${v.fade / 1000})*sin(2*pi*t*(${v.start_frequency}+(${v.end_frequency}-${v.start_frequency})*t/(2*T)))`;
}
const examples = {
	constant: (a) => `${a}`,
	sine: (a) => `${a}*sin(2*pi*0.5*t)`,
	steps: (a) => `${a}*(t%2-t%1)`,
	pair: (a) => `where(t<T/4,0,where(t<T/2,${a},where(t<3*T/4,-${a},0)))`,
	sum: (a) => `${a / 2}*(sin(2*pi*t)+sin(2*pi*2.5*t))`,
};
const amplitude = { A: 0.05, N·m: 0.05, rpm: 8, "°": 5 };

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
	status.textContent = limited_ms
		? `Orange · rate limited for ${limited_ms} ms`
		: "";
}

// save(name, draft) stores an edit. learn(on) enters or leaves Identify links.
export function formulaEditor(schema, { changed, save, learn }) {
	const max = schema.firmware.trajectory.samples;
	seconds.max = max / 1000;
	let rendered,
		name,
		key,
		timer,
		active = false,
		identity,
		request,
		checked;
	// Identify links keeps its draft in the tab. Its shape comes from learning.toml.
	let sweepDraft;
	const draft = (profiles) => profiles.formula ?? sweepDraft;
	function edit() {
		const value = {
			text: text.value,
			unit: unit.value,
			seconds: seconds.valueAsNumber,
			loop: looping(),
		};
		if (name === "learn") sweepDraft = value;
		else if (seconds.validity.valid) save(name, value);
		checked = null;
		changed();
	}
	el("formula").oninput = (e) => {
		e.stopPropagation();
		if (e.target !== preset) edit();
	};
	loop.onclick = () => {
		loop.setAttribute("aria-pressed", String(!looping()));
		edit();
	};
	function write(value) {
		text.value = value;
		edit();
	}
	preset.onchange = () => {
		const choice = preset.value;
		preset.value = "";
		if (!choice) return;
		if (choice === "links") learn(true);
		else if (name === "learn" && choice === "sweep") {
			unit.value = "A";
			write(sweep(schema.modes.learn.values));
		} else write(examples[choice](amplitude[unit.value]));
	};
	el("formula-help").onclick = () => {
		const guide = el("formula-guide");
		guide.hidden = !guide.hidden;
		el("formula-help").setAttribute("aria-expanded", String(!guide.hidden));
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
			plot.setAttribute("hidden", "");
			status.dataset.error = "true";
			status.textContent = error.message;
		}
		changed(false);
	}
	function show(profiles) {
		const { units, values } = profiles.spec;
		name = profiles.data.mode;
		checked = null;
		if (!units.length) return;
		if (name === "learn")
			sweepDraft ??= {
				text: sweep(values),
				unit: "A",
				seconds: 0,
				loop: false,
			};
		const current = draft(profiles);
		unit.replaceChildren(...units.map((u) => new Option(u, u)));
		unit.value = current.unit;
		unit.disabled = units.length === 1;
		seconds.value = current.seconds;
		loop.setAttribute("aria-pressed", String(current.loop));
		text.value = current.text;
		preset.querySelector("[value=links]").hidden = !(
			name === "torque" && schema.modes.learn
		);
		preset.querySelector("[value=sweep]").hidden = name !== "learn";
	}
	function update(profiles, playground, dirty) {
		const command = profiles.command();
		const reload = profiles.data.mode !== name;
		if (reload) show(profiles);
		const learning = name === "learn";
		active = !!profiles.spec.units.length && !playground;
		// Leave controls and selection alone during telemetry refreshes.
		const renderKey = JSON.stringify([
			name,
			active,
			active && draft(profiles),
			dirty,
			command,
			schema.hardware.version,
			seconds.validity.valid,
		]);
		if (renderKey === rendered) return;
		rendered = renderKey;
		el("formula").hidden = !active;
		clearTimeout(timer);
		identity = checked = null;
		if (!active) {
			key = null;
			return;
		}
		el("formula-label").textContent = REST[unit.value] ?? "Torque";
		el("formula-time").hidden = loop.hidden = learning;
		el("formula-gain").textContent =
			unit.value === "N·m"
				? `${schema.hardware.values.nm_a} N·m/A · ${schema.hardware.measured.includes("nm_a") ? "measured" : "assumed"}`
				: "";
		const invalid = learning ? dirty : !seconds.validity.valid;
		const duration = learning
			? command.duration
			: Math.round(seconds.valueAsNumber * 1000);
		const { peak, speed, travel, ramp } = command;
		request = {
			mode: name,
			unit: unit.value,
			expression: text.value,
			loop: looping(),
			settings: { duration, peak, speed, travel, ramp },
			nm_a: schema.hardware.values.nm_a,
		};
		key = renderKey;
		status.dataset.error = String(invalid);
		status.textContent = invalid
			? learning
				? "Waiting for saved settings."
				: `Enter up to ${max / 1000} s in 0.001 s steps.`
			: "";
		if (!invalid) timer = setTimeout(() => preview(request, renderKey), 180);
	}
	return {
		update,
		write,
		get active() {
			return active;
		},
		get identity() {
			return active ? identity : undefined;
		},
		get request() {
			return request;
		},
		reload() {
			name = rendered = null;
		},
		mark(id) {
			checked = id;
		},
		issue(last) {
			if (!active) return last?.formula_checked ? "Run Check first." : "";
			if (!identity) return status.textContent || "Reading the formula…";
			return last?.checked && checked === identity ? "" : "Run Check first.";
		},
		apply(settings) {
			return active
				? {
						...settings,
						// No time limit repeats the formula until Stop.
						duration: request.loop ? 0 : request.settings.duration,
					}
				: settings;
		},
	};
}
